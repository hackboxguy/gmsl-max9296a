// SPDX-License-Identifier: GPL-2.0
/*
 * MAX9296A dual GMSL2/GMSL1 deserializer, as a hub for camera drivers.
 *
 * This driver owns the deserializer: reset, power over coax, the mode of each
 * link (GMSL1 or GMSL2), link enables, video pipes and their DT/VC maps, the
 * two MIPI CSI-2 ports, CSI_OUT_EN (left on) and the per-port PHY standby
 * that starts a port's output. It registers no V4L2 subdev: each camera stays
 * the CSI-2 source towards its receiver and calls in through the ops table in
 * gmsl_max9296a.h.
 *
 * Port start: the MAX9296A starts both MIPI ports as soon as CSI_OUT_EN is set
 * and any pipe has video, and a CSI-2 receiver that is enabled after its port
 * started receives nothing. So CSI_OUT_EN stays on, every port is held in PHY
 * standby while idle, and port_stream() releases a port from the camera's
 * s_stream(), when its receiver is already running.
 *
 * Link bring-up order (measured on the Waveshare MAX9296-GMSL-HAT): a GMSL1
 * link's camera-specific GMSL1 settings must be written before the link is
 * switched to GMSL1 mode, else the deserializer can stop answering on I2C.
 * Both links come out of reset in GMSL2 mode; a link is switched to GMSL1
 * when its camera claims it, followed by a data-path reset and a lock wait.
 *
 * Nothing here is specific to a host SoC.
 */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include "gmsl_max9296a.h"

/* ---- registers (16-bit address) ---- */
#define REG_RX_RATE		0x0001	/* bits[1:0]: 1 = 3 Gbps, 2 = 6 Gbps (both links) */
#define REG_CTRL_POC_PREP	0x0005
#define REG_REG6		0x0006	/* bit6 link A GMSL2, bit7 link B GMSL2 */
#define  REG6_GMSL2(l)		BIT(6 + (l))
#define REG_DEV_ID		0x000d
#define  DEV_ID_MAX9296A	0x94
#define REG_CTRL0		0x0010
#define  CTRL0_RESET_ALL	0x80
#define  CTRL0_RESET_ONESHOT	0x20
#define  CTRL0_AUTO_LINK	0x10
#define  CTRL0_REG_ENABLE	0x04
#define REG_CTRL1		0x0011
#define REG_CTRL2		0x0012
#define REG_CTRL3		0x0013	/* bit3: GMSL2 link locked */
#define  CTRL3_LOCKED		BIT(3)
#define REG_STR_SEL(p)		(0x0050 + (p))	/* pipe p <- GMSL2 stream ID */
#define REG_GPIO4_A		0x02bc
#define REG_GPIO4_B		0x02bd
#define REG_BACKTOP12		0x0313	/* [7:3] soft_bpp_x, [1] CSI_OUT_EN */
#define  BACKTOP12_CSI_OUT_EN	BIT(1)
#define REG_SOFT_VC_XY		0x0314	/* [7:4] y, [3:0] x */
#define REG_SOFT_DT_X		0x0316	/* [7:6] soft_dt_y[5:4], [5:0] soft_dt_x */
#define REG_SOFT_DT_Y_L		0x0317	/* [3:0] soft_dt_y[3:0] */
#define REG_SOFT_BPP_Y		0x0319	/* [4:0] soft_bpp_y */
#define REG_BACKTOP22		0x031d	/* [7] override y, [6] override x */
#define  BACKTOP22_OVERRIDE(p)	BIT(6 + (p))
#define REG_BACKTOP27		0x0322	/* [7:4] yuv_8_10_mux_mode4..1 */
#define  BACKTOP27_YUV_MUX(p)	BIT(4 + (p))	/* mode p+1 = pipe p (vendor: 0x30 for X, Y) */
#define REG_BACKTOP30		0x0325
#define REG_MIPI_PHY0		0x0330
#define REG_MIPI_PHY2		0x0332	/* [7:4] phy_Stdby_n */
#define  PHY_RUN(port)		((port) ? 0xc0 : 0x30)	/* port B = PHY2/3, A = PHY0/1 */
#define REG_LANES(port)		((port) ? 0x048a : 0x044a)	/* [7:6] lanes - 1 */
#define REG_DPLL(port)		((port) ? 0x0323 : 0x0320)	/* [5] predef en, [4:0] Mbps/100 */
#define  DPLL_PREDEF		0x20
#define REG_GMSL1_EN		0x0f00	/* link enable, bit per link (GMSL1 and GMSL2) */
#define REG_GMSL1_BLOCK(l)	((l) ? 0x0c00 : 0x0b00)
#define REG_GMSL1_LOCK(l)	((l) ? 0x0ccb : 0x0bcb)	/* bit0 */
/* pipe p mapping block: +0 map enable, +2.. src/dst pairs, +0x22 DPHY dest */
#define REG_PIPE_BASE(p)	(0x040b + 0x40 * (p))
#define  PIPE_MAP_EN		0x00
#define  PIPE_MAP0_SRC		0x02
#define  PIPE_DPHY_DEST		0x22

#define DELAY_MS		200	/* settle time used by the vendor sequence */
#define MAX_DEFERRED		4

/*
 * Mixed GMSL1 + GMSL2 cameras: a GMSL1 camera only links up if it comes up
 * before a GMSL2 camera is brought up (measured with the 1MP + VD56G4 on the
 * Waveshare HAT: after the GMSL2 camera's bring-up the GMSL1 serializer needs
 * a power cycle). So GMSL2 claims are deferred until every GMSL1 link in DT
 * is up, for at most this long after probe; then they go ahead anyway.
 */
static unsigned int gmsl1_first_ms = 10000;
module_param(gmsl1_first_ms, uint, 0644);
MODULE_PARM_DESC(gmsl1_first_ms,
		 "ms after probe during which GMSL2 links wait for GMSL1 links to come up first");

struct gmsl_des_link {
	struct gmsl_des_link_info info;
	bool present;			/* described in DT */
	u32 rate_gbps;			/* GMSL2 forward rate */
	struct device *client;		/* claiming camera, NULL if free */
	bool up;			/* configured + enabled */
};

struct gmsl_des {
	struct i2c_client *i2c;
	struct device *dev;
	struct mutex lock;		/* register I/O and the state below */
	struct mutex claim_lock;	/* one link bring-up at a time */
	struct gmsl_des_link links[GMSL_DES_NUM_LINKS];
	u32 port_lanes[GMSL_DES_NUM_PORTS];
	u64 port_freq[GMSL_DES_NUM_PORTS];
	bool port_present[GMSL_DES_NUM_PORTS];
	unsigned int port_streaming[GMSL_DES_NUM_PORTS];
	unsigned int clients;
	u32 poc_mfp;			/* deserializer MFP pin used for PoC, or ~0 */
	u8 links_enabled;		/* REG_GMSL1_EN shadow */
	bool ready;
	unsigned long probe_jiffies;
	struct delayed_work retry_work;	/* re-attach deferred GMSL2 clients */
	struct device *deferred[MAX_DEFERRED];
};

/* ------------------------------------------------------------------ */
/* I2C                                                                 */

static int des_xfer(struct gmsl_des *des, struct i2c_msg *msgs, int n)
{
	int ret, tries = 3;

	do {
		ret = i2c_transfer(des->i2c->adapter, msgs, n);
		if (ret == n)
			return 0;
		usleep_range(1000, 2000);
	} while (--tries);
	return ret < 0 ? ret : -EIO;
}

static int des_write(struct gmsl_des *des, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	struct i2c_msg msg = { .addr = des->i2c->addr, .len = 3, .buf = buf };
	int ret = des_xfer(des, &msg, 1);

	if (ret)
		dev_err(des->dev, "write 0x%04x=0x%02x failed (%d)\n", reg, val, ret);
	return ret;
}

static int des_read(struct gmsl_des *des, u16 reg, u8 *val)
{
	u8 buf[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{ .addr = des->i2c->addr, .len = 2, .buf = buf },
		{ .addr = des->i2c->addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	return des_xfer(des, msgs, 2);
}

static int des_update(struct gmsl_des *des, u16 reg, u8 mask, u8 val)
{
	u8 v;
	int ret = des_read(des, reg, &v);

	if (ret)
		return ret;
	return des_write(des, reg, (v & ~mask) | (val & mask));
}

/* ------------------------------------------------------------------ */
/* Device tree                                                         */

static int des_parse_dt(struct gmsl_des *des)
{
	struct device *dev = des->dev;
	struct device_node *np = dev->of_node, *ports, *links, *child;
	unsigned int n_gmsl2 = 0;
	u32 rate = 0, v;
	int ret = 0;

	des->poc_mfp = ~0U;
	of_property_read_u32(np, "gmsl,poc-mfp", &des->poc_mfp);

	ports = of_get_child_by_name(np, "mipi-ports");
	if (!ports)
		return dev_err_probe(dev, -EINVAL, "no mipi-ports node\n");
	for_each_child_of_node(ports, child) {
		u64 freq;
		int lanes;

		if (of_property_read_u32(child, "reg", &v) || v >= GMSL_DES_NUM_PORTS) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: bad reg\n", child);
			goto put_ports;
		}
		lanes = of_property_count_u32_elems(child, "data-lanes");
		if (lanes != 1 && lanes != 2 && lanes != 4) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: data-lanes must have 1, 2 or 4 entries\n", child);
			goto put_ports;
		}
		if (of_property_read_u64(child, "link-frequency", &freq)) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: no link-frequency\n", child);
			goto put_ports;
		}
		des->port_present[v] = true;
		des->port_lanes[v] = lanes;
		des->port_freq[v] = freq;
	}

	links = of_get_child_by_name(np, "links");
	if (!links) {
		ret = dev_err_probe(dev, -EINVAL, "no links node\n");
		goto put_ports;
	}
	for_each_child_of_node(links, child) {
		struct gmsl_des_link_info *li;
		const char *mode;
		u32 l;

		if (of_property_read_u32(child, "reg", &l) || l >= GMSL_DES_NUM_LINKS) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: bad reg\n", child);
			goto put_links;
		}
		li = &des->links[l].info;
		if (of_property_read_string(child, "gmsl,mode", &mode)) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: no gmsl,mode\n", child);
			goto put_links;
		}
		if (!strcmp(mode, "gmsl1")) {
			li->mode = GMSL_DES_MODE_GMSL1;
		} else if (!strcmp(mode, "gmsl2")) {
			li->mode = GMSL_DES_MODE_GMSL2;
		} else {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: gmsl,mode must be \"gmsl1\" or \"gmsl2\"\n", child);
			goto put_links;
		}

		/* GMSL1: link A feeds pipe X, link B pipe Y (fixed). */
		li->pipe = l;
		of_property_read_u32(child, "gmsl,pipe", &li->pipe);
		li->stream_id = li->pipe;
		of_property_read_u32(child, "gmsl,stream-id", &li->stream_id);
		li->vc = 0;
		of_property_read_u32(child, "gmsl,vc", &li->vc);
		if (of_property_read_u32(child, "gmsl,data-type", &li->data_type) ||
		    of_property_read_u32(child, "gmsl,mipi-port", &li->mipi_port)) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: gmsl,data-type and gmsl,mipi-port are required\n", child);
			goto put_links;
		}
		if (li->pipe >= GMSL_DES_NUM_PIPES || li->stream_id > 3 ||
		    li->vc > 3 || li->data_type > 0x3f ||
		    li->mipi_port >= GMSL_DES_NUM_PORTS ||
		    !des->port_present[li->mipi_port]) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: bad pipe/stream-id/vc/data-type/mipi-port\n", child);
			goto put_links;
		}
		if (li->mode == GMSL_DES_MODE_GMSL1 && li->pipe != l) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: a GMSL1 link %c uses pipe %c\n",
					    child, 'A' + l, 'X' + l);
			goto put_links;
		}
		if (li->mode == GMSL_DES_MODE_GMSL2) {
			u32 r = 3;

			of_property_read_u32(child, "gmsl,rate-gbps", &r);
			if (r != 3 && r != 6) {
				ret = dev_err_probe(dev, -EINVAL, "%pOF: gmsl,rate-gbps must be 3 or 6\n", child);
				goto put_links;
			}
			if (rate && rate != r) {
				ret = dev_err_probe(dev, -EINVAL, "both GMSL2 links must use the same rate\n");
				goto put_links;
			}
			rate = r;
			des->links[l].rate_gbps = r;
			n_gmsl2++;
		}
		li->lanes = des->port_lanes[li->mipi_port];
		li->link_freq = des->port_freq[li->mipi_port];
		des->links[l].present = true;
	}

	/* Two links must not use the same pipe. */
	if (des->links[0].present && des->links[1].present &&
	    des->links[0].info.pipe == des->links[1].info.pipe) {
		ret = dev_err_probe(dev, -EINVAL, "both links use pipe %c\n",
				    'X' + des->links[0].info.pipe);
		goto put_links;
	}
	if (n_gmsl2 == 2)
		dev_warn(dev, "two GMSL2 links (LINK_CFG=3): untested configuration\n");

put_links:
	of_node_put(links);
put_ports:
	of_node_put(ports);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Chip init (probe)                                                   */

static int des_port_setup(struct gmsl_des *des, unsigned int p)
{
	u64 mbps = div_u64(des->port_freq[p] * 2, 1000000);
	unsigned int step = div_u64(mbps, 100);
	int ret;

	if (step < 1 || step > 25 || step * 100 != mbps) {
		dev_err(des->dev, "port %c: link-frequency %llu Hz -> %llu Mbps/lane, not a multiple of 100 in 100..2500\n",
			'A' + p, des->port_freq[p], mbps);
		return -EINVAL;
	}
	ret = des_update(des, REG_LANES(p), 0xc0, (des->port_lanes[p] - 1) << 6);
	if (ret)
		return ret;
	return des_update(des, REG_DPLL(p), 0x3f, DPLL_PREDEF | step);
}

static int des_chip_init(struct gmsl_des *des)
{
	unsigned int p, l;
	u8 rate = 0;
	int ret;

	ret = des_write(des, REG_CTRL0, CTRL0_RESET_ALL);
	if (ret)
		return ret;
	msleep(DELAY_MS);

	/* vendor values; CTRL1 bits 1/3 (undocumented) are needed for lock */
	ret = des_write(des, REG_BACKTOP12, 0x00) ?:
	      des_write(des, REG_CTRL1, 0x0f) ?:
	      des_write(des, REG_CTRL2, 0x10) ?:
	      des_write(des, REG_MIPI_PHY0, 0x04) ?:	/* 2 x 4-lane ports */
	      des_write(des, REG_BACKTOP30, 0x80);
	if (ret)
		return ret;

	if (des->poc_mfp == 4) {
		/* 12 V power over coax gated by MFP4 (GPIO4): preamble, then a falling edge */
		ret = des_write(des, REG_CTRL_POC_PREP, 0x80) ?:
		      des_write(des, REG_GPIO4_A, 0x90);
		if (ret)
			return ret;
		msleep(DELAY_MS);
		ret = des_write(des, REG_GPIO4_A, 0x80) ?:
		      des_write(des, REG_GPIO4_B, 0x84);
		if (ret)
			return ret;
		msleep(DELAY_MS);
	} else if (des->poc_mfp != ~0U) {
		dev_err(des->dev, "gmsl,poc-mfp = %u not supported (only 4)\n", des->poc_mfp);
		return -EINVAL;
	}

	/* GMSL2 forward rate (one setting for both links on the MAX9296A) */
	for (l = 0; l < GMSL_DES_NUM_LINKS; l++)
		if (des->links[l].present &&
		    des->links[l].info.mode == GMSL_DES_MODE_GMSL2)
			rate = des->links[l].rate_gbps == 6 ? 2 : 1;
	if (rate) {
		ret = des_update(des, REG_RX_RATE, 0x03, rate);
		if (ret)
			return ret;
	}

	for (p = 0; p < GMSL_DES_NUM_PORTS; p++) {
		if (!des->port_present[p])
			continue;
		ret = des_port_setup(des, p);
		if (ret)
			return ret;
	}

	/* No link enabled until claimed; all PHYs in standby; CSI output on. */
	des->links_enabled = 0;
	ret = des_write(des, REG_GMSL1_EN, 0) ?:
	      des_update(des, REG_MIPI_PHY2, 0xf0, 0x00) ?:
	      des_update(des, REG_BACKTOP12, BACKTOP12_CSI_OUT_EN, BACKTOP12_CSI_OUT_EN);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Links                                                               */

static unsigned int des_n_gmsl2(struct gmsl_des *des)
{
	unsigned int l, n = 0;

	for (l = 0; l < GMSL_DES_NUM_LINKS; l++)
		n += des->links[l].present &&
		     des->links[l].info.mode == GMSL_DES_MODE_GMSL2;
	return n;
}

/*
 * CTRL0 link selection (LINK_CFG) for the GMSL2 link(s) in DT, without the
 * data-path reset bit: 1 = link A, 2 = link B, 3 = both (untested here).
 * With no GMSL2 link, the vendor GMSL1 value (AUTO_LINK, LINK_CFG=1).
 */
static u8 des_ctrl0_gmsl2(struct gmsl_des *des)
{
	unsigned int l;
	u8 cfg = 0;

	for (l = 0; l < GMSL_DES_NUM_LINKS; l++)
		if (des->links[l].present &&
		    des->links[l].info.mode == GMSL_DES_MODE_GMSL2)
			cfg |= l + 1;
	if (!cfg)
		return CTRL0_AUTO_LINK | CTRL0_REG_ENABLE | 1;
	return CTRL0_REG_ENABLE | cfg;
}

static bool des_any_up(struct gmsl_des *des, enum gmsl_des_mode mode)
{
	unsigned int l;

	for (l = 0; l < GMSL_DES_NUM_LINKS; l++)
		if (des->links[l].up && des->links[l].info.mode == mode)
			return true;
	return false;
}

static int des_link_lock(struct gmsl_des *des, u32 l, u8 *v)
{
	int ret;

	if (des->links[l].info.mode == GMSL_DES_MODE_GMSL1) {
		ret = des_read(des, REG_GMSL1_LOCK(l), v);
		*v &= 1;
	} else {
		ret = des_read(des, REG_CTRL3, v);
		*v = !!(*v & CTRL3_LOCKED);
	}
	return ret;
}

static int des_wait_lock(struct gmsl_des *des, u32 l, unsigned int timeout_ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	u8 v = 0;

	do {
		if (!des_link_lock(des, l, &v) && v)
			return 0;
		msleep(20);
	} while (time_before(jiffies, end));
	return -ENOLINK;
}

static int des_soft_override(struct gmsl_des *des, u32 l,
			     const struct gmsl_des_gmsl1_cfg *g1)
{
	const struct gmsl_des_link_info *li = &des->links[l].info;
	u8 dt = li->data_type, bpp = g1->bpp & 0x1f;
	int ret;

	if (li->pipe == 0)	/* X */
		ret = des_update(des, REG_SOFT_DT_X, 0x3f, dt) ?:
		      des_update(des, REG_BACKTOP12, 0xf8, bpp << 3) ?:
		      des_update(des, REG_SOFT_VC_XY, 0x0f, 0);
	else			/* Y */
		ret = des_update(des, REG_SOFT_DT_X, 0xc0, (dt >> 4) << 6) ?:
		      des_update(des, REG_SOFT_DT_Y_L, 0x0f, dt & 0x0f) ?:
		      des_update(des, REG_SOFT_BPP_Y, 0x1f, bpp) ?:
		      des_update(des, REG_SOFT_VC_XY, 0xf0, 0);
	if (ret)
		return ret;
	ret = des_update(des, REG_BACKTOP27, BACKTOP27_YUV_MUX(li->pipe),
			 g1->yuv422_8_10_mux ? BACKTOP27_YUV_MUX(li->pipe) : 0);
	if (ret)
		return ret;
	return des_update(des, REG_BACKTOP22, BACKTOP22_OVERRIDE(li->pipe),
			  BACKTOP22_OVERRIDE(li->pipe));
}

static int des_map_pipe(struct gmsl_des *des, u32 l)
{
	const struct gmsl_des_link_info *li = &des->links[l].info;
	u16 base = REG_PIPE_BASE(li->pipe);
	/* map0: video, map1: frame start, map2: frame end */
	const u8 dt[3] = { li->data_type, 0x00, 0x01 };
	/* 2-bit destination per map: DPHY1 = port A, DPHY2 = port B */
	u8 dest = li->mipi_port ? 0x2a : 0x15;
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = des_write(des, base + PIPE_MAP0_SRC + 2 * i, dt[i]) ?:
		      des_write(des, base + PIPE_MAP0_SRC + 2 * i + 1,
				(li->vc << 6) | dt[i]);
		if (ret)
			return ret;
	}
	return des_update(des, base + PIPE_DPHY_DEST, 0x3f, dest) ?:
	       des_write(des, base + PIPE_MAP_EN, 0x07);
}

static int des_link_configure(struct gmsl_des *des, u32 l,
			      const struct gmsl_des_gmsl1_cfg *g1,
			      unsigned int timeout_ms)
{
	const struct gmsl_des_link_info *li = &des->links[l].info;
	unsigned int i, o;
	int ret;

	if (li->mode == GMSL_DES_MODE_GMSL1) {
		/* camera's GMSL1 settings first, then the mode switch */
		for (i = 0; i < g1->num_regs; i++) {
			ret = des_write(des, REG_GMSL1_BLOCK(l) + (g1->regs[i].reg & 0xff),
					g1->regs[i].val);
			if (ret)
				return ret;
			if (g1->regs[i].delay_ms)
				msleep(g1->regs[i].delay_ms);
		}
		ret = des_soft_override(des, l, g1) ?:
		      des_update(des, REG_REG6, REG6_GMSL2(l), 0);
	} else {
		ret = des_update(des, REG_REG6, REG6_GMSL2(l), REG6_GMSL2(l)) ?:
		      des_write(des, REG_STR_SEL(li->pipe), li->stream_id);
	}
	if (ret)
		return ret;

	ret = des_map_pipe(des, l);
	if (ret)
		return ret;

	des->links_enabled |= BIT(l);
	ret = des_write(des, REG_GMSL1_EN, des->links_enabled);
	if (ret)
		return ret;

	/*
	 * Measured on the HAT: a GMSL1 link only locks after a data-path reset
	 * done while LINK_CFG does not select an already running GMSL2 link
	 * (vendor GMSL1 value: AUTO_LINK, LINK_CFG = this link); a GMSL2 link
	 * then comes up by selecting it again, without another reset. A GMSL2
	 * link brought up while a GMSL1 link runs needs no reset either.
	 */
	if (li->mode == GMSL_DES_MODE_GMSL1)
		ret = des_write(des, REG_CTRL0, CTRL0_RESET_ONESHOT |
				CTRL0_AUTO_LINK | CTRL0_REG_ENABLE | (l + 1));
	else if (des_any_up(des, GMSL_DES_MODE_GMSL1))
		ret = des_write(des, REG_CTRL0, des_ctrl0_gmsl2(des));
	else
		ret = des_write(des, REG_CTRL0, CTRL0_RESET_ONESHOT | des_ctrl0_gmsl2(des));
	if (ret)
		return ret;
	msleep(DELAY_MS);

	ret = des_wait_lock(des, l, timeout_ms);
	if (ret) {
		dev_err(des->dev, "link %c (%s): no lock - camera not connected / no PoC?\n",
			'A' + l, li->mode == GMSL_DES_MODE_GMSL1 ? "GMSL1" : "GMSL2");
		return ret;
	}
	if (li->mode == GMSL_DES_MODE_GMSL1 && des_n_gmsl2(des)) {
		ret = des_write(des, REG_CTRL0, des_ctrl0_gmsl2(des));
		if (ret)
			return ret;
	}
	/* a data-path reset or reselect re-trains links that were already up */
	for (o = 0; o < GMSL_DES_NUM_LINKS; o++)
		if (o != l && des->links[o].up && des_wait_lock(des, o, timeout_ms))
			dev_warn(des->dev, "link %c: no lock after link %c came up\n",
				 'A' + o, 'A' + l);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Client ops                                                          */

static struct gmsl_des *op_get(struct device_node *np, struct device *client)
{
	struct i2c_client *i2c;
	struct gmsl_des *des;

	i2c = of_find_i2c_device_by_node(np);
	if (!i2c)
		return ERR_PTR(-EPROBE_DEFER);
	des = i2c_get_clientdata(i2c);
	if (!des || !READ_ONCE(des->ready)) {
		put_device(&i2c->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	if (!device_link_add(client, des->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&i2c->dev);
		return ERR_PTR(-EINVAL);
	}
	mutex_lock(&des->lock);
	des->clients++;
	mutex_unlock(&des->lock);
	return des;	/* keeps the i2c device reference */
}

static void op_put(struct gmsl_des *des, struct device *client)
{
	mutex_lock(&des->lock);
	des->clients--;
	mutex_unlock(&des->lock);
	put_device(&des->i2c->dev);
}

static int op_link_info(struct gmsl_des *des, u32 l, struct gmsl_des_link_info *info)
{
	if (l >= GMSL_DES_NUM_LINKS || !des->links[l].present)
		return -ENOENT;
	*info = des->links[l].info;
	return 0;
}

static bool des_gmsl1_pending(struct gmsl_des *des)
{
	unsigned int l;

	for (l = 0; l < GMSL_DES_NUM_LINKS; l++)
		if (des->links[l].present && !des->links[l].up &&
		    des->links[l].info.mode == GMSL_DES_MODE_GMSL1)
			return true;
	return false;
}

/* Remember a deferred client so retry_work can re-attach it. */
static void des_note_deferred(struct gmsl_des *des, struct device *client)
{
	unsigned int i;

	for (i = 0; i < MAX_DEFERRED; i++)
		if (des->deferred[i] == client)
			return;
	for (i = 0; i < MAX_DEFERRED; i++)
		if (!des->deferred[i]) {
			des->deferred[i] = get_device(client);
			return;
		}
}

static void des_retry_work(struct work_struct *work)
{
	struct gmsl_des *des = container_of(to_delayed_work(work), struct gmsl_des,
					    retry_work);
	struct device *dev;
	unsigned int i;

	for (i = 0; i < MAX_DEFERRED; i++) {
		mutex_lock(&des->lock);
		dev = des->deferred[i];
		des->deferred[i] = NULL;
		mutex_unlock(&des->lock);
		if (!dev)
			continue;
		if (!dev->driver)
			device_attach(dev);
		put_device(dev);
	}
}

static int op_link_claim(struct gmsl_des *des, u32 l, struct device *client,
			 const struct gmsl_des_gmsl1_cfg *g1, unsigned int timeout_ms)
{
	struct gmsl_des_link *link;
	unsigned int p;
	int ret;

	if (l >= GMSL_DES_NUM_LINKS || !des->links[l].present)
		return -ENOENT;
	link = &des->links[l];
	if (link->info.mode == GMSL_DES_MODE_GMSL1 && !g1) {
		dev_err(client, "link %c is GMSL1: camera must pass its GMSL1 settings\n", 'A' + l);
		return -EINVAL;
	}

	if (link->info.mode == GMSL_DES_MODE_GMSL2) {
		mutex_lock(&des->lock);
		if (des_gmsl1_pending(des) &&
		    time_before(jiffies, des->probe_jiffies + msecs_to_jiffies(gmsl1_first_ms))) {
			des_note_deferred(des, client);
			mutex_unlock(&des->lock);
			dev_info(client, "link %c (GMSL2) waits for the GMSL1 link(s) to come up first\n",
				 'A' + l);
			return -EPROBE_DEFER;
		}
		mutex_unlock(&des->lock);
	}

	mutex_lock(&des->claim_lock);
	mutex_lock(&des->lock);
	if (link->client) {
		dev_err(client, "link %c already claimed by %s\n", 'A' + l, dev_name(link->client));
		ret = -EBUSY;
		goto err;
	}
	for (p = 0; p < GMSL_DES_NUM_PORTS; p++)
		if (des->port_streaming[p]) {
			dev_err(client, "cannot bring link %c up while MIPI port %c streams\n",
				'A' + l, 'A' + p);
			ret = -EBUSY;
			goto err;
		}

	ret = des_link_configure(des, l, g1, timeout_ms);
	if (ret) {
		des->links_enabled &= ~BIT(l);
		des_write(des, REG_GMSL1_EN, des->links_enabled);
		des_write(des, REG_PIPE_BASE(link->info.pipe) + PIPE_MAP_EN, 0);
		goto err;
	}
	link->client = client;
	link->up = true;
	dev_info(des->dev, "link %c (%s, pipe %c) -> MIPI port %c VC%u DT 0x%02x, %u lanes @ %llu Mbps/lane, for %s\n",
		 'A' + l, link->info.mode == GMSL_DES_MODE_GMSL1 ? "GMSL1" : "GMSL2",
		 'X' + link->info.pipe, 'A' + link->info.mipi_port, link->info.vc,
		 link->info.data_type, link->info.lanes,
		 div_u64(link->info.link_freq * 2, 1000000), dev_name(client));
	mutex_unlock(&des->lock);
	return 0;	/* claim_lock held until link_release() */

err:
	mutex_unlock(&des->lock);
	mutex_unlock(&des->claim_lock);
	return ret;
}

static void op_link_release(struct gmsl_des *des, u32 l)
{
	mutex_unlock(&des->claim_lock);
}

static void op_link_drop(struct gmsl_des *des, u32 l)
{
	struct gmsl_des_link *link;

	if (l >= GMSL_DES_NUM_LINKS)
		return;
	link = &des->links[l];
	mutex_lock(&des->lock);
	if (link->client) {
		des_write(des, REG_PIPE_BASE(link->info.pipe) + PIPE_MAP_EN, 0);
		/*
		 * Leave the GMSL link enabled and locked: the serializer keeps
		 * its state (e.g. a remapped address) for the next probe.
		 */
		link->client = NULL;
	}
	mutex_unlock(&des->lock);
}

static int op_link_locked(struct gmsl_des *des, u32 l)
{
	u8 v = 0;
	int ret;

	if (l >= GMSL_DES_NUM_LINKS || !des->links[l].present)
		return -ENOENT;
	mutex_lock(&des->lock);
	ret = des_link_lock(des, l, &v);
	mutex_unlock(&des->lock);
	return ret ?: v;
}

static int op_port_stream(struct gmsl_des *des, u32 l, bool on)
{
	unsigned int p;
	int ret = 0;

	if (l >= GMSL_DES_NUM_LINKS || !des->links[l].present)
		return -ENOENT;
	p = des->links[l].info.mipi_port;

	mutex_lock(&des->lock);
	if (on) {
		if (des->port_streaming[p]++ == 0)
			ret = des_update(des, REG_MIPI_PHY2, PHY_RUN(p), PHY_RUN(p));
	} else if (des->port_streaming[p] && --des->port_streaming[p] == 0) {
		ret = des_update(des, REG_MIPI_PHY2, PHY_RUN(p), 0);
	}
	mutex_unlock(&des->lock);
	return ret;
}

static ssize_t op_status(struct gmsl_des *des, u32 l, char *buf)
{
	const struct gmsl_des_link_info *li;
	u8 lock = 0, en = 0, csi = 0, phy = 0, map_en = 0, dest = 0, mode = 0;
	u16 base;

	if (l >= GMSL_DES_NUM_LINKS || !des->links[l].present)
		return sysfs_emit(buf, "link %c not in device tree\n", 'A' + l);
	li = &des->links[l].info;
	base = REG_PIPE_BASE(li->pipe);

	mutex_lock(&des->lock);
	des_link_lock(des, l, &lock);
	des_read(des, REG_GMSL1_EN, &en);
	des_read(des, REG_BACKTOP12, &csi);
	des_read(des, REG_MIPI_PHY2, &phy);
	des_read(des, REG_REG6, &mode);
	des_read(des, base + PIPE_MAP_EN, &map_en);
	des_read(des, base + PIPE_DPHY_DEST, &dest);
	mutex_unlock(&des->lock);

	return sysfs_emit(buf,
		"link=%c mode=%s pipe=%c port=%c vc=%u dt=0x%02x lanes=%u link_freq=%llu\n"
		"locked=%u link_en=0x%02x reg6=0x%02x csi_out=0x%02x phy_stdby_n=0x%x port_streaming=%u\n"
		"pipe_map_en=0x%02x dphy_dest=0x%02x\n",
		'A' + l, li->mode == GMSL_DES_MODE_GMSL1 ? "gmsl1" : "gmsl2",
		'X' + li->pipe, 'A' + li->mipi_port, li->vc, li->data_type,
		li->lanes, li->link_freq,
		lock, en, mode, csi, phy >> 4, des->port_streaming[li->mipi_port],
		map_en, dest);
}

const struct gmsl_des_ops gmsl_max9296a_ops = {
	.version = GMSL_DES_OPS_VERSION,
	.get = op_get,
	.put = op_put,
	.link_info = op_link_info,
	.link_claim = op_link_claim,
	.link_release = op_link_release,
	.link_drop = op_link_drop,
	.link_locked = op_link_locked,
	.port_stream = op_port_stream,
	.status = op_status,
};
EXPORT_SYMBOL_GPL(gmsl_max9296a_ops);

/* ------------------------------------------------------------------ */
/* Driver                                                              */

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gmsl_des *des = i2c_get_clientdata(to_i2c_client(dev));
	ssize_t n = 0;
	u32 l;

	for (l = 0; l < GMSL_DES_NUM_LINKS; l++)
		if (des->links[l].present)
			n += op_status(des, l, buf + n);
	return n;
}
static DEVICE_ATTR_RO(status);

static int des_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct gmsl_des *des;
	u8 id;
	int ret;

	des = devm_kzalloc(dev, sizeof(*des), GFP_KERNEL);
	if (!des)
		return -ENOMEM;
	des->i2c = i2c;
	des->dev = dev;
	mutex_init(&des->lock);
	mutex_init(&des->claim_lock);
	INIT_DELAYED_WORK(&des->retry_work, des_retry_work);
	i2c_set_clientdata(i2c, des);

	ret = des_parse_dt(des);
	if (ret)
		return ret;

	ret = des_read(des, REG_DEV_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "no answer at 0x%02x\n", i2c->addr);
	if (id != DEV_ID_MAX9296A)
		dev_warn(dev, "device id 0x%02x, expected 0x%02x (MAX9296A)\n", id, DEV_ID_MAX9296A);

	ret = des_chip_init(des);
	if (ret)
		return dev_err_probe(dev, ret, "chip init failed\n");

	ret = device_create_file(dev, &dev_attr_status);
	if (ret)
		return ret;

	dev_info(dev, "MAX9296A ready: links %s%s, ports %s%s\n",
		 des->links[0].present ? (des->links[0].info.mode == GMSL_DES_MODE_GMSL1 ? "A:gmsl1 " : "A:gmsl2 ") : "",
		 des->links[1].present ? (des->links[1].info.mode == GMSL_DES_MODE_GMSL1 ? "B:gmsl1" : "B:gmsl2") : "",
		 des->port_present[0] ? "A " : "", des->port_present[1] ? "B" : "");
	des->probe_jiffies = jiffies;
	WRITE_ONCE(des->ready, true);
	if (des_gmsl1_pending(des))
		schedule_delayed_work(&des->retry_work,
				      msecs_to_jiffies(gmsl1_first_ms) + 1);
	return 0;
}

static void des_remove(struct i2c_client *i2c)
{
	struct gmsl_des *des = i2c_get_clientdata(i2c);

	WRITE_ONCE(des->ready, false);
	cancel_delayed_work_sync(&des->retry_work);
	des_retry_work(&des->retry_work.work);	/* drops remaining references */
	device_remove_file(&i2c->dev, &dev_attr_status);
	/* clients are unbound first (device links); quiesce the outputs */
	des_update(des, REG_MIPI_PHY2, 0xf0, 0x00);
	des_update(des, REG_BACKTOP12, BACKTOP12_CSI_OUT_EN, 0);
	mutex_destroy(&des->claim_lock);
	mutex_destroy(&des->lock);
}

static const struct of_device_id des_of_match[] = {
	{ .compatible = "gmsl,max9296a-hub" },
	{ }
};
MODULE_DEVICE_TABLE(of, des_of_match);

static struct i2c_driver des_driver = {
	.driver = {
		.name = "gmsl_max9296a",
		.of_match_table = des_of_match,
	},
	.probe = des_probe,
	.remove = des_remove,
};
module_i2c_driver(des_driver);

MODULE_DESCRIPTION("MAX9296A GMSL1/GMSL2 deserializer hub for camera drivers");
MODULE_LICENSE("GPL");
