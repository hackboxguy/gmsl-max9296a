// SPDX-License-Identifier: GPL-2.0
/*
 * MAX9296A dual GMSL2/GMSL1 deserializer, as a hub for camera drivers.
 *
 * This driver owns the deserializer: reset, power over coax, the mode of each
 * link (GMSL1 or GMSL2), link enables, video pipes and their DT/VC maps, the
 * two MIPI CSI-2 ports, CSI_OUT_EN (left on) and the per-port PHY standby
 * that starts a port's output. Cameras call in through the ops table in
 * gmsl_max9296a.h. Normally it registers no V4L2 subdev: each camera stays the
 * CSI-2 source towards its own receiver. With a "ports" graph in DT (both
 * links on one MIPI port, one CSI-2 receiver for two cameras) it registers a
 * subdev between the cameras and the receiver; see "One MIPI port for both
 * cameras" below.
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
 * Two GMSL2 cameras (LINK_CFG = both links): both serializers and both
 * sensors power up at the same I2C addresses, so this driver brings each GMSL2
 * link up on its own (LINK_CFG = that link) and, for links whose DT node has
 * gmsl,ser-addr, moves the serializer to that address, programs its I2C
 * address translation (sensor alias -> real address) and TX stream ID. Once
 * every GMSL2 link in DT is up, it selects both links. A link whose camera
 * powers up at another GMSL2 rate (gmsl,native-rate-gbps) is locked at that
 * rate and then re-rated, serializer first, because the MAX9296A has one
 * GMSL2 rate for both links.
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
#include <linux/of_graph.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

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
#define REG_BACKTOP21		0x031c	/* [7:4] bpp8dbl pipe U..X */
#define REG_BACKTOP24		0x031f	/* [7:4] bpp8dbl_mode pipe U..X */
#define  BPP8DBL(p)		BIT(4 + (p))
#define REG_MIPI_TX51(c)	(0x0433 + 0x40 * (c))	/* MIPI controller c */
#define  TX51_ALT_MEM_MAP_8	BIT(1)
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

/* ---- GMSL2 serializer (MAX9295A / MAX96717 family) ---- */
#define SER_REG0		0x0000	/* [7:1] device address */
#define SER_REG1		0x0001	/* [3:2] TX_RATE: 1 = 3 Gbps, 2 = 6 Gbps */
#define  SER_TX_RATE		GENMASK(3, 2)
#define SER_I2C_SRC(n)		(0x0042 + 2 * (n))	/* [7:1] alias */
#define SER_I2C_DST(n)		(0x0043 + 2 * (n))	/* [7:1] real address */
#define SER_TX3(p)		(0x0053 + 4 * (p))	/* [1:0] TX stream ID of pipe p */
#define SER_BPP8DBL		0x0312	/* bit p: pipe p 8-bit double */
#define SER_SOFT_BPP(p)		(0x031c + (p))	/* [5] enable, [4:0] bpp */
#define SER_DEF_ADDR		0x40
#define MAX_XLATE		2
/* TX source ID registers, set to the new address (upstream max_ser_fix_tx_ids) */
static const u16 ser_tr3_regs[] = { 0x007b, 0x0083, 0x008b, 0x0093, 0x00a3, 0x00ab };

/* subdev pads (shared-port mode): sinks = links, then one source per receiver channel */
#define DES_MAX_CHANNELS	4
#define DES_PAD_SINK(l)		(l)
#define DES_PAD_SOURCE(c)	(GMSL_DES_NUM_LINKS + (c))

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
	u32 native_rate_gbps;		/* serializer power-up rate */
	bool rerated;			/* serializer moved to rate_gbps */
	/* serializer set up by this driver (GMSL2, optional) */
	u8 ser_def_addr;		/* power-up address */
	u8 ser_addr;			/* gmsl,ser-addr, 0 = leave it */
	u32 xlate[MAX_XLATE][2];	/* alias, real */
	unsigned int n_xlate;
	u32 ser_pipe;			/* serializer pipe of the video */
	bool dbl8;			/* 8-bit double pixel mode */
	bool alive;			/* split: serializer answered after the last reselect */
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
	bool split;			/* two GMSL2 links: brought up one by one */
	u8 selected;			/* split: LINK_CFG mask last written */
	bool ready;
	unsigned long probe_jiffies;
	struct delayed_work retry_work;	/* re-attach deferred GMSL2 clients */
	struct device *deferred[MAX_DEFERRED];

	/* one MIPI port for both cameras: subdev between them and the receiver */
	bool has_sd;
	u32 sd_port;			/* the shared MIPI port */
	unsigned int n_channels;	/* receiver channels = source pads */
	int chan_link[DES_MAX_CHANNELS];	/* link of each source pad, -1: none */
	struct v4l2_subdev sd;
	struct media_pad pads[GMSL_DES_NUM_LINKS + DES_MAX_CHANNELS];
	struct v4l2_ctrl_handler ctrls;
	s64 sd_link_freq;
	struct v4l2_async_notifier nf;
	struct mutex sd_lock;		/* cam[], cam_pad[], cam_streaming */
	struct v4l2_subdev *cam[GMSL_DES_NUM_LINKS];
	unsigned int cam_pad[GMSL_DES_NUM_LINKS];
	u8 cam_streaming;		/* links whose camera this subdev started */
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

/* registers of a serializer behind the deserializer (16-bit address) */
static int ser_write(struct gmsl_des *des, u8 addr, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	struct i2c_msg msg = { .addr = addr, .len = 3, .buf = buf };

	return des_xfer(des, &msg, 1);
}

static int ser_read(struct gmsl_des *des, u8 addr, u16 reg, u8 *val)
{
	u8 buf[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{ .addr = addr, .len = 2, .buf = buf },
		{ .addr = addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	return des_xfer(des, msgs, 2);
}

static int ser_update(struct gmsl_des *des, u8 addr, u16 reg, u8 mask, u8 val)
{
	u8 v;
	int ret = ser_read(des, addr, reg, &v);

	if (ret)
		return ret;
	return ser_write(des, addr, reg, (v & ~mask) | (val & mask));
}

/* ------------------------------------------------------------------ */
/* Device tree                                                         */

/* Optional serializer properties of a GMSL2 link. */
static int des_parse_ser(struct gmsl_des *des, struct device_node *np, u32 l)
{
	struct gmsl_des_link *link = &des->links[l];
	u32 v, x[2 * MAX_XLATE];
	int n, i;

	link->native_rate_gbps = link->rate_gbps;
	of_property_read_u32(np, "gmsl,native-rate-gbps", &link->native_rate_gbps);
	if (link->native_rate_gbps != 3 && link->native_rate_gbps != 6)
		return dev_err_probe(des->dev, -EINVAL, "%pOF: gmsl,native-rate-gbps must be 3 or 6\n", np);

	v = SER_DEF_ADDR;
	of_property_read_u32(np, "gmsl,ser-default-addr", &v);
	link->ser_def_addr = v;
	if (!of_property_read_u32(np, "gmsl,ser-addr", &v)) {
		if (v < 0x08 || v > 0x77 || v == des->i2c->addr)
			return dev_err_probe(des->dev, -EINVAL, "%pOF: bad gmsl,ser-addr\n", np);
		link->ser_addr = v;
	}
	link->ser_pipe = 2;	/* Z: the video pipe of the MAX96717 */
	of_property_read_u32(np, "gmsl,ser-pipe", &link->ser_pipe);
	if (link->ser_pipe >= GMSL_DES_NUM_PIPES)
		return dev_err_probe(des->dev, -EINVAL, "%pOF: bad gmsl,ser-pipe\n", np);
	link->dbl8 = of_property_read_bool(np, "gmsl,bpp8-double");

	n = of_property_count_u32_elems(np, "gmsl,i2c-translate");
	if (n > 0) {
		if (n % 2 || n > 2 * MAX_XLATE || !link->ser_addr)
			return dev_err_probe(des->dev, -EINVAL,
					     "%pOF: gmsl,i2c-translate needs gmsl,ser-addr and 1..%d <alias real> pairs\n",
					     np, MAX_XLATE);
		of_property_read_u32_array(np, "gmsl,i2c-translate", x, n);
		for (i = 0; i < n / 2; i++) {
			if (x[2 * i] > 0x77 || x[2 * i + 1] > 0x77)
				return dev_err_probe(des->dev, -EINVAL, "%pOF: bad gmsl,i2c-translate\n", np);
			link->xlate[i][0] = x[2 * i];
			link->xlate[i][1] = x[2 * i + 1];
		}
		link->n_xlate = n / 2;
	}
	return 0;
}

/*
 * Two GMSL2 links: the serializers must be moved to distinct addresses, the
 * aliases must not collide, and the stream IDs must differ (the pipes select
 * their stream by ID only).
 */
static int des_check_dual(struct gmsl_des *des)
{
	struct gmsl_des_link *a = &des->links[0], *b = &des->links[1];
	struct gmsl_des_link *k[2] = { a, b };
	unsigned int i, j, m, n;

	if (!a->ser_addr || !b->ser_addr || a->ser_addr == b->ser_addr)
		return dev_err_probe(des->dev, -EINVAL,
				     "two GMSL2 links need distinct gmsl,ser-addr\n");
	/* the TX source ID is the address' low 3 bits (upstream fix_tx_ids) */
	if ((a->ser_addr & 7) == (b->ser_addr & 7))
		return dev_err_probe(des->dev, -EINVAL,
				     "two GMSL2 links: gmsl,ser-addr must differ in the low 3 bits\n");
	if (a->info.stream_id == b->info.stream_id)
		return dev_err_probe(des->dev, -EINVAL,
				     "two GMSL2 links need distinct gmsl,stream-id\n");
	if (a->info.mipi_port == b->info.mipi_port && a->dbl8 != b->dbl8)
		return dev_err_probe(des->dev, -EINVAL,
				     "links on one MIPI port must agree on gmsl,bpp8-double\n");

	/*
	 * Each link needs a translation (an untranslated address reaches both
	 * links), and no alias may equal a real address on either link, a
	 * serializer address or the deserializer's.
	 */
	for (m = 0; m < 2; m++) {
		if (!k[m]->n_xlate)
			return dev_err_probe(des->dev, -EINVAL,
					     "two GMSL2 links: link %c needs gmsl,i2c-translate\n", 'A' + m);
		for (i = 0; i < k[m]->n_xlate; i++) {
			u32 alias = k[m]->xlate[i][0];

			if (alias == des->i2c->addr)
				goto clash;
			for (n = 0; n < 2; n++) {
				if (alias == k[n]->ser_addr || alias == k[n]->ser_def_addr)
					goto clash;
				for (j = 0; j < k[n]->n_xlate; j++) {
					if (alias == k[n]->xlate[j][1])
						goto clash;
					if ((n != m || j != i) && alias == k[n]->xlate[j][0])
						goto clash;
				}
			}
		}
	}
	return 0;
clash:
	return dev_err_probe(des->dev, -EINVAL, "two GMSL2 links: I2C alias clash\n");
}

/*
 * Optional "ports" graph: port@0 / port@1 are the link A / link B cameras,
 * port@2 the CSI-2 receiver both links share. Without it each camera
 * connects to its receiver itself and no subdev is registered.
 *
 * The output endpoint may carry gmsl,channels = <cA cB>: the receiver
 * channel (= source pad order) of each link, for receivers whose channels
 * are not all alike (rp1-cfe: channel 1 is metadata only, so <0 2>).
 */
static int des_parse_graph(struct gmsl_des *des)
{
	struct device *dev = des->dev;
	struct device_node *ep;
	u32 ch[GMSL_DES_NUM_LINKS] = { 0, 1 };
	int port = -1, l, n;

	ep = of_graph_get_endpoint_by_regs(dev->of_node, 2, -1);
	if (!ep)
		return 0;
	n = of_property_count_u32_elems(ep, "gmsl,channels");
	if (n > 0 && (n != GMSL_DES_NUM_LINKS ||
		      of_property_read_u32_array(ep, "gmsl,channels", ch, n))) {
		dev_err(dev, "%pOF: gmsl,channels needs one entry per link\n", ep);
		of_node_put(ep);
		return -EINVAL;
	}
	of_node_put(ep);
	if (ch[0] >= DES_MAX_CHANNELS || ch[1] >= DES_MAX_CHANNELS || ch[0] == ch[1])
		return dev_err_probe(dev, -EINVAL, "gmsl,channels: two distinct channels below %d\n",
				     DES_MAX_CHANNELS);

	for (n = 0; n < DES_MAX_CHANNELS; n++)
		des->chan_link[n] = -1;
	des->n_channels = 0;
	for (l = 0; l < GMSL_DES_NUM_LINKS; l++) {
		if (!des->links[l].present)
			continue;
		if (port >= 0 && des->links[l].info.mipi_port != port)
			return dev_err_probe(dev, -EINVAL,
					     "a ports graph needs both links on one MIPI port\n");
		port = des->links[l].info.mipi_port;
		ep = of_graph_get_endpoint_by_regs(dev->of_node, l, -1);
		if (!ep)
			return dev_err_probe(dev, -EINVAL, "link %c has no camera in the ports graph (port@%d)\n",
					     'A' + l, l);
		of_node_put(ep);
		des->chan_link[ch[l]] = l;
		des->n_channels = max(des->n_channels, ch[l] + 1);
	}
	if (port < 0)
		return dev_err_probe(dev, -EINVAL, "ports graph without links\n");
	des->sd_port = port;
	des->has_sd = true;
	return 0;
}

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
			ret = des_parse_ser(des, child, l);
			if (ret)
				goto put_links;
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
	/* Two links on one MIPI port are told apart by their virtual channel. */
	if (des->links[0].present && des->links[1].present &&
	    des->links[0].info.mipi_port == des->links[1].info.mipi_port &&
	    des->links[0].info.vc == des->links[1].info.vc) {
		ret = dev_err_probe(dev, -EINVAL, "both links on MIPI port %c need distinct gmsl,vc\n",
				    'A' + des->links[0].info.mipi_port);
		goto put_links;
	}
	if (n_gmsl2 == 2) {
		ret = des_check_dual(des);
		if (ret)
			goto put_links;
		des->split = true;
	}
	ret = des_parse_graph(des);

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

static u8 rate_code(u32 gbps)
{
	return gbps == 6 ? 2 : 1;
}

/*
 * Select a GMSL2 link and wait for it to lock. @rate: RX_RATE code to set
 * first (0: leave it). Without a GMSL1 link up, this resets the data path;
 * with one up, only a rate change does (the measured mixed-mode rule).
 */
static int des_gmsl2_lock(struct gmsl_des *des, u32 l, u8 rate, unsigned int timeout_ms)
{
	bool reset = rate || !des_any_up(des, GMSL_DES_MODE_GMSL1);
	u8 ctrl0 = des->split ? CTRL0_REG_ENABLE | BIT(l) : des_ctrl0_gmsl2(des);
	int ret;

	if (rate) {
		ret = des_update(des, REG_RX_RATE, 0x03, rate);
		if (ret)
			return ret;
	}
	ret = des_write(des, REG_CTRL0, (reset ? CTRL0_RESET_ONESHOT : 0) | ctrl0);
	if (ret)
		return ret;
	if (des->split)
		des->selected = BIT(l);
	msleep(DELAY_MS);
	return des_wait_lock(des, l, timeout_ms);
}

/* The serializer of link @l answers at its power-up or its new address. */
static int des_ser_find(struct gmsl_des *des, u32 l, u8 *addr)
{
	const struct gmsl_des_link *link = &des->links[l];
	u8 cand[2] = { link->ser_def_addr, link->ser_addr }, v;
	unsigned int i, j;

	for (i = 0; i < 10; i++) {
		for (j = 0; j < ARRAY_SIZE(cand); j++) {
			if (!cand[j])
				continue;
			if (!ser_read(des, cand[j], SER_REG0, &v) && v) {
				*addr = cand[j];
				return 0;
			}
		}
		msleep(50);
	}
	dev_err(des->dev, "link %c: no serializer at 0x%02x%s\n", 'A' + l,
		link->ser_def_addr, link->ser_addr ? " or its gmsl,ser-addr" : "");
	return -ENODEV;
}

/*
 * Bring a GMSL2 link up: at the serializer's power-up rate first when that
 * differs from the link rate, re-rate the serializer, then the deserializer.
 * If the link does not lock at the power-up rate, the serializer may already
 * run at the link rate (deserializer driver reloaded): try that.
 */
static int des_gmsl2_up(struct gmsl_des *des, u32 l, unsigned int timeout_ms)
{
	struct gmsl_des_link *link = &des->links[l];
	u8 target = rate_code(link->rate_gbps), sa;
	int ret;

	if (link->native_rate_gbps == link->rate_gbps)
		return des_gmsl2_lock(des, l, 0, timeout_ms);
	if (link->rerated) {
		ret = des_gmsl2_lock(des, l, target, timeout_ms);
		if (ret != -ENOLINK)
			return ret;
		/* serializer lost power since (back at its native rate)? */
		dev_info(des->dev, "link %c: no lock at %u Gbps, re-rating again\n",
			 'A' + l, link->rate_gbps);
		link->rerated = false;
	}

	ret = des_gmsl2_lock(des, l, rate_code(link->native_rate_gbps), timeout_ms);
	if (!ret) {
		ret = des_ser_find(des, l, &sa);
		if (ret) {
			/* leave the shared rate at the link rate for the other link */
			des_update(des, REG_RX_RATE, 0x03, target);
			return ret;
		}
		/* the link drops with this write; an error here is not fatal */
		if (ser_update(des, sa, SER_REG1, SER_TX_RATE, target << 2))
			dev_warn(des->dev, "link %c: serializer rate write not acknowledged\n", 'A' + l);
		dev_info(des->dev, "link %c: serializer 0x%02x re-rated %u -> %u Gbps\n",
			 'A' + l, sa, link->native_rate_gbps, link->rate_gbps);
	} else {
		dev_info(des->dev, "link %c: no lock at %u Gbps, trying %u Gbps\n",
			 'A' + l, link->native_rate_gbps, link->rate_gbps);
	}
	ret = des_gmsl2_lock(des, l, target, timeout_ms);
	if (!ret)
		link->rerated = true;
	return ret;
}

/*
 * Serializer setup owned by this driver (GMSL2 link locked and, with two
 * GMSL2 links, the only one selected): address, TX source IDs, I2C address
 * translation, TX stream ID, 8-bit double pixel mode.
 */
static int des_ser_setup(struct gmsl_des *des, u32 l)
{
	struct gmsl_des_link *link = &des->links[l];
	unsigned int i;
	u8 sa, v;
	int ret;

	ret = des_ser_find(des, l, &sa);
	if (ret)
		return ret;

	if (link->ser_addr && sa != link->ser_addr) {
		ret = ser_write(des, sa, SER_REG0, link->ser_addr << 1);
		if (ret)
			return ret;
		msleep(10);
		ret = ser_read(des, link->ser_addr, SER_REG0, &v);
		if (ret) {
			dev_err(des->dev, "link %c: serializer not at 0x%02x after the move\n",
				'A' + l, link->ser_addr);
			return ret;
		}
		dev_info(des->dev, "link %c: serializer 0x%02x -> 0x%02x\n",
			 'A' + l, sa, link->ser_addr);
		sa = link->ser_addr;
	}
	if (link->ser_addr) {
		for (i = 0; i < ARRAY_SIZE(ser_tr3_regs); i++) {
			ret = ser_write(des, sa, ser_tr3_regs[i], sa);
			if (ret)
				return ret;
		}
		for (i = 0; i < link->n_xlate; i++) {
			ret = ser_write(des, sa, SER_I2C_SRC(i), link->xlate[i][0] << 1) ?:
			      ser_write(des, sa, SER_I2C_DST(i), link->xlate[i][1] << 1);
			if (ret)
				return ret;
		}
		ret = ser_update(des, sa, SER_TX3(link->ser_pipe), 0x03, link->info.stream_id);
		if (ret)
			return ret;
	}
	if (link->dbl8) {
		/* two 8-bit pixels per 16-bit word: halves the pipe's pixel rate */
		ret = ser_update(des, sa, SER_BPP8DBL, BIT(link->ser_pipe), BIT(link->ser_pipe)) ?:
		      ser_write(des, sa, SER_SOFT_BPP(link->ser_pipe), 0x20 | 16);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * Deserializer side of 8-bit double pixel mode for the link's pipe and port
 * (the reset default is off; ALT_MEM_MAP_8 is per port, see des_check_dual()).
 */
static int des_dbl8(struct gmsl_des *des, u32 l)
{
	const struct gmsl_des_link_info *li = &des->links[l].info;
	u8 on = 0xff;
	u8 ctrl = li->mipi_port ? 2 : 1;	/* MIPI controller of the port */

	return des_update(des, REG_BACKTOP21, BPP8DBL(li->pipe), on) ?:
	       des_update(des, REG_BACKTOP24, BPP8DBL(li->pipe), on) ?:
	       des_update(des, REG_MIPI_TX51(ctrl), TX51_ALT_MEM_MAP_8, on);
}

/*
 * Two GMSL2 links, brought up one at a time: once every one in DT is up,
 * select them all (LINK_CFG = 3). This re-trains both links, so it is done
 * before any port streams; with only some up, select those.
 */
static void des_split_select(struct gmsl_des *des)
{
	u8 up = 0, all = 0, v;
	unsigned int l;

	for (l = 0; l < GMSL_DES_NUM_LINKS; l++) {
		if (!des->links[l].present || des->links[l].info.mode != GMSL_DES_MODE_GMSL2)
			continue;
		all |= BIT(l);
		if (des->links[l].up)
			up |= BIT(l);
	}
	if (!up || up == des->selected)
		return;
	if (des_write(des, REG_CTRL0, CTRL0_RESET_ONESHOT | CTRL0_REG_ENABLE | up))
		return;
	des->selected = up;
	msleep(DELAY_MS);
	des_wait_lock(des, 0, 1000);	/* 0x0013: one lock bit on the MAX9296A */
	/*
	 * The MAX9296A has no per-link lock bit, so check each link by
	 * reading its serializer at its own address.
	 */
	for (l = 0; l < GMSL_DES_NUM_LINKS; l++) {
		struct gmsl_des_link *link = &des->links[l];
		unsigned int i;

		if (!(up & BIT(l)))
			continue;
		link->alive = false;
		for (i = 0; i < 10 && !link->alive; i++) {
			link->alive = !ser_read(des, link->ser_addr, SER_REG0, &v);
			if (!link->alive)
				msleep(50);
		}
		if (!link->alive)
			dev_err(des->dev, "link %c: serializer 0x%02x not answering with LINK_CFG=%u\n",
				'A' + l, link->ser_addr, up);
	}
	if (up == all)
		dev_info(des->dev, "both GMSL2 links selected (LINK_CFG=3)\n");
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
	if (li->mode == GMSL_DES_MODE_GMSL2 && des->links[l].dbl8) {
		ret = des_dbl8(des, l);
		if (ret)
			return ret;
	}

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
	if (li->mode == GMSL_DES_MODE_GMSL1) {
		ret = des_write(des, REG_CTRL0, CTRL0_RESET_ONESHOT |
				CTRL0_AUTO_LINK | CTRL0_REG_ENABLE | (l + 1));
		if (ret)
			return ret;
		msleep(DELAY_MS);
		ret = des_wait_lock(des, l, timeout_ms);
	} else {
		ret = des_gmsl2_up(des, l, timeout_ms);
	}
	if (ret == -ENOLINK)
		dev_err(des->dev, "link %c (%s): no lock - camera not connected / no PoC?\n",
			'A' + l, li->mode == GMSL_DES_MODE_GMSL1 ? "GMSL1" : "GMSL2");
	if (ret)
		return ret;
	if (li->mode == GMSL_DES_MODE_GMSL2 &&
	    (des->links[l].ser_addr || des->links[l].dbl8)) {
		ret = des_ser_setup(des, l);
		if (ret)
			return ret;
	}
	if (li->mode == GMSL_DES_MODE_GMSL1 && des_n_gmsl2(des)) {
		ret = des_write(des, REG_CTRL0, des_ctrl0_gmsl2(des));
		if (ret)
			return ret;
	}
	/*
	 * A data-path reset or reselect re-trains links that were already up.
	 * Two GMSL2 links: the others are deselected until des_split_select().
	 */
	for (o = 0; o < GMSL_DES_NUM_LINKS && !des->split; o++)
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
		if (des->split) {
			/* link disabled: it is not up any more; back to the others */
			link->up = false;
			link->alive = false;
			des_split_select(des);
		}
		goto err;
	}
	link->client = client;
	link->up = true;
	link->alive = true;	/* its serializer just answered (des_ser_setup) */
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
	if (des->split) {
		mutex_lock(&des->lock);
		des_split_select(des);
		mutex_unlock(&des->lock);
	}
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

	/*
	 * Two GMSL2 links: another camera's bring-up reselects links, which
	 * would cut this stream; wait for it (claim to release) to finish.
	 */
	if (on && des->split)
		mutex_lock(&des->claim_lock);
	mutex_lock(&des->lock);
	if (on && des->split && !des->links[l].alive) {
		dev_err(des->dev, "link %c: not answering since both links were selected\n", 'A' + l);
		ret = -ENOLINK;
	} else if (on) {
		if (des->port_streaming[p]++ == 0)
			ret = des_update(des, REG_MIPI_PHY2, PHY_RUN(p), PHY_RUN(p));
	} else if (des->port_streaming[p] && --des->port_streaming[p] == 0) {
		ret = des_update(des, REG_MIPI_PHY2, PHY_RUN(p), 0);
	}
	mutex_unlock(&des->lock);
	if (on && des->split)
		mutex_unlock(&des->claim_lock);
	return ret;
}

/* Text dump of link @l, appended at @at of a sysfs page buffer. */
static ssize_t des_status_at(struct gmsl_des *des, u32 l, char *buf, int at)
{
	const struct gmsl_des_link_info *li;
	const struct gmsl_des_link *link;
	u8 lock = 0, en = 0, csi = 0, phy = 0, map_en = 0, dest = 0, mode = 0;
	u8 rate = 0, ctrl0 = 0;
	u16 base;

	if (l >= GMSL_DES_NUM_LINKS || !des->links[l].present)
		return sysfs_emit_at(buf, at, "link %c not in device tree\n", 'A' + l);
	link = &des->links[l];
	li = &link->info;
	base = REG_PIPE_BASE(li->pipe);

	mutex_lock(&des->lock);
	des_link_lock(des, l, &lock);
	des_read(des, REG_GMSL1_EN, &en);
	des_read(des, REG_BACKTOP12, &csi);
	des_read(des, REG_MIPI_PHY2, &phy);
	des_read(des, REG_REG6, &mode);
	des_read(des, base + PIPE_MAP_EN, &map_en);
	des_read(des, base + PIPE_DPHY_DEST, &dest);
	des_read(des, REG_RX_RATE, &rate);
	des_read(des, REG_CTRL0, &ctrl0);
	mutex_unlock(&des->lock);

	return sysfs_emit_at(buf, at,
		"link=%c mode=%s pipe=%c port=%c vc=%u dt=0x%02x lanes=%u link_freq=%llu\n"
		"locked=%u link_en=0x%02x reg6=0x%02x csi_out=0x%02x phy_stdby_n=0x%x port_streaming=%u\n"
		"pipe_map_en=0x%02x dphy_dest=0x%02x rx_rate=%u ctrl0=0x%02x\n"
		"rate_gbps=%u native_rate_gbps=%u rerated=%u ser_addr=0x%02x stream_id=%u bpp8_double=%u\n",
		'A' + l, li->mode == GMSL_DES_MODE_GMSL1 ? "gmsl1" : "gmsl2",
		'X' + li->pipe, 'A' + li->mipi_port, li->vc, li->data_type,
		li->lanes, li->link_freq,
		lock, en, mode, csi, phy >> 4, des->port_streaming[li->mipi_port],
		map_en, dest, rate & 3, ctrl0,
		link->rate_gbps, link->native_rate_gbps, link->rerated,
		link->ser_addr ?: link->ser_def_addr, li->stream_id, link->dbl8);
}

static ssize_t op_status(struct gmsl_des *des, u32 l, char *buf)
{
	return des_status_at(des, l, buf, 0);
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
/* One MIPI port for both cameras (V4L2 subdev)                        */

/*
 * With both links on one MIPI port, the two cameras reach one CSI-2 receiver
 * and are told apart by virtual channel. A receiver takes one source subdev,
 * so this subdev stands between them:
 *
 *   camera A -> pad 0 (sink)            pad 2 + cA (source) -> receiver
 *   camera B -> pad 1 (sink)            pad 2 + cB (source) -> receiver
 *
 * Source pads are in receiver channel order (gmsl,channels; unassigned ones
 * are placeholders). Each source pad reports its link's VC and data type in
 * get_frame_desc and the camera's format; LINK_FREQ is the shared port's.
 * s_stream() starts or stops the cameras behind it whose receiver channel is
 * in use. The receiver starts its source once, when all of its linked
 * channels stream, so the cameras on a shared port start and stop together.
 *
 * Restarting one receiver channel while the other streams is not supported:
 * rp1-cfe then resets its D-PHY under the running port and calls s_stream(1)
 * again, which the V4L2 core refuses (WARN) before it reaches this driver, so
 * the port cannot be restarted from here and both channels stall. Stop both
 * channels and start them again. Stop streaming before unbinding a camera.
 */
struct des_asc {
	struct v4l2_async_connection base;
	u32 link;
};

static struct gmsl_des *sd_to_des(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gmsl_des, sd);
}

/* Link behind @pad, or -EINVAL for a placeholder pad. */
static int des_pad_link(struct gmsl_des *des, unsigned int pad)
{
	if (pad < GMSL_DES_NUM_LINKS)
		return des->links[pad].present ? pad : -EINVAL;
	pad -= GMSL_DES_NUM_LINKS;
	if (pad >= des->n_channels || des->chan_link[pad] < 0)
		return -EINVAL;
	return des->chan_link[pad];
}

/*
 * The camera of @pad's link and its source pad; -EPIPE if not bound yet.
 * Called with sd_lock held, kept across the call into the camera (unbind
 * takes sd_lock too).
 */
static int des_pad_cam(struct gmsl_des *des, unsigned int pad,
		       struct v4l2_subdev **cam, unsigned int *cam_pad)
{
	int l = des_pad_link(des, pad);

	lockdep_assert_held(&des->sd_lock);
	if (l < 0)
		return l;
	*cam = des->cam[l];
	*cam_pad = des->cam_pad[l];
	return *cam ? 0 : -EPIPE;
}

static int des_sd_get_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct gmsl_des *des = sd_to_des(sd);
	struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	struct v4l2_subdev *cam;
	int ret;

	mutex_lock(&des->sd_lock);
	ret = des_pad_cam(des, fmt->pad, &cam, &f.pad) ?:
	      v4l2_subdev_call_state_active(cam, pad, get_fmt, &f);
	mutex_unlock(&des->sd_lock);
	if (ret)
		return ret;
	fmt->format = f.format;
	return 0;
}

/*
 * Formats are the camera's, with no state of this subdev: an active set goes
 * to the camera, a try set is answered with the active format (tries nothing).
 */
static int des_sd_set_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct gmsl_des *des = sd_to_des(sd);
	struct v4l2_subdev_format f = { .which = V4L2_SUBDEV_FORMAT_ACTIVE };
	struct v4l2_subdev *cam;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return des_sd_get_fmt(sd, state, fmt);
	f.format = fmt->format;
	mutex_lock(&des->sd_lock);
	ret = des_pad_cam(des, fmt->pad, &cam, &f.pad) ?:
	      v4l2_subdev_call_state_active(cam, pad, set_fmt, &f);
	mutex_unlock(&des->sd_lock);
	if (ret)
		return ret;
	fmt->format = f.format;
	return 0;
}

static int des_sd_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct gmsl_des *des = sd_to_des(sd);
	struct v4l2_subdev_mbus_code_enum c = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE, .index = code->index,
	};
	struct v4l2_subdev *cam;
	int ret;

	mutex_lock(&des->sd_lock);
	ret = des_pad_cam(des, code->pad, &cam, &c.pad) ?:
	      v4l2_subdev_call_state_active(cam, pad, enum_mbus_code, &c);
	mutex_unlock(&des->sd_lock);
	if (ret)
		return ret;
	code->code = c.code;
	return 0;
}

static int des_sd_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct gmsl_des *des = sd_to_des(sd);
	const struct gmsl_des_link_info *li;
	int l;

	if (pad < GMSL_DES_NUM_LINKS)
		return -EINVAL;
	l = des_pad_link(des, pad);
	if (l < 0)
		return l;
	li = &des->links[l].info;
	memset(fd, 0, sizeof(*fd));
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0].bus.csi2.vc = li->vc;
	fd->entry[0].bus.csi2.dt = li->data_type;
	return 0;
}

/*
 * Any pad: one port carries everything, and rp1-cfe asks on pad 0 (a sink
 * pad here) for the lanes.
 */
static int des_sd_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *cfg)
{
	struct gmsl_des *des = sd_to_des(sd);

	memset(cfg, 0, sizeof(*cfg));
	cfg->type = V4L2_MBUS_CSI2_DPHY;
	cfg->bus.mipi_csi2.num_data_lanes = des->port_lanes[des->sd_port];
	cfg->link_freq = des->port_freq[des->sd_port];
	return 0;
}

static void des_sd_stop(struct gmsl_des *des)
{
	u32 l;

	for (l = 0; l < GMSL_DES_NUM_LINKS; l++) {
		if (!(des->cam_streaming & BIT(l)))
			continue;
		if (des->cam[l])
			v4l2_subdev_call(des->cam[l], video, s_stream, 0);
		des->cam_streaming &= ~BIT(l);
	}
}

/*
 * Is link @l's receiver channel in use? Our source pad always has its
 * (immutable) link to the receiver; whether that channel goes anywhere is
 * on the receiver's side. For a receiver laid out like rp1-cfe's csi2 (N sink
 * pads, then N source pads in the same order) that is the link from its
 * matching source pad; for any other receiver assume it is in use.
 */
static bool des_sd_link_used(struct gmsl_des *des, u32 l)
{
	struct media_pad *rx_in, *rx_out;
	struct media_entity *rx;
	unsigned int c, i, n_sinks = 0;

	for (c = 0; c < des->n_channels; c++)
		if (des->chan_link[c] == l)
			break;
	if (c == des->n_channels)
		return false;
	rx_in = media_pad_remote_pad_first(&des->pads[DES_PAD_SOURCE(c)]);
	if (!rx_in)
		return false;
	rx = rx_in->entity;
	for (i = 0; i < rx->num_pads; i++)
		if (rx->pads[i].flags & MEDIA_PAD_FL_SINK)
			n_sinks++;
	if (rx->num_pads != 2 * n_sinks)
		return true;
	for (i = 0; i < n_sinks; i++)
		if (!(rx->pads[i].flags & MEDIA_PAD_FL_SINK) ||
		    !(rx->pads[n_sinks + i].flags & MEDIA_PAD_FL_SOURCE))
			return true;
	rx_out = &rx->pads[n_sinks + rx_in->index];
	return media_pad_remote_pad_first(rx_out) != NULL;
}

/*
 * Start the cameras whose receiver channel is in use (the receiver drops the
 * other's packets anyway). One failing fails the stream: its channel would
 * never deliver and, as the receiver pairs its channels, stall the other.
 */
static int des_sd_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct gmsl_des *des = sd_to_des(sd);
	int ret = 0;
	u32 l;

	mutex_lock(&des->sd_lock);
	if (!enable) {
		des_sd_stop(des);
		goto out;
	}
	if (des->cam_streaming)
		goto out;
	for (l = 0; l < GMSL_DES_NUM_LINKS; l++) {
		if (!des_sd_link_used(des, l))
			continue;
		if (!des->cam[l]) {
			dev_err(des->dev, "link %c: channel in use but no camera bound\n", 'A' + l);
			ret = -EPIPE;
			break;
		}
		ret = v4l2_subdev_call(des->cam[l], video, s_stream, 1);
		if (ret) {
			dev_err(des->dev, "link %c: camera %s did not start (%d)\n",
				'A' + l, des->cam[l]->name, ret);
			break;
		}
		des->cam_streaming |= BIT(l);
	}
	if (ret)
		des_sd_stop(des);
out:
	mutex_unlock(&des->sd_lock);
	return ret;
}

static const struct v4l2_subdev_video_ops des_sd_video_ops = {
	.s_stream = des_sd_s_stream,
};

static const struct v4l2_subdev_pad_ops des_sd_pad_ops = {
	.enum_mbus_code = des_sd_enum_mbus_code,
	.get_fmt = des_sd_get_fmt,
	.set_fmt = des_sd_set_fmt,
	.get_frame_desc = des_sd_get_frame_desc,
	.get_mbus_config = des_sd_get_mbus_config,
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops des_sd_ops = {
	.video = &des_sd_video_ops,
	.pad = &des_sd_pad_ops,
};

static const struct media_entity_operations des_sd_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int des_nf_bound(struct v4l2_async_notifier *nf, struct v4l2_subdev *cam,
			struct v4l2_async_connection *asc)
{
	struct gmsl_des *des = container_of(nf, struct gmsl_des, nf);
	u32 l = container_of(asc, struct des_asc, base)->link;
	int pad, ret;

	pad = media_entity_get_fwnode_pad(&cam->entity, asc->match.fwnode,
					  MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return dev_err_probe(des->dev, pad, "link %c: %s has no source pad\n",
				     'A' + l, cam->name);
	ret = media_create_pad_link(&cam->entity, pad, &des->sd.entity,
				    DES_PAD_SINK(l),
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		return ret;
	mutex_lock(&des->sd_lock);
	des->cam[l] = cam;
	des->cam_pad[l] = pad;
	mutex_unlock(&des->sd_lock);
	dev_info(des->dev, "link %c: %s -> MIPI port %c VC%u\n", 'A' + l, cam->name,
		 'A' + des->sd_port, des->links[l].info.vc);
	return 0;
}

static void des_nf_unbind(struct v4l2_async_notifier *nf, struct v4l2_subdev *cam,
			  struct v4l2_async_connection *asc)
{
	struct gmsl_des *des = container_of(nf, struct gmsl_des, nf);
	u32 l = container_of(asc, struct des_asc, base)->link;

	mutex_lock(&des->sd_lock);
	des->cam_streaming &= ~BIT(l);
	des->cam[l] = NULL;
	mutex_unlock(&des->sd_lock);
}

static const struct v4l2_async_notifier_operations des_nf_ops = {
	.bound = des_nf_bound,
	.unbind = des_nf_unbind,
};

static int des_sd_register(struct gmsl_des *des)
{
	struct v4l2_subdev *sd = &des->sd;
	struct v4l2_ctrl *ctrl;
	unsigned int i, n_pads = GMSL_DES_NUM_LINKS + des->n_channels;
	u32 l;
	int ret;

	/* not v4l2_i2c_subdev_init(): the i2c clientdata stays the gmsl_des */
	v4l2_subdev_init(sd, &des_sd_ops);
	sd->owner = THIS_MODULE;
	sd->dev = des->dev;
	v4l2_i2c_subdev_set_name(sd, des->i2c, NULL, NULL);
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &des_sd_entity_ops;
	for (i = 0; i < n_pads; i++)
		des->pads[i].flags = i < GMSL_DES_NUM_LINKS ? MEDIA_PAD_FL_SINK
							    : MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, n_pads, des->pads);
	if (ret)
		return ret;

	/* the receiver sets its D-PHY rate from LINK_FREQ */
	des->sd_link_freq = des->port_freq[des->sd_port];
	v4l2_ctrl_handler_init(&des->ctrls, 1);
	ctrl = v4l2_ctrl_new_int_menu(&des->ctrls, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				      &des->sd_link_freq);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ret = des->ctrls.error;
	if (ret)
		goto err_ctrls;
	sd->ctrl_handler = &des->ctrls;

	v4l2_async_subdev_nf_init(&des->nf, sd);
	des->nf.ops = &des_nf_ops;
	for (l = 0; l < GMSL_DES_NUM_LINKS; l++) {
		struct fwnode_handle *ep;
		struct des_asc *asc;

		if (!des->links[l].present)
			continue;
		ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(des->dev), l, 0,
						     FWNODE_GRAPH_ENDPOINT_NEXT);
		if (!ep) {
			ret = -EINVAL;
			goto err_nf;
		}
		asc = v4l2_async_nf_add_fwnode_remote(&des->nf, ep, struct des_asc);
		fwnode_handle_put(ep);
		if (IS_ERR(asc)) {
			ret = PTR_ERR(asc);
			goto err_nf;
		}
		asc->link = l;
	}
	ret = v4l2_async_nf_register(&des->nf);
	if (ret)
		goto err_nf;
	ret = v4l2_async_register_subdev(sd);
	if (ret)
		goto err_nf_unreg;
	dev_info(des->dev, "one MIPI port (%c) for both links: subdev %s, %u source pads\n",
		 'A' + des->sd_port, sd->name, des->n_channels);
	return 0;

err_nf_unreg:
	v4l2_async_nf_unregister(&des->nf);
err_nf:
	v4l2_async_nf_cleanup(&des->nf);
err_ctrls:
	v4l2_ctrl_handler_free(&des->ctrls);
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void des_sd_unregister(struct gmsl_des *des)
{
	v4l2_async_nf_unregister(&des->nf);
	v4l2_async_nf_cleanup(&des->nf);
	v4l2_async_unregister_subdev(&des->sd);
	v4l2_ctrl_handler_free(&des->ctrls);
	media_entity_cleanup(&des->sd.entity);
}

/* ------------------------------------------------------------------ */
/* Driver                                                              */

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct gmsl_des *des = i2c_get_clientdata(to_i2c_client(dev));
	ssize_t n = 0;
	u32 l;

	for (l = 0; l < GMSL_DES_NUM_LINKS; l++)
		if (des->links[l].present)
			n += des_status_at(des, l, buf, n);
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
	mutex_init(&des->sd_lock);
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
	if (des->has_sd) {
		ret = des_sd_register(des);
		if (ret) {
			device_remove_file(dev, &dev_attr_status);
			return dev_err_probe(dev, ret, "subdev registration failed\n");
		}
	}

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

	if (des->has_sd)
		des_sd_unregister(des);
	WRITE_ONCE(des->ready, false);
	cancel_delayed_work_sync(&des->retry_work);
	des_retry_work(&des->retry_work.work);	/* drops remaining references */
	device_remove_file(&i2c->dev, &dev_attr_status);
	/* clients are unbound first (device links); quiesce the outputs */
	des_update(des, REG_MIPI_PHY2, 0xf0, 0x00);
	des_update(des, REG_BACKTOP12, BACKTOP12_CSI_OUT_EN, 0);
	mutex_destroy(&des->sd_lock);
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
