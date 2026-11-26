# gmsl-max9296a

Linux driver for the **MAX9296A** dual GMSL2/GMSL1 deserializer as a hub for
camera drivers, for example on the Waveshare MAX9296-GMSL-HAT. It lets cameras
of different types (GMSL1 and GMSL2) share one deserializer, each streaming to
its own CSI-2 receiver, or both to one receiver on separate virtual channels.

```
camera A ──GMSL link A──┐                 ┌─ MIPI port A ──> CSI-2 receiver
                        ├─ MAX9296A ──────┤
camera B ──GMSL link B──┘ (gmsl_max9296a) └─ MIPI port B ──> CSI-2 receiver
```

The deserializer driver owns the chip: reset, power over coax, link mode per
link, link enables, video pipes and DT/VC maps, MIPI ports, `CSI_OUT_EN` and
the per-port PHY standby that starts a port. Camera drivers are clients of
this driver through `include/gmsl_max9296a.h`. With one receiver per camera it
registers no V4L2 subdev and each camera is the CSI-2 source towards its
receiver. With both cameras on one MIPI port it registers a subdev between the
cameras and the receiver (see [One MIPI port for both cameras](#one-mipi-port-for-both-cameras)).

Camera drivers using it:

| camera | link | driver |
|---|---|---|
| Waveshare GMSL-1MP-Camera-A (MAX96701, YUV422 1280×960) | GMSL1 | `gmsl1mp` (repo `gmsl-1mp-ws`) |
| VD56G4 IR camera (MAX96717F, RAW8 1124×1364) | GMSL2 3 Gbps | `vb56g4a` (repo `gmsl-vd56g4`, client mode) |

## Layout

```
driver/   gmsl_max9296a.ko
include/  gmsl_max9296a.h: client interface (camera repos carry a copy; versioned)
dts/      ws-max9296a-hat-overlay.dts: Raspberry Pi 5 + Waveshare HAT
scripts/  install-pi5.sh: DKMS + overlay
```

The driver has nothing specific to a host SoC; the Pi parts are the overlay and
the installer.

## Device-tree binding

```dts
max9296a: max9296a@48 {
    compatible = "gmsl,max9296a-hub";
    reg = <0x48>;
    gmsl,poc-mfp = <4>;              /* optional: 12 V PoC switched by deserializer MFP4 (Waveshare HAT) */

    mipi-ports {
        #address-cells = <1>; #size-cells = <0>;
        mipi-port@0 { reg = <0>; data-lanes = <1 2 3 4>; link-frequency = /bits/ 64 <300000000>; };  /* port A */
        mipi-port@1 { reg = <1>; data-lanes = <1 2 3 4>; link-frequency = /bits/ 64 <300000000>; };  /* port B */
    };

    links {
        #address-cells = <1>; #size-cells = <0>;
        link@0 {                     /* GMSL1 camera */
            reg = <0>;
            gmsl,mode = "gmsl1";
            gmsl,data-type = <0x1e>; /* CSI-2 DT the pipe emits */
            gmsl,mipi-port = <0>;
            gmsl,vc = <0>;           /* optional, default 0 */
        };
        link@1 {                     /* GMSL2 camera */
            reg = <1>;
            gmsl,mode = "gmsl2";
            gmsl,rate-gbps = <3>;    /* 3 or 6; one rate for both GMSL2 links */
            gmsl,stream-id = <2>;    /* serializer TX stream ID */
            gmsl,pipe = <2>;         /* 0..3 = X, Y, Z, U (GMSL1: fixed X for A, Y for B) */
            gmsl,data-type = <0x2a>;
            gmsl,mipi-port = <1>;
        };
    };
};

camera@10 {
    ...
    gmsl,deserializer = <&max9296a>;
    gmsl,link = <1>;
    port { endpoint { data-lanes = <1 2 3 4>; link-frequencies = /bits/ 64 <300000000>; ... }; };
};
```

- Each pipe maps three packets to the link's MIPI port: video (`gmsl,data-type`),
  frame start and frame end, all on `gmsl,vc`.
- A camera's endpoint must match its MIPI port's lanes and rate. The camera
  driver checks this against `link_info()`.
- Camera-type GMSL1 settings are not in DT. The camera driver passes them at
  claim time.

### Optional GMSL2 link properties (serializer set up by this driver)

```dts
link@0 {
    ...
    gmsl,rate-gbps = <3>;             /* link rate */
    gmsl,native-rate-gbps = <6>;      /* serializer power-up rate, default = link rate */
    gmsl,ser-default-addr = <0x40>;   /* serializer power-up address, default 0x40 */
    gmsl,ser-addr = <0x41>;           /* move the serializer here */
    gmsl,i2c-translate = <0x12 0x10>, <0x55 0x54>;  /* <alias real>, at most 2; needs gmsl,ser-addr */
    gmsl,ser-pipe = <2>;              /* serializer pipe of the video, default 2 (Z) */
    gmsl,bpp8-double;                 /* 8-bit double pixel mode, serializer + deserializer */
};
```

- **Rate change.** With `gmsl,native-rate-gbps` different from
  `gmsl,rate-gbps`, the link is locked at the native rate first, then the
  serializer (`0x0001` TX_RATE) and the deserializer are re-rated and the link
  relocks. If it does not lock at the native rate, the link rate is tried
  (serializer already re-rated, e.g. after a deserializer driver reload).
- **Address move.** With `gmsl,ser-addr`, the serializer is moved there from its
  power-up address and its TX source IDs (`0x7b`, `0x83`, `0x8b`, `0x93`,
  `0xa3`, `0xab`) are set to the new address, as upstream `max_ser_fix_tx_ids`
  does. `gmsl,i2c-translate` programs `0x0042`…`0x0045`. The TX stream ID
  (`0x0053` + 4 × pipe) is set to `gmsl,stream-id`.
  - The **MAX9295A ignores TX_STR_SEL**: it keeps its power-up stream ID (pipe
    Z = 2), measured. Give a MAX9295A link the stream ID of its serializer pipe.
- **8-bit double pixel** (`gmsl,bpp8-double`): serializer `0x0312` bit pipe and
  soft BPP 16 (`0x031c` + pipe = `0x30`); deserializer BACKTOP21/24 bits of the
  pipe and ALT_MEM_MAP_8 of the port's MIPI controller (`0x0433` + 0x40 × c).
  Halves the pixel rate through the pipes: the OMS (2560-wide RAW8) needs it at
  3 Gbps.
- The camera driver then talks to its serializer at `gmsl,ser-addr` and to its
  sensor at the alias (its node's `reg`). Camera nodes carry the same
  `gmsl,ser-addr`.

### Two GMSL2 links

Both serializers power up at the same address, so two GMSL2 links need
distinct `gmsl,ser-addr`, non-clashing aliases and distinct `gmsl,stream-id`
(probe fails otherwise). Each link is brought up with `LINK_CFG` selecting only
that link, so only its serializer answers at the power-up address. When every
GMSL2 link in DT is up (at the last `link_release()`), both links are selected
(`LINK_CFG=3`, data-path reset). A stream start (`port_stream(on)`) waits while
a camera is between `link_claim()` and `link_release()`, because the reselect
re-trains both links. Only one GMSL2 rate exists on the MAX9296A, so both links
must declare the same `gmsl,rate-gbps`.

Checks at probe for two GMSL2 links: serializer addresses differ in their low 3
bits (they become the TX source IDs), every link has at least one
`gmsl,i2c-translate` pair, and no alias equals a real address on either link,
a serializer address or the deserializer's. The MAX9296A has a single lock bit
(`0x0013`), so after selecting both links each one is checked by reading its
serializer at `gmsl,ser-addr`; a link that fails this makes
`port_stream(on)` return `-ENOLINK`.

Camera drivers must hold their claim (`link_claim()` to `link_release()`)
until all probe-time sensor I/O is done, control setup included: while a
claim is released, the other camera's bring-up deselects this link.

Limits:
- A camera's periodic diagnostics (vb1940, vb56g4a) fail for the ~2 s in which
  the other camera's link is brought up at boot, and log I2C errors then; they
  recover once both links are selected.
- A camera that probes while the other camera streams gets `-EBUSY` from
  `link_claim()` and stays unbound until it is re-probed (e.g. `modprobe -r`
  and `modprobe`, or a reboot). Bring both cameras up before streaming.
- Untested: a native-rate re-rate while a GMSL1 link is up (it forces a
  data-path reset), and the GMSL1-first deferral combined with two GMSL2
  links.

### One MIPI port for both cameras

Both links can go out on one MIPI port, told apart by virtual channel, so two
cameras need only one CSI-2 receiver (one FFC cable on the Pi). Give both
links the same `gmsl,mipi-port` and distinct `gmsl,vc`, and add a `ports`
graph to the deserializer node:

```dts
max9296a@48 {
	...
	ports {
		#address-cells = <1>;
		#size-cells = <0>;
		port@0 { reg = <0>; des_in_a: endpoint { remote-endpoint = <&cam_a_ep>; }; };
		port@1 { reg = <1>; des_in_b: endpoint { remote-endpoint = <&cam_b_ep>; }; };
		port@2 {
			reg = <2>;
			des_out: endpoint {
				remote-endpoint = <&csi_ep>;
				data-lanes = <1 2 3 4>;
				gmsl,channels = <0 2>;	/* receiver channel of link A, link B */
			};
		};
	};
};
```

The camera endpoints point at `port@0` / `port@1` instead of a receiver. The
driver then registers a V4L2 subdev (`gmsl_max9296a <bus>-00<addr>`): sink
pad 0/1 = the link A/B camera, then one source pad per receiver channel in
channel order (`gmsl,channels`, default `<0 1>`; unassigned channels get a
placeholder pad). Each source pad reports its link's VC and data type through
`get_frame_desc` and the camera's format; `V4L2_CID_LINK_FREQ` and
`get_mbus_config` give the shared port's rate and lanes (on any pad).
`s_stream()` starts or stops the cameras whose receiver channel is in use,
and fails if one of them does not start. The subdev keeps no format state of
its own: formats are the cameras' (a try set is answered with the active
format). Without a `ports` graph nothing changes.

Rules:
- Links sharing a port need distinct `gmsl,vc` (checked for every
  configuration), and with 8-bit video they must agree on
  `gmsl,bpp8-double`: the port's 8-bit memory map applies to both. A
  non-double 8-bit stream on a double-pixel port arrives as 16-bit pixels.
- Bandwidth: the port carries both cameras (OMS + DMS at 1000 Mbps/lane x 4
  is about 1.6 of 4 Gbit/s).

On the Pi 5 (rp1-cfe):
- Channel 1 of rp1-cfe is metadata only ("embedded"), so the overlay uses
  `gmsl,channels = <0 2>`: link A on `rp1-cfe-csi2_ch0`, link B on
  `rp1-cfe-csi2_ch2`.
- rp1-cfe starts its source once all linked channels stream, so with both
  channel links enabled the two cameras start together. With only one channel
  link enabled only that camera is started.
- Stop and start both video nodes together. While both are linked, stopping
  one stalls the other (rp1-cfe pairs them), and restarting one while the
  other runs resets rp1-cfe's D-PHY under the running port and calls
  `s_stream(1)` a second time, which the V4L2 core refuses with a warning
  (`call_s_stream`) before it reaches this driver: both channels then stall
  until both are stopped and started again (measured). `gmsl-stream` does
  this.
- Stop streaming before unbinding a camera or the deserializer driver:
  rp1-cfe does not survive its source going away while streaming.
- With both channels streaming, rp1-cfe delivers the frames in pairs: both
  buffers carry the same timestamp, at the slower camera's rate, and a pair is
  dropped each time the two cameras' frame starts drift past each other (OMS
  30.24 and DMS 29.90 fps: both 29.9 fps with about one dropped pair every
  3 s). Sequence numbers count delivered buffers only.

## Client interface

```c
ops = gmsl_des_ops_get();                         /* symbol_get(); NULL -> -EPROBE_DEFER */
des = ops->get(des_np, dev);                       /* ERR_PTR(-EPROBE_DEFER) until bound */
ops->link_info(des, link, &info);
ops->link_claim(des, link, dev, gmsl1_cfg, ms);    /* bring the link up; NULL cfg for GMSL2 */
/* ... set up serializer and sensor ... */
ops->link_release(des, link);
/* s_stream(1), after the sensor starts: */
ops->port_stream(des, link, true);
/* s_stream(0): */
ops->port_stream(des, link, false);
/* remove: */
ops->link_drop(des, link); ops->put(des, dev); gmsl_des_ops_put();
```

`struct gmsl_des_gmsl1_cfg` carries a GMSL1 camera's settings:
- writes into its link's GMSL1 block (`0x0b00`/`0x0c00` offsets);
- the soft BPP for its pipe;
- the per-pipe YUV422 8/10-bit mux flag.

The ops table carries `version`, and clients check it at probe.

`port_stream()` never needs to fail a stream. Clients log its errors and carry
on, because on the Pi 5 a failing stream-on goes through an rp1-cfe error path
that has crashed.

## Behaviour this driver encodes (measured on the Waveshare HAT)

1. **Port start.** The MAX9296A starts both MIPI ports as soon as `CSI_OUT_EN`
   is set and any pipe has video. A CSI-2 receiver enabled after its port
   started receives nothing. So `CSI_OUT_EN` stays on, idle ports are held in
   PHY standby (`0x0332` bits 7:4), and `port_stream()` releases a port from the
   camera's `s_stream()`. The other camera's stream is not disturbed.
2. **GMSL1 mode switch.** A link must not be switched to GMSL1 (`0x0006`)
   before its GMSL1 block is written (`0x0b06`…): otherwise the deserializer
   stops answering on I2C. A GMSL1 link stays in its reset-default GMSL2 mode
   until its camera claims it.
3. **`0x0f00` is a link enable for every link**, not only GMSL1.
4. **GMSL1 before GMSL2.** A GMSL1 camera only links up if it comes up before
   the GMSL2 camera's bring-up. Measured with the 1MP + VD56G4; afterwards the
   GMSL1 serializer needs a power cycle. GMSL2 claims therefore return
   `-EPROBE_DEFER` while a GMSL1 link in DT is unclaimed, for at most
   `gmsl1_first_ms` (module parameter, default 10000) after probe. After that
   the driver re-attaches the deferred cameras itself. A GMSL1 camera that
   probes after that window will not lock until the next power cycle. See [Known issues](#known-issues).
5. **Link selection.** A GMSL1 link is reset with `LINK_CFG` selecting it (vendor
   value `0x35`). The GMSL2 link is then selected again without a reset.

## Known issues

### 1. A GMSL1 camera must come up before the GMSL2 camera (open, to be addressed later)

**Symptom.** With a GMSL1 camera (1MP) and a GMSL2 camera (VD56G4) on the same
MAX9296A, the order matters:
- If the GMSL1 camera's link is brought up **after** the GMSL2 camera's driver
  has set up its serializer and sensor, the GMSL1 link never locks
  (`0x0bcb` bit 0 stays 0).
- Retrying the reset (`CTRL0` one-shot), with or without `LINK_CFG` selecting
  the GMSL1 link, doesn't help.
- It recovers only when the cameras are power-cycled: a PoC re-pulse, or a
  power cycle of the board.

**Practical consequence.** While the GMSL2 camera is up, the GMSL1 camera can't
be brought up again:
- no reload of the GMSL1 camera's driver after its link went down;
- no re-plugging it;
- no rebinding it from scratch.

Unloading and reloading `gmsl1mp` *is* fine, because `link_drop()` keeps an
established link up. Re-pulsing PoC is not a way out: it also power-cycles the
GMSL2 camera, which loses its firmware.

**Workaround in the driver.** For up to `gmsl1_first_ms` (module parameter,
default 10000) after the deserializer probes:
- A GMSL2 link claim returns `-EPROBE_DEFER` while a GMSL1 link described in DT
  is still unclaimed.
- The GMSL2 camera's probe is retried as soon as the GMSL1 camera binds.
- When the window ends, the driver re-attaches the deferred cameras itself.

Tested: GMSL1 first, GMSL1 loaded late inside the window, and no GMSL1 camera at
all.

**Limit of the workaround.** A GMSL1 camera whose driver probes after the window
fails until the next power cycle. Examples: a module loaded by hand later, or a
slow boot.

**Ruled out** (measured on the rig):
- the deserializer state the GMSL2 claim leaves behind: the same register writes
  done by hand, without the VD56G4 driver, did not stop the 1MP from locking;
- I2C address sharing: both serializers power up at 0x40, but the MAX96701
  isn't reachable while its link is in its default GMSL2 mode;
- the GMSL1 serializer going to sleep: it still locked 38 s after power-on when
  it was alone;
- Pi-side GPIOs or regulators: the VD56G4 board setup touches none;
- data-path reset or `LINK_CFG` selection on the deserializer.

**Still unknown.** The trigger is somewhere in the VD56G4 driver's bring-up
(MAX96717 serializer tables, sensor boot), and it hasn't been identified.
Suspects for later: the serializer's GPIO/RCLK forwarding setup, and current
draw on the shared PoC rail during sensor boot.

## Install (Raspberry Pi 5)

```sh
sudo ./scripts/install-pi5.sh                    # driver (DKMS) + ws-max9296a-hat overlay
sudo ./scripts/install-pi5.sh a-1mp b-vd56g4     # + config.txt line, then reboot
```

Camera drivers come from their own repos. `gmsl-1mp-ws`'s installer runs this
one first.

### ws-max9296a-hat overlay

| parameter | meaning |
|---|---|
| `a-1mp`, `b-1mp` | 1MP camera on link A (HAT GMSL0) / link B (HAT GMSL1) |
| `a-vd56g4`, `b-vd56g4` | VD56G4 camera on link A / B (one at a time) |
| `a-oms`, `b-oms` | OMS camera (VB1940) on link A / B at 6 Gbps |
| `a-oms-3g` | OMS on link A at 3 Gbps for use with a second GMSL2 camera: re-rated from 6 Gbps, 8-bit double pixel, serializer 0x41, sensor alias 0x12, EEPROM 0x55; sensor CSI-2 lanes at 500 Mbps (`st,mipi-mbps`) |
| `b-vd56g4-dual` | VD56G4 on link B for use with a second GMSL2 camera: serializer 0x42, sensor alias 0x11, stream 1 on pipe Y |
| `oms-dms` | `a-oms-3g` + `b-vd56g4-dual` |
| `a-oms-1csi`, `a-1mp-1csi` | link A camera on the shared port: MIPI port A, VC0, rp1-cfe `csi2_ch0` |
| `b-vd56g4-1csi`, `b-1mp-1csi` | link B camera on the shared port: MIPI port A, VC1, rp1-cfe `csi2_ch2` (VD56G4: serializer 0x42, sensor 0x11, plain 8-bit for use next to a 1MP) |
| `oms-dms-1csi` | OMS + VD56G4 through HAT CSI0 → Pi J4 only (VD56G4 in 8-bit double pixel to match the OMS, so not `a-oms-1csi,b-vd56g4-1csi`, which fails probe) |
| `a-port`, `b-port` | MIPI port per link: 0 = A (HAT CSI0), 1 = B (HAT CSI1); defaults A→0, B→1 |
| `a-cam0`, `b-cam1` | route link A to Pi CAM0 / link B to Pi CAM1 instead of the default (A→CAM1, B→CAM0) |
| `i2c-cam1` | deserializer I2C via the CAM1 connector |
| `dser-addr`, `link-frequency` | deserializer address, CSI-2 link frequency of both ports |

Pick at most one camera per link, and use either `*-1csi` parameters for both
links or none. Two links on one MIPI port always need distinct `gmsl,vc`, so
`a-port`/`b-port` overrides that put both links on one port without the
`*-1csi` parameters now fail probe (they could not be told apart before
either). OMS + 1MP cannot share a port (the OMS needs 500 MHz, the 1MP
300 MHz).

`cat /sys/bus/i2c/devices/10-0048/status` shows per-link state.

### Live view over the network (`gmsl-stream`)

`sudo gmsl-stream` (installed to `/usr/local/bin`) finds every camera in the
rp1-cfe media graphs and serves each as MJPEG over HTTP, one URL per camera:

| URL | camera |
|---|---|
| `http://<pi>:8080/oms` | OMS (VB1940), half size (1280x992) by default, `?full` for 2560x1984 (~15 fps) |
| `http://<pi>:8080/dms` | VD56G4, 1124x1364 |
| `http://<pi>:8080/1mp` | 1MP, 1280x960 in colour |
| `http://<pi>:8080/` | index of the cameras found |

In VLC: Media → Open Network Stream → the URL (Show more options → Caching
0 ms), one window per camera. A camera streams only while its viewer is
connected (one viewer per camera). Cameras on their own ports stream
independently; cameras sharing a port (`*-1csi`) start together when either
gets a viewer and stop when both viewers are gone. Measured over gigabit
Ethernet with 1MP + VD56G4 viewed together: 30 and 29.3 fps.

On a Linux desktop, GStreamer plays it with less latency than VLC
(`gst-plugins-good` for the source and decoder, `gst-plugins-bad` for
`waylandsink`):

```bash
gst-launch-1.0 souphttpsrc location=http://<pi>:8080/1mp is-live=true do-timestamp=true \
  ! multipartdemux ! jpegdec ! videoconvert ! waylandsink sync=false
```

Started over SSH, prefix it with the desktop session's
`XDG_RUNTIME_DIR=/run/user/$(id -u) WAYLAND_DISPLAY=wayland-1` (the socket name
in that directory); without a display, `autovideosink` falls back to `kmssink`,
which fails while a compositor owns the screen.

## Status

| configuration (Pi 5 + Waveshare HAT) | state |
|---|---|
| 1MP alone (GMSL1) | validated: 30.46 fps, v4l2-compliance 46/46 |
| VD56G4 alone (GMSL2) | validated: 29.9 fps |
| 1MP (link A) + VD56G4 (link B) together | validated: each camera started and stopped 20 times while the other streamed 2100/2100 frames with no sequence gaps, both orders, after a power cycle; re-run with the two-GMSL2 changes: both together 600/450 frames, each camera started and stopped 10 times while the other streamed 1500/1500 frames, no sequence gaps |
| OMS alone at 3 Gbps (`a-oms-3g`: re-rate, address move, aliases, double pixel) | validated: cold boot, 100/100 frames at 30.24 fps, 10/10 start/stop |
| OMS (link A) + VD56G4 (link B) together (`oms-dms`) | validated: 3 cold boots, both streaming at once (OMS 300/300 at 30.1 fps, DMS 300/300 at 29.9 fps, no sequence gaps); each camera started and stopped 10 times while the other streamed (DMS 1500/1500 frames, no gaps) |
| OMS + VD56G4 on one MIPI port (`oms-dms-1csi`) | validated: both streaming at once through one receiver, 600/600 frame pairs (29.9 fps, frames paired by rp1-cfe), OMS image checked; one channel linked: OMS 30.24 / DMS 29.90 fps, the other camera not started; 10/10 start/stop of the pair; `gmsl-stream` with both viewers at about 30 fps. Restarting one node while the other streams stalls both (rp1-cfe, see above); stopping and starting both recovers |
| 1MP + 1MP or 1MP + VD56G4 on one MIPI port (`a-1mp-1csi`, `b-1mp-1csi`, `b-vd56g4-1csi`) | untested (overlay only) |
| Jetson Orin | not yet (same driver, different overlay) |

## License

GPL-2.0, see [LICENSE](LICENSE).
