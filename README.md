# gmsl-max9296a

Linux driver for the **MAX9296A** dual GMSL2/GMSL1 deserializer as a hub for
camera drivers, for example on the Waveshare MAX9296-GMSL-HAT. It lets cameras
of different types (GMSL1 and GMSL2) share one deserializer, each streaming to
its own CSI-2 receiver.

```
camera A ──GMSL link A──┐                 ┌─ MIPI port A ──> CSI-2 receiver
                        ├─ MAX9296A ──────┤
camera B ──GMSL link B──┘ (gmsl_max9296a) └─ MIPI port B ──> CSI-2 receiver
```

The deserializer driver owns the chip: reset, power over coax, link mode per
link, link enables, video pipes and DT/VC maps, MIPI ports, `CSI_OUT_EN` and
the per-port PHY standby that starts a port. It registers no V4L2 subdev. Each
camera driver stays the CSI-2 source towards its receiver and is a client of
this driver through `include/gmsl_max9296a.h`.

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
- Two GMSL2 links are accepted with a warning (`LINK_CFG=3`, untested on this
  rig).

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
| `a-port`, `b-port` | MIPI port per link: 0 = A (HAT CSI0), 1 = B (HAT CSI1); defaults A→0, B→1 |
| `a-cam0`, `b-cam1` | route link A to Pi CAM0 / link B to Pi CAM1 instead of the default (A→CAM1, B→CAM0) |
| `i2c-cam1` | deserializer I2C via the CAM1 connector |
| `dser-addr`, `link-frequency` | deserializer address, CSI-2 link frequency of both ports |

`cat /sys/bus/i2c/devices/10-0048/status` shows per-link state.

## Status

| configuration (Pi 5 + Waveshare HAT) | state |
|---|---|
| 1MP alone (GMSL1) | validated: 30.46 fps, v4l2-compliance 46/46 |
| VD56G4 alone (GMSL2) | validated: 29.9 fps |
| 1MP (link A) + VD56G4 (link B) together | validated: each camera started and stopped 20 times while the other streamed 2100/2100 frames with no sequence gaps, both orders, after a power cycle |
| two GMSL2 cameras | untested (warning at probe) |
| Jetson Orin | not yet (same driver, different overlay) |

## License

GPL-2.0, see [LICENSE](LICENSE).
