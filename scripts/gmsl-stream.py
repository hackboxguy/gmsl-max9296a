#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Live MJPEG-over-HTTP view of every GMSL camera behind the MAX9296A on a
Raspberry Pi 5, for VLC or a browser on another machine.

    gmsl-stream [--port 8080] [--quality 90] [--full]

Each camera found in the rp1-cfe media graphs gets its own URL:

    http://<pi>:8080/oms    OMS  (VB1940, 2560x1984 GREY; half size by default)
    http://<pi>:8080/dms    DMS  (VD56G4, 1124x1364 GREY)
    http://<pi>:8080/1mp    1MP  (1280x960 UYVY, sent in colour)
    http://<pi>:8080/       index of the cameras found

Append ?full or ?half to a URL to choose the size (default: frames wider
than 2000 pixels are halved, or --full for all full size). Full-size OMS
runs at about 15 fps (one CPU core of JPEG encoding); frames the encoder
cannot keep up with are dropped, so latency does not build up. With two
cameras of the same type the second name gets its sensor's I2C address
appended (e.g. dms-11).

View:  VLC -> Media -> Open Network Stream -> http://<pi-ip>:8080/oms
       (Show more options -> Caching 0 ms; or: vlc --network-caching=0 URL)
       Open a second VLC window for the second camera.

Why MJPEG over HTTP: full-size frames uncompressed are more than gigabit
Ethernet carries (OMS: ~1.2 Gbit/s), VLC cannot play raw RTP video, and
RTP/JPEG (RFC 2435) cannot describe frames wider than 2040 pixels. Each JPEG
frame is independent, so latency stays low.

A camera streams only while a viewer is connected, one viewer per camera
(a second one gets 503). Cameras on their own CSI-2 port start and stop on
their own. Cameras sharing one port (the *-1csi overlay parameters) start
and stop together: the receiver only runs them as a pair. A camera started
for its partner's viewer uses the default size, and a later viewer of it
gets whatever size it already runs at.
"""
import argparse
import http.server
import re
import subprocess
import sys
import threading
import urllib.parse

BOUNDARY = "gmslframe"
DES = "gmsl_max9296a"

# sensor driver -> name, media-bus format, size, V4L2 / GStreamer pixel formats
CAMERAS = {
    "vb1940": ("oms", "Y8_1X8", 2560, 1984, "GREY", "GRAY8", "raw"),
    "vb56g4a": ("dms", "Y8_1X8", 1124, 1364, "GREY", "GRAY8", "raw"),
    "gmsl1mp": ("1mp", "UYVY8_1X16", 1280, 960, "UYVY", "UYVY", "smpte170m"),
}
# rp1-cfe video node of each receiver channel (channel 1 is metadata only)
CHANNEL_NODE = {0: "rp1-cfe-csi2_ch0", 2: "rp1-cfe-csi2_ch2", 3: "rp1-cfe-csi2_ch3"}
NCHAN = 4   # rp1-cfe csi2: sink pads 0..3, source pads 4..7


def run(cmd):
    return subprocess.run(cmd, check=True, capture_output=True, text=True).stdout


def parse_topology(topo):
    """{entity name: {pad: [(dir, remote entity, remote pad)]}} from media-ctl -p."""
    ents, ent, pad = {}, None, None
    for line in topo.splitlines():
        m = re.match(r"^- entity \d+: (.+?) \(\d+ pads?", line)
        if m:
            ent, pad = m.group(1), None
            ents[ent] = {}
            continue
        m = re.match(r"^\tpad(\d+):", line)
        if m and ent is not None:
            pad = int(m.group(1))
            ents[ent][pad] = []
            continue
        m = re.match(r'^\t\t(<-|->) "(.+)":(\d+)', line)
        if m and ent is not None and pad is not None:
            ents[ent][pad].append((m.group(1), m.group(2), int(m.group(3))))
    return ents


def des_channels(des_entity):
    """Receiver channel of link A and B: DT gmsl,channels (default 0 1)."""
    m = re.search(r"(\d+)-00([0-9a-f]{2})$", des_entity)
    path = f"/sys/bus/i2c/devices/{m.group(1)}-00{m.group(2)}/of_node/ports/port@2/endpoint/gmsl,channels"
    try:
        raw = open(path, "rb").read()
        return [int.from_bytes(raw[i:i + 4], "big") for i in range(0, len(raw), 4)]
    except OSError:
        return [0, 1]


def camera_driver(entity):
    """'vb1940 10-0012' / 'gmsl1mp a 10-0042' -> (driver, address) or None."""
    m = re.match(r"^(\S+) (?:\S+ )?\d+-00([0-9a-f]{2})$", entity)
    if not m or m.group(1) not in CAMERAS:
        return None
    return m.group(1), m.group(2)


def find_groups():
    """One group per rp1-cfe media device: [(dev, [(entity, drv, addr, channel)])]."""
    groups = []
    for i in range(16):
        dev = f"/dev/media{i}"
        try:
            topo = run(["media-ctl", "-d", dev, "-p"])
        except (subprocess.CalledProcessError, FileNotFoundError):
            continue
        if "rp1-cfe" not in topo:
            continue
        ents = parse_topology(topo)
        des = next((e for e in ents if e.startswith(DES + " ")), None)
        members = []
        if des:     # one port for both cameras: sink pad = link, channel from DT
            chans = des_channels(des)
            for link, links in ents[des].items():
                for d, remote, _ in links:
                    cd = camera_driver(remote)
                    if d == "<-" and cd and link < len(chans):
                        members.append((remote, cd[0], cd[1], chans[link]))
        else:       # camera straight on the receiver: channel 0
            for e in ents:
                cd = camera_driver(e)
                if cd:
                    members.append((e, cd[0], cd[1], 0))
                    break
        if members:
            groups.append((dev, sorted(members, key=lambda m: m[3])))
    return groups


def setup_graph(dev, members):
    """Route every member to its channel's video node; return the nodes."""
    run(["media-ctl", "-d", dev, "-r"])
    nodes = []
    for entity, drv, _, ch in members:
        _, mbus, w, h, v4l2fmt, _, cs = CAMERAS[drv]
        fmt = f"[fmt:{mbus}/{w}x{h} field:none colorspace:{cs}]"
        if v4l2fmt == "UYVY":  # 1MP: the sensor pad carries the format too
            run(["media-ctl", "-d", dev, "-V", f'"{entity}":0 {fmt}'])
        for pad in (ch, NCHAN + ch):
            run(["media-ctl", "-d", dev, "-V", f'"csi2":{pad} {fmt}'])
        run(["media-ctl", "-d", dev, "-l", f'"csi2":{NCHAN + ch} -> "{CHANNEL_NODE[ch]}":0 [1]'])
        node = run(["media-ctl", "-d", dev, "-e", CHANNEL_NODE[ch]]).strip()
        run(["v4l2-ctl", "-d", node, f"--set-fmt-video=width={w},height={h},pixelformat={v4l2fmt}"])
        nodes.append(node)
    return nodes


def pipeline(node, spec, half, quality):
    _, _, w, h, _, gstfmt, _ = spec
    scale = (["videoscale", "!", f"video/x-raw,width={w // 2},height={h // 2}", "!"]
             if half else [])
    convert = ["videoconvert", "!"] if gstfmt == "UYVY" else []
    return (["gst-launch-1.0", "-q",
             "v4l2src", f"device={node}", "io-mode=mmap", "!",
             f"video/x-raw,format={gstfmt},width={w},height={h}", "!",
             # one-frame leaky queue: drop frames rather than add latency
             "queue", "leaky=downstream", "max-size-buffers=1", "!"]
            + scale + convert +
            ["jpegenc", f"quality={quality}", "!",
             "multipartmux", f"boundary={BOUNDARY}", "!",
             "fdsink", "fd=1"])


def read_parts(stream):
    """Yield the JPEG frames of a multipartmux stream."""
    while True:
        line = stream.readline()
        if not line:
            return
        if not line.startswith(b"--"):
            continue
        length = None
        while True:
            h = stream.readline()
            if not h:
                return
            if h in (b"\r\n", b"\n"):
                break
            k, _, v = h.decode("latin-1").partition(":")
            if k.strip().lower() == "content-length":
                length = int(v)
        if length is None:
            continue
        data = stream.read(length)
        if len(data) < length:
            return
        yield data


class Camera:
    def __init__(self, name, entity, drv, node, group):
        self.name, self.entity, self.spec = name, entity, CAMERAS[drv]
        self.node, self.group = node, group
        self.viewer = None          # [frame, Condition] of the connected viewer
        self.half = None            # size it runs at (None: stopped)
        self.proc = None


class Group:
    """Cameras on one receiver: started by the first viewer, stopped after the last."""

    def __init__(self, quality, full_default):
        self.cams, self.lock = [], threading.Lock()
        self.quality, self.full_default = quality, full_default

    def default_half(self, cam):
        return not self.full_default and cam.spec[2] > 2000

    def _reader(self, cam, proc):
        for frame in read_parts(proc.stdout):
            v = cam.viewer
            if v:
                with v[1]:
                    v[0] = frame        # newest frame wins: no latency build-up
                    v[1].notify()
        v = cam.viewer
        if v and cam.proc is proc:      # not a newer run's viewer
            with v[1]:
                v[0] = b""              # end of stream
                v[1].notify()

    def attach(self, cam, half):
        """Register a viewer of @cam; start the group if idle. None if busy."""
        with self.lock:
            if cam.viewer:
                return None
            cam.viewer = [None, threading.Condition()]
            if not any(c.proc for c in self.cams):
                for c in self.cams:
                    c.half = half if c is cam else self.default_half(c)
                    c.proc = subprocess.Popen(
                        pipeline(c.node, c.spec, c.half, self.quality),
                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                    threading.Thread(target=self._reader, args=(c, c.proc),
                                     daemon=True).start()
            return cam.viewer

    def detach(self, cam):
        with self.lock:
            cam.viewer = None
            if any(c.viewer for c in self.cams):
                return
            for c in self.cams:
                if c.proc:
                    c.proc.terminate()
                    try:
                        c.proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        c.proc.kill()
                    c.proc, c.half = None, None


def make_handler(cams):
    class Handler(http.server.BaseHTTPRequestHandler):
        def index(self):
            rows = "".join(
                f'<li><a href="/{c.name}">{c.name}</a> - {c.entity}, '
                f'{c.spec[2]}x{c.spec[3]} {c.spec[4]} ({c.node}'
                f'{", starts with " + ", ".join(o.name for o in c.group.cams if o is not c) if len(c.group.cams) > 1 else ""})</li>'
                for c in cams.values())
            body = (f"<html><body><h3>GMSL cameras</h3><ul>{rows}</ul>"
                    f"<p>Append ?full or ?half to a URL.</p></body></html>").encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urllib.parse.urlsplit(self.path)
            name = url.path.strip("/")
            if not name:
                self.index()
                return
            cam = cams.get(name)
            if not cam:
                self.send_error(404, f"no camera '{name}' (have: {', '.join(cams)})")
                return
            q = url.query
            half = "half" in q or ("full" not in q and cam.group.default_half(cam))
            v = cam.group.attach(cam, half)
            if not v:
                self.send_error(503, f"{name} busy (one viewer per camera)")
                return
            self.log_message("%s (%s) to %s", name, "half" if cam.half else "full",
                             self.client_address[0])
            try:
                self.send_response(200)
                self.send_header("Content-Type",
                                 f"multipart/x-mixed-replace; boundary={BOUNDARY}")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                while True:
                    with v[1]:
                        # no frame for 10 s: camera stalled (or viewer gone unnoticed)
                        v[1].wait_for(lambda: v[0] is not None, timeout=10)
                        frame, v[0] = v[0], None
                    if not frame:
                        break
                    self.wfile.write(
                        f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n"
                        f"Content-Length: {len(frame)}\r\n\r\n".encode() + frame + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                cam.group.detach(cam)
                self.log_message("%s: viewer %s gone", name, self.client_address[0])

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--quality", type=int, default=90)
    ap.add_argument("--full", action="store_true",
                    help="full size by default for every camera")
    a = ap.parse_args()
    cams, seen = {}, set()
    for dev, members in find_groups():
        group = Group(a.quality, a.full)
        for (entity, drv, addr, _), node in zip(members, setup_graph(dev, members)):
            base = CAMERAS[drv][0]
            name = base if base not in seen else f"{base}-{addr}"
            seen.add(base)
            cam = Camera(name, entity, drv, node, group)
            group.cams.append(cam)
            cams[name] = cam
    if not cams:
        sys.exit("no GMSL camera found in the media graphs (drivers loaded? overlay?)")
    srv = http.server.ThreadingHTTPServer(("0.0.0.0", a.port), make_handler(cams))
    srv.daemon_threads = True
    for c in cams.values():
        shared = [o.name for o in c.group.cams if o is not c]
        print(f"{c.name}: http://<this-pi>:{a.port}/{c.name}  ({c.entity}, {c.node}"
              f"{', starts with ' + ', '.join(shared) if shared else ''})", flush=True)
    print("Ctrl-C to stop", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
