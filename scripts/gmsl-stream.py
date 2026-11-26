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

Append ?full or ?half to a URL to choose the size per viewer (default:
frames wider than 2000 pixels are halved, or --full for all full size).
Full-size OMS runs at about 15 fps (one CPU core of JPEG encoding); frames
the encoder cannot keep up with are dropped, so latency does not build up.
With two cameras of the same type the second name gets its sensor's I2C
address appended (e.g. dms-11).

View:  VLC -> Media -> Open Network Stream -> http://<pi-ip>:8080/oms
       (Show more options -> Caching 0 ms; or: vlc --network-caching=0 URL)
       Open a second VLC window for the second camera.

Why MJPEG over HTTP: full-size frames uncompressed are more than gigabit
Ethernet carries (OMS: ~1.2 Gbit/s), VLC cannot play raw RTP video, and
RTP/JPEG (RFC 2435) cannot describe frames wider than 2040 pixels. Each JPEG
frame is independent, so latency stays low.

A camera streams only while a viewer is connected, one viewer per camera
(a second one gets 503). Cameras stream independently of each other.
"""
import argparse
import http.server
import re
import shutil
import subprocess
import sys
import threading
import urllib.parse

BOUNDARY = "gmslframe"

# sensor driver -> name, media-bus format, size, V4L2 / GStreamer pixel formats
CAMERAS = {
    "vb1940": ("oms", "Y8_1X8", 2560, 1984, "GREY", "GRAY8", "raw"),
    "vb56g4a": ("dms", "Y8_1X8", 1124, 1364, "GREY", "GRAY8", "raw"),
    "gmsl1mp": ("1mp", "UYVY8_1X16", 1280, 960, "UYVY", "UYVY", "smpte170m"),
}


def run(cmd):
    return subprocess.run(cmd, check=True, capture_output=True, text=True).stdout


def find_cameras():
    """One camera per rp1-cfe media device: (name, media dev, sensor entity, spec)."""
    found = []
    for i in range(16):
        dev = f"/dev/media{i}"
        try:
            topo = run(["media-ctl", "-d", dev, "-p"])
        except (subprocess.CalledProcessError, FileNotFoundError):
            continue
        # "<driver> [<link>] <bus>-00<addr>", e.g. "vb1940 10-0012", "gmsl1mp a 10-0042"
        m = re.search(r"^- entity \d+: ((\S+) (?:\S+ )?\d+-00([0-9a-f]{2})) \(", topo, re.M)
        if not m or m.group(2) not in CAMERAS:
            continue
        found.append((dev, m.group(1), m.group(2), m.group(3)))
    cams, seen = [], set()
    for dev, entity, drv, addr in found:
        spec = CAMERAS[drv]
        name = spec[0] if spec[0] not in seen else f"{spec[0]}-{addr}"
        seen.add(spec[0])
        cams.append((name, dev, entity, spec))
    return cams


def setup_graph(dev, entity, spec):
    """Route the sensor through the rp1-cfe graph; return the video node."""
    _, mbus, w, h, v4l2fmt, _, cs = spec
    fmt = f"[fmt:{mbus}/{w}x{h} field:none colorspace:{cs}]"
    run(["media-ctl", "-d", dev, "-r"])
    run(["media-ctl", "-d", dev, "-l", '"csi2":4 -> "rp1-cfe-csi2_ch0":0 [1]'])
    if v4l2fmt == "UYVY":  # 1MP: the sensor pad carries the format too
        run(["media-ctl", "-d", dev, "-V", f'"{entity}":0 {fmt}'])
    for pad in (0, 4):
        run(["media-ctl", "-d", dev, "-V", f'"csi2":{pad} {fmt}'])
    node = run(["media-ctl", "-d", dev, "-e", "rp1-cfe-csi2_ch0"]).strip()
    run(["v4l2-ctl", "-d", node, f"--set-fmt-video=width={w},height={h},pixelformat={v4l2fmt}"])
    return node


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


class Camera:
    def __init__(self, name, dev, entity, spec):
        self.name, self.dev, self.entity, self.spec = name, dev, entity, spec
        self.node = setup_graph(dev, entity, spec)
        self.busy = threading.Lock()


def make_handler(cams, quality, full_default):
    class Handler(http.server.BaseHTTPRequestHandler):
        def index(self):
            rows = "".join(
                f'<li><a href="/{c.name}">{c.name}</a> - {c.entity}, '
                f'{c.spec[2]}x{c.spec[3]} {c.spec[4]} ({c.node})</li>'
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
            if not cam.busy.acquire(blocking=False):
                self.send_error(503, f"{name} busy (one viewer per camera)")
                return
            q = url.query
            half = ("half" in q) or (not full_default and "full" not in q
                                     and cam.spec[2] > 2000)
            proc = None
            try:
                self.send_response(200)
                self.send_header("Content-Type",
                                 f"multipart/x-mixed-replace; boundary={BOUNDARY}")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                proc = subprocess.Popen(pipeline(cam.node, cam.spec, half, quality),
                                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                self.log_message("%s (%s) to %s", name, "half" if half else "full",
                                 self.client_address[0])
                shutil.copyfileobj(proc.stdout, self.wfile, 64 * 1024)
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                if proc:
                    proc.terminate()
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                self.log_message("%s: viewer %s gone, camera stopped", name,
                                 self.client_address[0])
                cam.busy.release()

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--quality", type=int, default=90)
    ap.add_argument("--full", action="store_true",
                    help="full size by default for every camera")
    a = ap.parse_args()
    cams = {name: Camera(name, dev, entity, spec)
            for name, dev, entity, spec in find_cameras()}
    if not cams:
        sys.exit("no GMSL camera found in the media graphs (drivers loaded? overlay?)")
    srv = http.server.ThreadingHTTPServer(("0.0.0.0", a.port),
                                          make_handler(cams, a.quality, a.full))
    for c in cams.values():
        print(f"{c.name}: http://<this-pi>:{a.port}/{c.name}  ({c.entity}, {c.node})",
              flush=True)
    print("Ctrl-C to stop", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
