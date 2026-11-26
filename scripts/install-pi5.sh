#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
#
# Install the gmsl_max9296a deserializer driver on Raspberry Pi OS (Pi 5) via
# DKMS, plus the ws-max9296a-hat overlay and the gmsl-stream viewer. Run from
# the repo root:
#
#   sudo ./scripts/install-pi5.sh                     # driver + overlay only
#   sudo ./scripts/install-pi5.sh a-1mp,b-vd56g4      # also set config.txt
#
# Camera drivers (gmsl1mp, vb56g4a) are installed from their own repos; the
# gmsl-1mp-ws installer runs this script first.

set -e
[ "$(id -u)" = 0 ] || { echo "run as root (sudo)" >&2; exit 1; }
cd "$(dirname "$0")/.."

PKG=gmsl_max9296a
VER=$(sed -n 's/^PACKAGE_VERSION="\(.*\)"/\1/p' dkms.conf)
CONFIG=/boot/firmware/config.txt
PARAMS=$(IFS=,; echo "$*")

command -v dkms >/dev/null && command -v dtc >/dev/null || {
	apt-get update >/dev/null
	apt-get install -y dkms device-tree-compiler i2c-tools >/dev/null
}

# driver (DKMS: rebuilt automatically on kernel updates); drop older versions
for v in $(dkms status -m $PKG 2>/dev/null | sed -n "s|^$PKG/\([^,:]*\).*|\1|p" | sort -u); do
	dkms remove -m $PKG -v "$v" --all >/dev/null || true
done
rm -rf /usr/src/$PKG-"$VER"
mkdir -p /usr/src/$PKG-"$VER"
cp -r dkms.conf driver include /usr/src/$PKG-"$VER"/
make -C /usr/src/$PKG-"$VER"/driver clean >/dev/null 2>&1 || true
dkms install -m $PKG -v "$VER"

# gmsl-stream: live MJPEG view of every camera for VLC (python3 + GStreamer)
apt-get install -y python3 gstreamer1.0-tools gstreamer1.0-plugins-base \
	gstreamer1.0-plugins-good >/dev/null
install -m 755 scripts/gmsl-stream.py /usr/local/bin/gmsl-stream

dtc -@ -q -I dts -O dtb -o /boot/firmware/overlays/ws-max9296a-hat.dtbo \
	dts/ws-max9296a-hat-overlay.dts
echo i2c-dev > /etc/modules-load.d/i2c-dev.conf

if [ -n "$PARAMS" ]; then
	cp "$CONFIG" "$CONFIG.bak.$(date +%Y%m%d-%H%M%S)"
	sed -i 's/^camera_auto_detect=1/camera_auto_detect=0/' $CONFIG
	grep -q '^camera_auto_detect=0' $CONFIG || echo camera_auto_detect=0 >> $CONFIG
	sed -i '/^dtoverlay=ws-max9296a-hat/d; /^dtoverlay=ws-gmsl1mp/d' $CONFIG
	echo "dtoverlay=ws-max9296a-hat,$PARAMS" >> $CONFIG
	echo "config.txt: dtoverlay=ws-max9296a-hat,$PARAMS (reboot)"
fi
echo "installed $PKG $VER"
