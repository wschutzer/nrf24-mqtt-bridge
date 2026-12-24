#!/bin/sh
# Build (and optionally upload) a Blue Pill sketch for the dapboot layout (app at 0x08002000).
#   station/f1/build.sh [sketch-dir]            build only (default: bme280)
#   station/f1/build.sh [sketch-dir] upload     build and upload (board already in DFU, see README)
#   station/f1/build.sh [sketch-dir] flash      upload the existing build only (no compile)
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
SKETCH=$HERE/${1:-bme280}
export PATH=$HOME/.local/bin:$PATH
FQBN=STMicroelectronics:stm32:GenF1:pnum=BLUEPILL_F103C8,upload_method=dfu2Method,usb=CDCgen,xserial=none
BUILD=$(date +%s)
BIN=$SKETCH/build/$(basename "$SKETCH").ino.bin
[ "$2" = flash ] || rm -f "$BIN"   # a failed compile must not leave the previous image behind
[ "$2" = flash ] || arduino-cli compile ${JOBS:+--jobs $JOBS} -b "$FQBN" --output-dir "$SKETCH/build" \
  --build-property "compiler.cpp.extra_flags=-DFW_BUILD=${BUILD}UL ${EXTRA_FLAGS:-}" "$SKETCH" | grep -E "Sketch uses|error" || true
[ -f "$BIN" ] || { echo "build failed"; exit 1; }
[ "$2" = flash ] || echo "build $BUILD -> $BIN"
# the app (from 0x08002000) must end before the settings page at 0x0800FC00
SIZE=$(stat -c %s "$BIN")
[ "$SIZE" -le 56320 ] || { echo "image is $SIZE bytes: it would overwrite the settings page (max 56320)"; exit 1; }
[ "$2" = upload ] || [ "$2" = flash ] || exit 0
# Rebooting the board into DFU while it is on the Pi's USB (the old 'B'-over-serial path) has
# crashed the Pi twice, so the board must already be in DFU: LOAD+ off, BOOT1=1 + reset, THEN USB.
if ! dfu-util -l 2>/dev/null | grep -q 1209:db42; then
  echo "no DFU device (1209:db42). Disconnect LOAD+, set BOOT1=1 and press reset, then plug USB in."
  exit 1
fi
for try in 1 2; do       # the first try sometimes times out at 0 bytes
  dfu-util -d 1209:db42 -D "$BIN" 2>&1 | grep -E "Download done|rror" | grep -v "unable to read DFU status" \
    | tee /dev/stderr | grep -q "Download done" && exit 0
  sleep 2
done
exit 1
