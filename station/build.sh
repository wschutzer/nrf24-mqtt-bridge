#!/bin/bash
# Build / flash / watch the test station (firmware v5 + bootloader v2, OTA via external flash).
#   ./build.sh            compile bootloader + firmware -> build/boot.bin, build/station.ino.bin
#   ./build.sh flash      compile, then flash bootloader + firmware over USB DFU (see below)
#   ./build.sh monitor    open the station's USB serial console (Ctrl-] to quit)
# Over the radio instead (station already runs v4 with the bootloader):
#   ./build.sh && ../.venv/bin/python ../link.py ota build/station.ino.bin
#
# Flash map (ota_layout.h): bootloader 0x08000000, firmware 0x08010000, staging 0x08040000.
# DFU mode: set the BOOT0 jumper to 1 (3V3), press RESET, plug in USB. After flashing
# put BOOT0 back to 0 (GND) and press RESET, or the board starts in DFU again.
# Board variant: BLACK_F407VE (512K flash). Use BLACK_F407VG for a VGT6 chip.
set -e
cd "$(dirname "$0")"
export PATH=~/.local/bin:$PATH
PNUM=${PNUM:-BLACK_F407VE}
FQBN="STMicroelectronics:stm32:GenF4:pnum=$PNUM,usb=CDCgen,xserial=generic,opt=osstd"
PKG=~/.arduino15/packages/STMicroelectronics
GCC=$(ls -d $PKG/tools/xpack-arm-none-eabi-gcc/*/bin | tail -1)/arm-none-eabi-
CORE=$(ls -d $PKG/hardware/stm32/* | tail -1)
CMSIS=$(ls -d $PKG/tools/CMSIS/*/CMSIS/Core/Include | tail -1)
APP_OFFSET=0x10000
MAX_IMAGE=130560     # OTA_MAX_IMAGE

case "$1" in
  monitor)
    exec python3 -m serial.tools.miniterm --eol LF "${PORT:-/dev/ttyACM0}" 115200 ;;
esac
mkdir -p build

# bootloader (bare metal, sector 0)
${GCC}gcc -mcpu=cortex-m4 -mthumb -Os -Wall -Wextra -ffunction-sections -fdata-sections \
  -DSTM32F407xx -I"$CORE/system/Drivers/CMSIS/Device/ST/STM32F4xx/Include" -I"$CMSIS" \
  -nostdlib -nostartfiles -Wl,--gc-sections -Wl,--no-warn-rwx-segments -T boot/boot.ld -Wl,-Map=build/boot.map \
  boot/boot.c -o build/boot.elf
${GCC}objcopy -O binary build/boot.elf build/boot.bin
[ "$(stat -c %s build/boot.bin)" -le 16384 ] || { echo "bootloader > 16 KB"; exit 1; }
python3 tools/mkbootimage.py build/boot.bin boot_image.h     # embedded: installed over the radio

# firmware, linked behind the bootloader, stamped with a build id link.py can read back
echo "#define FW_BUILD $(date +%s)UL" > fw_build.h
arduino-cli compile --fqbn "$FQBN" --build-property "build.flash_offset=$APP_OFFSET" \
  --output-dir build --warnings default .
size=$(stat -c %s build/station.ino.bin)
[ "$size" -le $MAX_IMAGE ] || { echo "firmware $size bytes > OTA limit $MAX_IMAGE"; exit 1; }
python3 - build/station.ino.bin <<'EOF'
import struct, sys
d = open(sys.argv[1], 'rb').read()
sp, rv = struct.unpack_from('<II', d)
assert 0x20000000 <= sp <= 0x20020000 and 0x08010000 < rv < 0x08030000, f'bad vectors {sp:#x} {rv:#x}'
i = d.find(b'FWBUILD!')
assert i >= 0, 'FWBUILD! marker missing from the image'
print(f'firmware {len(d)} bytes, build {struct.unpack_from("<I", d, i + 8)[0]}, reset vector {rv:#010x}')
EOF
ls -l build/boot.bin

if [ "$1" = flash ]; then
  dfu-util -l | grep -q '0483:df11' || { echo "No STM32 in DFU mode found (BOOT0=1, reset, USB plugged?)"; exit 1; }
  head -c 512 /dev/zero | tr '\0' '\377' > build/blank512.bin
  dfu-util -a 0 -s 0x08000000 -D build/boot.bin
  dfu-util -a 0 -s 0x08040000 -D build/blank512.bin     # erases staging: no stale update/trial
  dfu-util -a 0 -s 0x08010000:leave -D build/station.ino.bin
  echo "Flashed. Set BOOT0 back to 0 and press RESET, then: ./build.sh monitor"
fi
