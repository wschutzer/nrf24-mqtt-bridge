#!/bin/bash
# One-time setup of a command-line STM32 toolchain on the Pi (no IDE).
# Part 1 runs as you (no sudo): arduino-cli + STM32 core + RF24 library, all under ~/.
# Part 2 needs sudo: dfu-util for USB flashing + a udev rule so you can flash without root.
set -e
STM_URL=https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json

if [ "$1" != "--sudo-part" ]; then
  mkdir -p ~/.local/bin
  if ! command -v arduino-cli >/dev/null && [ ! -x ~/.local/bin/arduino-cli ]; then
    echo "== arduino-cli (official ARM64 build) -> ~/.local/bin"
    curl -fSL https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_ARM64.tar.gz \
      | tar -xz -C ~/.local/bin arduino-cli
  fi
  export PATH=~/.local/bin:$PATH
  arduino-cli version
  arduino-cli config init --overwrite --additional-urls "$STM_URL" >/dev/null
  echo "== STM32 core (~350 MB download, several minutes on a Pi 3)"
  arduino-cli core update-index
  arduino-cli core install STMicroelectronics:stm32
  echo "== RF24 library"
  arduino-cli lib install RF24
  echo
  echo "Part 1 done. Now run part 2 in a normal terminal (asks for your password):"
  echo "   bash $(realpath "$0") --sudo-part"
  exit 0
fi

echo "== dfu-util + udev rule for the STM32 ROM bootloader (0483:df11)"
sudo apt-get install -y dfu-util
echo 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="df11", MODE="0660", GROUP="plugdev", TAG+="uaccess"' \
  | sudo tee /etc/udev/rules.d/50-stm32-dfu.rules
sudo udevadm control --reload-rules
echo "Part 2 done."
