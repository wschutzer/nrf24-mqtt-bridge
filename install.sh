#!/bin/sh
# Build the nRF24 -> MQTT bridge and install it as a systemd service.
#
#   ./install.sh               build (as you), install /usr/local/bin/nrf24-bridge and the
#                              service, then (re)start it
#   ./install.sh --no-build    install the existing rust/target/release build
#   ./install.sh --uninstall   stop and remove the service and the binary (config kept)
#
# Run it as the user the bridge should run as (in the spi and gpio groups), not as root.
# It uses sudo only for the install steps.
set -eu
PROJECT=$(cd "$(dirname "$0")" && pwd)
BIN=/usr/local/bin/nrf24-bridge
UNIT=/etc/systemd/system/nrf24-bridge.service
CONF=$HOME/.config/nrf24-bridge/mqtt.ini
USER_NAME=$(id -un)
GROUP_NAME=$(id -gn)

[ "$(id -u)" -ne 0 ] || { echo "run as the bridge's user, not root (sudo is used where needed)"; exit 1; }

if [ "${1:-}" = --uninstall ]; then
  sudo systemctl disable --now nrf24-bridge 2>/dev/null || true
  sudo rm -f "$UNIT" "$BIN"
  sudo systemctl daemon-reload
  echo "removed $BIN and $UNIT ($CONF kept)"
  exit 0
fi

for g in spi gpio; do
  id -nG | tr ' ' '\n' | grep -qx "$g" || echo "warning: $USER_NAME is not in group '$g' (sudo usermod -aG $g $USER_NAME)"
done
if [ ! -f "$CONF" ]; then
  echo "warning: $CONF is missing - the service will not start until it exists (see README)"
elif [ "$(stat -c %a "$CONF")" != 600 ]; then
  echo "warning: $CONF should be chmod 600 (it holds the broker password)"
fi

if [ "${1:-}" != --no-build ]; then
  echo "building (one job at low priority: parallel builds have crashed the 1 GB Pi)..."
  (cd "$PROJECT/rust" && nice -n 19 cargo build --release -j 1)
fi
[ -x "$PROJECT/rust/target/release/nrf24-bridge" ] || { echo "no build in rust/target/release"; exit 1; }

# install replaces the file (unlink + create), so a running bridge keeps its old copy until the restart
sudo install -m 755 "$PROJECT/rust/target/release/nrf24-bridge" "$BIN"
sed -e "s|@USER@|$USER_NAME|g" -e "s|@GROUP@|$GROUP_NAME|g" -e "s|@PROJECT@|$PROJECT|g" \
  "$PROJECT/rust/nrf24-bridge.service" | sudo tee "$UNIT" >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable nrf24-bridge >/dev/null 2>&1
sudo systemctl restart nrf24-bridge
sleep 3
echo "installed $($BIN --version) -> $BIN; service: $(systemctl is-active nrf24-bridge)"
journalctl -u nrf24-bridge -n 4 --no-pager -o cat
