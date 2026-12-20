# nRF24L01 → MQTT bridge

A Raspberry Pi 3 with an nRF24L01 radio receives reports from battery- and solar-powered sensor
stations and publishes them to the home MQTT broker. The bridge is a native Rust program
(`rust/`); the station is a Blue Pill (STM32F103) with a BME280 and a BH1750 (`station/f1/`).

```
 station "bme280" (20 m away)              Raspberry Pi 3                       MQTT broker
 Blue Pill + BME280 + BH1750  ── 2.4 GHz ──▶ nRF24L01 ─ SPI/GPIO ─ nrf24-bridge ──▶ sensor/bme280/s
 + nRF24L01+, 18650 + solar      ch 80, 250 kbps, auto-ACK         (Rust, systemd)
```

## Layout

| Path | What |
|---|---|
| `rust/` | **The bridge** (Rust, only dependency `libc`). Has its own README, a unit file template and tests. |
| `install.sh` | Builds and installs the bridge as `/usr/local/bin/nrf24-bridge` plus the systemd service. |
| `station/f1/bme280/` | **Station firmware** (Arduino core for STM32, Blue Pill). |
| `station/f1/build.sh` | Builds the firmware and optionally flashes it over USB DFU. |
| `station/f1/dapboot_bluepill.bin` | The DFU bootloader on the Blue Pill, prebuilt from [dapboot](https://github.com/devanlai/dapboot) at commit 8a1f099 (not vendored). |
| `station/f1/blinktest/`, `bmetest/` | Bring-up tests for the Blue Pill and the BME280. |
| `station/f1/backup/` | Factory flash dumps of the Blue Pills. |
| `station/` (top level) | **station1**, the retired test station: STM32F407 firmware with a bootloader and updates over the radio (OTA). |
| `link.py` | Radio-only control of station1: monitor, sweeps, soak tests, OTA. Shares the radio with the running bridge. |
| `rf_monitor.py` + `ble_sniff.py`, `ble_track.py` | 2.4 GHz GUI scanner: spectrum/waterfall, BLE decoder, nRF24 sniffer. |
| `scan.py`, `test_radio.py` | Quick channel scan and SPI/register check of the Pi's radio. |
| `docs/pi-hat-schematic.pdf`, `docs/station-schematic.pdf` | **Schematics** of the Pi HAT and the station (exported from KiCad). |
| `docs/kicad/` | The KiCad 9 projects (`pi-hat/`, `station/`), the project symbol library, and `generate.py`, which made them and checks every net and the ERC. |
| `docs/wiring-bluepill.html/.pdf` | Station wiring sheet with a drawing of the board. It predates the BH1750, so use the schematic for that. |

## Hardware

**Pi radio** (physical header pins): GND 20, VCC 17 (3.3 V), CE 15 (GPIO22), CSN 24 (CE0), SCK 23,
MOSI 19, MISO 21, IRQ 18 (GPIO24, used by the bridge to sleep until a packet arrives).
The Pi's 3.3 V pin could not power the radio (it latched up), so the radio sits on a HAT with its
own AMS1117-3.3 regulator. It takes the 5V pins and uses the datasheet capacitors, 10 µF in and
22 µF tantalum out. A 100 µF capacitor sits right at the nRF24 socket. See
`docs/pi-hat-schematic.pdf`.

**Station:** see `docs/station-schematic.pdf`. In short:
- nRF24 on SPI1, with CSN PA4 and CE PB0.
- BME280 and BH1750 share I2C2 (SCL PB10, SDA PB11).
- The cell is sensed on PA1 (1M/1M divider) and the panel on PA0 (2M/1M divider).
- It runs from an 18650 through an MPPT charger with a 6 V panel. The charger's LOAD+ goes to the 5V pin.

## The bridge

```sh
./install.sh                       # build, install /usr/local/bin/nrf24-bridge + the service, (re)start
./install.sh --no-build            # install the existing build
./install.sh --uninstall           # remove the service and the binary (config kept)
journalctl -u nrf24-bridge -f
(cd rust && cargo test)            # unit tests
```

Run `install.sh` as the user the bridge runs as, who must be in the `spi` and `gpio` groups, not as
root. It builds with one job at low priority, since parallel compiles have crashed the 1 GB Pi, and
uses sudo only for the install steps. It fills your user and the project path into
`rust/nrf24-bridge.service`, a template, and installs it as `/etc/systemd/system/nrf24-bridge.service`.
The bridge keeps `radio.lock`/`radio.request` in the project folder, where `link.py` looks for them.

Config: `~/.config/nrf24-bridge/mqtt.ini`. Keep it `chmod 600`; the broker password lives only there:

```ini
[mqtt]
host = 192.168.0.1
port = 1883
user = ...
password = ...
node = station1          ; bridge status goes to sensor/<node>-bridge/s
bme280_node = bme280     ; reports go to sensor/<bme280_node>/s
```

An optional `[radio]` section sets the channel, rate, PA level and pins. The defaults match the
station: ch 80, 250 kbps, PA max. See `rust/src/config.rs`.

### MQTT payload

`sensor/bme280/s`, retained, QoS 1, one report a minute:

```json
{"t":"2026-12-19 21:10:36","temp":6.0,"hum":100,"pres":919,"lux":19,"bat":405,"runs":3,
 "time":1797725436,"sol":262,"wdt":0,"retx":0,"lost":0}
```

| Field | Meaning |
|---|---|
| `t`, `time` | When the Pi received it (local time / Unix time). |
| `temp` °C, `hum` %, `pres` hPa | BME280. `null` if the sensor is missing; `hum` is also `null` with a BMP280. |
| `lux` | BH1750, 4 lx steps, up to ~121 000 lx. `null` if missing. Absent in old v1 reports. |
| `bat`, `sol` | Cell and panel voltage × 100. |
| `runs` | Reports since the station last lost power (a health counter). |
| `wdt` | 1 on the first report after a watchdog reset. |
| `retx` | Retransmits the previous report needed (0 = perfect link, 15 = edge). |
| `lost` | Reports the station failed to deliver just before this one. |

`sensor/station1-bridge/s` is `{"state":"online"}`. It changes to `{"state":"offline"}` through the
last will, or when the bridge stops cleanly.

## Station firmware

Each minute the station:
1. wakes from Stop mode (RTC alarm on the LSI; the watchdog is fed every 3 s)
2. starts a one-shot BH1750 conversion and reads the BME280 and the voltages meanwhile
3. sends one 32-byte `BM` v2 report to pipe 2 (`2Node`)
4. goes back to sleep

It's awake about 38 ms per minute. The report layout is in `struct Report` in
`station/f1/bme280/bme280.ino` and `rust/src/station.rs`. The bridge accepts v1 and v2.

**Build:** `JOBS=1 nice -n 19 station/f1/build.sh bme280` (needs `arduino-cli` with the STM32 core).

**Flash.** This is the only safe way. Resetting the board while it's on the Pi's USB with LOAD+
connected has crashed the Pi twice.
1. Disconnect the charger's **LOAD+** from the Blue Pill's 5V pin.
2. Set **BOOT1=1** and press reset, **before** plugging in USB. dapboot then shows up as `1209:db42`.
3. Plug USB into the Pi, then `station/f1/build.sh bme280 flash`. It refuses if the board isn't in
   DFU mode, and retries once if the first upload times out at 0 bytes, which happens sometimes.
4. Set **BOOT1=0** and press reset, unplug USB, reconnect LOAD+.

After a power-on, the second report shows a ~10 s wake: the firmware waits for a USB terminal. That's
normal.

## Python tools

They need the project venv (`python3 -m venv --system-site-packages .venv && .venv/bin/pip install pyrf24`)
plus the system packages `python3-spidev`, `python3-lgpio` and `python3-paho-mqtt`.

- `link.py` borrows the radio from the running bridge through `radio.request`/`radio.lock` and gives
  it back on exit.
- `rf_monitor.py`, `scan.py` and `test_radio.py` don't do that handshake, so
  `sudo systemctl stop nrf24-bridge` first.

## Lessons learned

- **Only channels 0–83** (2400–2483 MHz) are inside the ISM band. Channel 80 is used. It overlaps
  Wi-Fi channel 13.
- **Many modules are clones (Si24R1-like).** On those, RF_SETUP bit 0 (RF24's "LNA" bit) is a transmit
  power bit, not a receiver setting. A genuine nRF24L01+ ignores it.
- **Power:** the Pi's 3.3 V pin is too weak for the radio, and every module needs a capacitor. The
  station's 20 m link is thin (up to 11–13 retransmits). An Ebyte E01-ML01DP5 (PA+LNA) is on order for
  the Pi.
- **Sleep:** the BH1750's high-resolution mode stretched dark wakes from 38 to 194 ms. The firmware now
  always uses the fast mode.
- **OTA:** station1 had working, unattended updates over the radio, with backup, trial boot and
  rollback. A mesh network (RF24Mesh) with relays and OTA for a roof-mounted solar-boiler node is
  planned but not built.

## License

Copyright (C) 2026 Waldeck Schutzer

- **Software** (the bridge in `rust/`, the station firmware, the Python tools, `install.sh` and
  `docs/kicad/generate.py`): GNU General Public License, version 3 or (at your option) any later
  version. See [LICENSE](LICENSE).
- **Hardware designs** (the schematics in `docs/kicad/`, `docs/pi-hat-schematic.pdf`,
  `docs/station-schematic.pdf` and `docs/wiring-bluepill.*`): CERN Open Hardware Licence Version 2,
  Strongly Reciprocal (CERN-OHL-S-2.0). See [docs/kicad/LICENSE](docs/kicad/LICENSE).
  Source location: https://github.com/wschutzer/nrf24-mqtt-bridge

Both are distributed WITHOUT ANY WARRANTY, to the extent permitted by the licences.
