# nRF24L01 → MQTT bridge

A Raspberry Pi 3 with an nRF24L01 radio receives reports from battery- and solar-powered sensor
stations and publishes them to the home MQTT broker. The bridge is a native Rust program
(`rust/`); the station is a Blue Pill (STM32F103) with a BME280 and a BH1750 (`station/f1/`).

```
 station "bme280" (20 m away)              Raspberry Pi 3                       MQTT broker
 Blue Pill + BME280 + BH1750  ── 2.4 GHz ──▶ nRF24L01 ─ SPI/GPIO ─ nrf24-bridge ──▶ sensor/bme280/s
 + nRF24L01+, 18650 + solar      ch 82, 250 kbps, auto-ACK         (Rust, systemd)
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
bme280_node = bme280     ; old 'BM' v1/v2 reports go to sensor/<bme280_node>/s

[radio]
channel = 82             ; change it and the bridge moves every station there by radio
home_channel = 82        ; the stations' built-in channel (HOME_CHANNEL in the firmware)

[nodes]
232 = bme280 interval=60 ; node id = name (-> sensor/bme280/s), optional report interval
```

`[radio]` can also set the rate, PA level and pins; see `rust/src/config.rs`. A new station shows
up in the log with its node id and is published as `sensor/node<id>/s` until it's named under
`[nodes]`. The bridge keeps what it learned about the stations in `nodes.state` in the project
folder. The radio protocol is in [docs/protocol.md](docs/protocol.md).

### MQTT payload

`sensor/bme280/s`, retained, QoS 1, one report a minute:

```json
{"t":"2026-12-24 12:05:54","temp":28.7,"hum":100,"pres":920,"lux":43,"vdd":3288,"bat":432,
 "sol":296,"awake":37,"runs":6622,"time":1798124754,"wdt":0,"retx":0,"lost":0}
```

| Field | Meaning |
|---|---|
| `t`, `time` | When the Pi received it (local time / Unix time). |
| `temp` °C, `hum` %, `pres` hPa | BME280. `null` if the sensor is missing; `hum` is also `null` with a BMP280. |
| `lux` | BH1750, 4 lx steps, up to ~121 000 lx. `null` if missing. Absent in old v1 reports. |
| `vdd` | The station's supply, mV. |
| `bat`, `sol` | Cell and panel voltage × 100. |
| `awake` | How long the previous wake took, ms. |
| `runs` | Reports since the station last lost power (a health counter). |
| `wdt` | 1 on the first report after a watchdog reset. |
| `retx` | Retransmits the previous report needed (0 = perfect link, 15 = edge). |
| `lost` | Reports the station failed to deliver just before this one (15 means 15 or more). |

A value the station has no reading for is `null`. A station with a quantity the bridge doesn't know
yet publishes it as `q<n>` (see docs/protocol.md).

`sensor/station1-bridge/s` is `{"state":"online"}`. It changes to `{"state":"offline"}` through the
last will, or when the bridge stops cleanly.

## Station firmware

Each minute the station:
1. wakes from Stop mode (RTC alarm on the LSI; the watchdog is fed every 3 s)
2. starts a one-shot BH1750 conversion and reads the BME280 and the voltages meanwhile
3. sends one 24-byte `R` report (protocol v3) to pipe 2 (`2Node`), and takes any command the
   bridge put in the ACK
4. goes back to sleep

It's awake about 38 ms per minute. Its node id comes from the chip's UID. Channel, interval and
node id are set by the bridge over the radio and stored in the last flash page, which a DFU upload
keeps. After 30 minutes without an ACK the station returns to its built-in channel 82, where
the bridge looks for silent stations every 30 minutes. See [docs/protocol.md](docs/protocol.md).

**Build:** `JOBS=1 nice -n 19 station/f1/build.sh bme280` (needs `arduino-cli` with the STM32 core).
The script refuses an image that would reach the settings page.

**Flash.** This is the only safe way. Resetting the board while it's on the Pi's USB with LOAD+
connected has crashed the Pi twice.
1. Disconnect the charger's **LOAD+** from the Blue Pill's 5V pin.
2. Set **BOOT1=1** and press reset, **before** plugging in USB. dapboot then shows up as `1209:db42`.
3. Plug USB straight into one of the Pi's ports (not through a hub), then `station/f1/build.sh bme280 flash`. It refuses if the board isn't in
   DFU mode, and retries once if the first upload times out at 0 bytes, which happens sometimes.
4. Set **BOOT1=0** and press reset, unplug USB, reconnect LOAD+.

If it fails to enumerate (`error -32` in `dmesg`), try another cable.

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

- **Only channels 0–83** (2400–2483 MHz) are inside the ISM band, in Brazil as elsewhere.
- **Stay off the Bluetooth LE advertising channels**: 2402, 2426 and 2480 MHz (nRF24 channels 2, 26
  and 80). Dozens of phones, watches and TVs advertise there all the time, and their packets
  collide with the station's. More transmit power can't fix that. Channel 82 is above all of
  Bluetooth and still inside the band; a 10-minute survey on 2026-12-24 found it the quietest
  legal channel. 83 is too close to the band edge for a +20 dBm module.
- **The E01-ML01DP5's carrier detect (RPD) never fires at 250 kbps.** Survey the band at 1 Mbps.
- **Many modules are clones (Si24R1-like).** On those, RF_SETUP bit 0 (RF24's "LNA" bit) is a transmit
  power bit, not a receiver setting. A genuine nRF24L01+ ignores it.
- **Power:** the Pi's 3.3 V pin is too weak for the radio, and every module needs a capacitor. The
  Pi now has an Ebyte E01-ML01DP5 (PA+LNA); on channel 80 it didn't help, because the losses were
  Bluetooth collisions, not range.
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
