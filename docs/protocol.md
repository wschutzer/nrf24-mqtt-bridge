# Station protocol v3

This is the radio protocol between the sensor stations and the bridge. The station side is
`station/f1/bme280/bme280.ino`; the bridge side is `rust/src/proto.rs` (messages) and
`rust/src/main.rs` (commands, channel moves).

Goals:

- **New stations need nothing from the old ones.** Every station has its own node id, all
  stations share one address, and the reports describe themselves. Adding a station, or a
  sensor type, means flashing that station and at most updating the bridge on the Pi.
- **Settings change by radio.** The bridge can move every station to another channel and
  change its report interval without touching it.
- **Mesh-ready.** Every message fits in 24 bytes, the payload of one RF24Network frame. A
  later move to RF24Mesh changes how the bytes travel, not what they mean.

## Air settings

- 250 kbps, CRC16, auto-ACK, dynamic payloads, ACK payloads.
- Every v3 station sends to `2Node`, the bridge's pipe 2.
- The channel is set by the bridge (`[radio] channel`). The firmware has a built-in **home
  channel** (`HOME_CHANNEL`), which is also the default.
- Channels 0–83 only (2400–2483 MHz, inside the 2.4 GHz ISM band). Commands for higher
  channels are refused.

## Uplink (station → bridge)

All fields are little endian. Byte 0 is the message type; byte 1 is the node id (1–254).

| Type | Bytes | Content |
|---|---|---|
| `R` report | 8 + values | 2 layout id, 3 runs (u24), 6 flags (bits 0–3) \| attempt << 4, 7 retransmits the previous report needed << 4 \| reports lost before (0–15, 15 means 15 or more), 8… values |
| `I` info | 23 | 2 channel, 3 home channel, 4 interval (u16, s), 6 firmware build (u32, Unix time), 10 chip UID (12 bytes), 22 protocol version (3) |
| `L` layout | 4 + n | 2 layout id, 3 count n, 4… one descriptor per value |

The report flags are 1 = power-on or reset start, 2 = watchdog reset, 4 = USB terminal
mode, 8 = fell back to the home channel.

A **descriptor** is `quantity | size << 6`, with size 0 = u8, 1 = u16, 2 = i16, 3 = i32. The
**layout id** is the CRC-8 (polynomial 0x07, init 0) of the descriptors. A report names its
layout id, and the bridge decodes it only with the layout of that id. "No value" is all ones
(u8/u16) or the most negative number (i16/i32), published as `null`.

| Quantity | Key | Unit sent | Published as |
|---|---|---|---|
| 1 | `temp` | 0.01 °C (i16) | °C, 1 decimal |
| 2 | `hum` | 0.01 %RH | %, integer |
| 3 | `pres` | 2 Pa | hPa, integer |
| 4 | `lux` | lux below 0x8000, else (v & 0x7FFF) × 4 | lux |
| 5 | `vdd` | mV | mV |
| 6 | `bat` | mV | 10 mV units |
| 7 | `sol` | mV | 10 mV units |
| 8 | `awake` | ms, the previous wake | ms |

Unknown quantities are published raw as `q<n>`, so a station with a new sensor works before the
bridge learns the quantity's name. To add a quantity, pick the next free number and add it to
the table here, to `quantity()` in `proto.rs`, and to the firmware.

A station sends `I` + `L` after a start, every 60 wakes, and after every command.

## Downlink (bridge → station)

Commands ride on the ACK payloads of pipe 2:

`C` · node · op · arg (u16) · [FNV-1a hash of the UID (u32), op 3 only]

| Op | Meaning | Argument |
|---|---|---|
| 1 | move to channel (from the next wake) | 0–83 |
| 2 | report interval | 10–3600 s |
| 3 | become node | 1–254; only the chip whose UID matches the hash obeys |
| 4 | send `I` + `L` | — |

A station stores channel, interval and node id in flash (the last 1 KB page), so they survive
power loss and firmware uploads. A station ignores commands for other node ids. All stations
share pipe 2, so a command may reach the wrong station; the bridge then loads it again, aiming
at the station expected to report next.

The bridge works from desired state, not a command queue. After every packet it compares each
station's last `I` and `L` with its config and loads the first command still needed:

1. Two chips with one node id: the second one gets a free id (op 3).
2. Info or layout missing or outdated: send them (op 4).
3. Wrong channel: move (op 1).
4. Wrong interval, if `[nodes]` sets one (op 2).

## Channel moves and strays

- **Moving.** When `[radio] channel` changes, the bridge stays on the old channel, which it
  keeps in `nodes.state`. It commands every station, and moves once every station heard in
  the last few intervals has confirmed the new channel in its `I`.
- **Fallback.** A station that gets no ACK for 30 minutes (`FALLBACK_S`) goes back to its home
  channel, stores it, and sets flag 8.
- **Search.** While the bridge is not on the home channel, it checks every 30 minutes whether a
  station has been silent for more than three intervals but less than a day. If so, it listens
  on the home channel for one interval plus 10 s. A station found there is moved back.

## Node ids and names

- The default node id is CRC-8 of the chip UID, mod 254, plus 1. Two stations collide with
  about a 1-in-254 chance; the bridge detects it from the UIDs in `I` and moves one of them.
- `[nodes]` in the bridge config names the stations. Their topic is `sensor/<name>/s`, and
  `sensor/node<id>/s` until named.
