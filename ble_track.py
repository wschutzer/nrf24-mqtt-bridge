#!/usr/bin/env python3
"""Per-device BLE advertising tracker: packet count + 'strong signal' rate.

Uses ble_sniff's decoder. After each received packet it reads register 0x09
(RPD on nRF24L01+, CD on nRF24L01: set when signal > about -64 dBm), so a
device held right next to the antenna shows a high 'strong%'.
Prints a table every few seconds, sorted by strong% then count.

usage: ble_track.py [seconds] [report_every_s]
"""
import sys
import time
import collections
import lgpio
import spidev
from ble_sniff import CE, CHANNELS, PDU_TYPES, rev8, dewhiten, crc24, mac, decode_ad

_ARGV = sys.argv if __name__ == '__main__' else []
SECONDS = float(_ARGV[1]) if len(_ARGV) > 1 else 60
EVERY = float(_ARGV[2]) if len(_ARGV) > 2 else 10

NEARBY_ACTION = {0x0: 'unknown', 0x1: 'reporting off', 0x3: 'idle', 0x5: 'audio, locked',
                 0x7: 'screen on', 0x9: 'video', 0xA: 'watch on wrist+unlocked',
                 0xB: 'recent interaction', 0xD: 'driving', 0xE: 'call'}


def apple_hint(info):
    """Short interpretation of common Apple Continuity messages."""
    if 'mfr=Apple ' not in info:
        return ''
    data = bytes.fromhex(info.split('mfr=Apple ')[1].split()[0])
    hints, i = [], 0
    while i + 1 < len(data):
        t, ln = data[i], data[i + 1]
        v = data[i + 2:i + 2 + ln]
        if t == 0x10 and v:
            hints.append(f'NearbyInfo action={NEARBY_ACTION.get(v[0] & 0x0F, hex(v[0] & 0x0F))}')
        elif t == 0x12:
            hints.append('FindMy')
        elif t == 0x09:
            hints.append('AirPlayTarget')
        elif t == 0x0C:
            hints.append('Handoff')
        elif t == 0x0F:
            hints.append('NearbyAction')
        elif t == 0x07:
            hints.append('Proximity(AirPods)')
        else:
            hints.append(f'type{t:02X}')
        i += 2 + ln
    return ' '.join(hints)


def main():
    spi = spidev.SpiDev(); spi.open(0, 0); spi.max_speed_hz = 4_000_000
    h = lgpio.gpiochip_open(0)
    lgpio.gpio_claim_output(h, CE, 0)
    wr = lambda r, v: spi.xfer2([0x20 | r] + (v if isinstance(v, list) else [v]))
    rd = lambda r: spi.xfer2([r, 0xFF])[1]
    stats = collections.defaultdict(lambda: {'n': 0, 'strong': 0, 'type': '', 'info': ''})
    try:
        for r, v in [(0x00, 0x00), (0x01, 0x00), (0x02, 0x01), (0x03, 0x02), (0x04, 0x00),
                     (0x06, 0x06), (0x1C, 0x00), (0x1D, 0x00), (0x11, 32)]:
            wr(r, v)
        wr(0x0A, [rev8(x) for x in (0x8E, 0x89, 0xBE, 0xD6)])
        wr(0x00, 0x03); time.sleep(0.005)
        end, next_report = time.time() + SECONDS, time.time() + EVERY
        last = 0
        while time.time() < end:
            for ble_ch, nrf_ch in CHANNELS:
                lgpio.gpio_write(h, CE, 0)
                wr(0x05, nrf_ch); spi.xfer2([0xE2]); wr(0x07, 0x70)
                lgpio.gpio_write(h, CE, 1)
                t_end = time.time() + 0.5
                while time.time() < t_end:
                    if not spi.xfer2([0xFF])[0] & 0x40:
                        time.sleep(0.0005)
                        continue
                    strong = rd(0x09) & 1
                    raw = spi.xfer2([0x61] + [0xFF] * 32)[1:]
                    wr(0x07, 0x40)
                    pkt = dewhiten(bytes(rev8(b) for b in raw), ble_ch)
                    hdr, ln = pkt[0], pkt[1] & 0x3F
                    if ln < 6 or 2 + ln + 3 > 32:
                        continue
                    if bytes(rev8(x) for x in crc24(pkt[:2 + ln])) != pkt[2 + ln:5 + ln]:
                        continue
                    ptype = hdr & 0x0F
                    if ptype == 3:        # SCAN_REQ: attribute to the scanner
                        pass
                    body = pkt[2:2 + ln]
                    s = stats[mac(body[:6])]
                    s['n'] += 1
                    s['strong'] += strong
                    if ptype in (0, 2, 6):
                        s['type'] = PDU_TYPES[ptype]
                        s['info'] = decode_ad(body[6:])
                    elif not s['type']:
                        s['type'] = PDU_TYPES.get(ptype, str(ptype))
                if time.time() >= next_report:
                    next_report += EVERY
                    report(stats)
                    last = time.time()
        if time.time() - last > 1:
            report(stats)
    finally:
        lgpio.gpio_write(h, CE, 0)
        wr(0x00, 0x08)
        lgpio.gpiochip_close(h); spi.close()


def report(stats):
    print(f'--- {time.strftime("%H:%M:%S")}  {"address":17s} {"pkts":>5s} {"strong%":>7s}  type / decoded')
    rows = sorted(stats.items(), key=lambda kv: (-kv[1]['strong'] / kv[1]['n'], -kv[1]['n']))
    for addr, s in rows:
        pct = 100 * s['strong'] / s['n']
        hint = apple_hint(s['info'])
        print(f'    {addr} {s["n"]:5d} {pct:6.0f}%  {s["type"]:15s} {hint or s["info"]}')
    print(flush=True)


if __name__ == '__main__':
    main()
