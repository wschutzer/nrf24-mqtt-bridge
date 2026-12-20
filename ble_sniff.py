#!/usr/bin/env python3
"""Sniff Bluetooth LE advertising packets with an nRF24L01 and decode them.

The nRF24 at 1 Mbps / GFSK can receive BLE advertising channels:
  BLE ch 37 = 2402 MHz (nRF ch 2), 38 = 2426 (ch 26), 39 = 2480 (ch 80).
We listen for the BLE advertising access address 0x8E89BED6 (bit-reversed,
because BLE is LSB-first on air and the nRF24 is MSB-first), disable the
nRF CRC, then bit-reverse + de-whiten in software and verify the BLE CRC24.
Only 32 bytes are captured, so PDUs longer than 27 bytes are truncated
(shown with crc '--'). Technique after Dmitry Grinberg's nRF24 BTLE hack.

usage: ble_sniff.py [seconds] [--all]   (--all also shows truncated packets)
"""
import sys
import time
import lgpio
import spidev

CE = 22
_ARGV = sys.argv if __name__ == '__main__' else []
SECONDS = float(next((a for a in _ARGV[1:] if not a.startswith('-')), 60))
SHOW_ALL = '--all' in _ARGV
CHANNELS = [(37, 2), (38, 26), (39, 80)]
DWELL = 0.5  # seconds per advertising channel

PDU_TYPES = {0: 'ADV_IND', 1: 'ADV_DIRECT_IND', 2: 'ADV_NONCONN_IND', 3: 'SCAN_REQ',
             4: 'SCAN_RSP', 5: 'CONNECT_REQ', 6: 'ADV_SCAN_IND', 7: 'ADV_EXT_IND'}
COMPANIES = {0x004C: 'Apple', 0x0006: 'Microsoft', 0x0075: 'Samsung', 0x00E0: 'Google',
             0x0087: 'Garmin', 0x0157: 'Huami/Amazfit', 0x038F: 'Xiaomi', 0x027D: 'Huawei',
             0x0171: 'Amazon', 0x0059: 'Nordic', 0x02E5: 'Espressif', 0x000F: 'Broadcom',
             0x001D: 'Qualcomm', 0x0499: 'Ruuvi', 0x0310: 'SGL Italia', 0x0822: 'adafruit'}
SERVICES = {0xFE9F: 'Google', 0xFEF3: 'Google', 0xFD6F: 'Exposure Notification',
            0xFE2C: 'Google Fast Pair', 0x180F: 'Battery', 0x180A: 'Device Info',
            0x181A: 'Environmental Sensing', 0xFCF1: 'Google', 0xFE95: 'Xiaomi',
            0xFD5A: 'Samsung', 0xFE07: 'Sonos', 0x1812: 'HID'}


def rev8(b):
    return int(f'{b:08b}'[::-1], 2)


def dewhiten(data, ble_ch):
    coeff = rev8(ble_ch) | 2
    out = bytearray(data)
    for i in range(len(out)):
        m = 1
        while m < 0x100:
            if coeff & 0x80:
                coeff ^= 0x11
                out[i] ^= m
            coeff = (coeff << 1) & 0xFF
            m <<= 1
    return out


def crc24(data):
    c = [0x55, 0x55, 0x55]
    for d in data:
        for _ in range(8):
            t = c[0] >> 7
            c[0] = ((c[0] << 1) | (c[1] >> 7)) & 0xFF
            c[1] = ((c[1] << 1) | (c[2] >> 7)) & 0xFF
            c[2] = (c[2] << 1) & 0xFF
            if t != (d & 1):
                c[2] ^= 0x5B
                c[1] ^= 0x06
            d >>= 1
    return bytes(c)


def mac(b):
    return ':'.join(f'{x:02X}' for x in reversed(b))


def decode_ad(ad):
    out, i = [], 0
    while i < len(ad):
        ln = ad[i]
        if ln == 0:
            break
        if i + 1 + ln > len(ad):
            out.append(f'(truncated AD {ad[i:].hex()})')
            break
        t, v = ad[i + 1], ad[i + 2:i + 1 + ln]
        i += 1 + ln
        if t == 0x01 and v:
            f = [n for bit, n in [(1, 'LE-general'), (0, 'LE-limited'), (2, 'no-BR/EDR')]
                 if v[0] >> bit & 1]
            out.append('flags=' + ','.join(f))
        elif t in (0x08, 0x09):
            out.append(f"name={v.decode('utf-8', 'replace')!r}")
        elif t == 0x0A and v:
            out.append(f'txpower={int.from_bytes(v[:1], "little", signed=True)}dBm')
        elif t in (0x02, 0x03):
            u = [int.from_bytes(v[j:j + 2], 'little') for j in range(0, len(v) - 1, 2)]
            out.append('uuid16=' + ','.join(f'{x:04X}' + (f'({SERVICES[x]})' if x in SERVICES else '') for x in u))
        elif t == 0x16 and len(v) >= 2:
            u = int.from_bytes(v[:2], 'little')
            out.append(f"svcdata {u:04X}{'(' + SERVICES[u] + ')' if u in SERVICES else ''}={v[2:].hex()}")
        elif t == 0xFF and len(v) >= 2:
            cid = int.from_bytes(v[:2], 'little')
            out.append(f"mfr={COMPANIES.get(cid, f'0x{cid:04X}')} {v[2:].hex()}")
        else:
            out.append(f'AD{t:02X}={v.hex()}')
    return ' '.join(out)


def main():
    spi = spidev.SpiDev(); spi.open(0, 0); spi.max_speed_hz = 4_000_000
    h = lgpio.gpiochip_open(0)
    lgpio.gpio_claim_output(h, CE, 0)
    wr = lambda r, v: spi.xfer2([0x20 | r] + (v if isinstance(v, list) else [v]))
    status = lambda: spi.xfer2([0xFF])[0]
    try:
        wr(0x00, 0x00)              # power down while configuring
        wr(0x01, 0x00)              # no auto-ack
        wr(0x02, 0x01)              # pipe 0 only
        wr(0x03, 0x02)              # 4-byte address
        wr(0x04, 0x00)              # no retransmit
        wr(0x06, 0x06)              # 1 Mbps, 0 dBm
        wr(0x1C, 0x00); wr(0x1D, 0x00)  # no dynamic payloads
        wr(0x11, 32)                # fixed 32-byte payload
        wr(0x0A, [rev8(0xD6), rev8(0xBE), rev8(0x89), rev8(0x8E)][::-1])  # LSByte first
        wr(0x00, 0x03)              # PWR_UP, PRIM_RX, CRC off
        time.sleep(0.005)
        spi.xfer2([0xE2]); wr(0x07, 0x70)

        print(f'listening {SECONDS:.0f}s on BLE adv channels 37/38/39 ...\n')
        seen, raw_hits, end = {}, 0, time.time() + SECONDS
        while time.time() < end:
            for ble_ch, nrf_ch in CHANNELS:
                lgpio.gpio_write(h, CE, 0)
                wr(0x05, nrf_ch); spi.xfer2([0xE2]); wr(0x07, 0x70)
                lgpio.gpio_write(h, CE, 1)
                t_end = time.time() + DWELL
                while time.time() < t_end:
                    if not status() & 0x40:
                        time.sleep(0.0005)
                        continue
                    raw = spi.xfer2([0x61] + [0xFF] * 32)[1:]
                    wr(0x07, 0x40)
                    raw_hits += 1
                    pkt = dewhiten(bytes(rev8(b) for b in raw), ble_ch)
                    hdr, ln = pkt[0], pkt[1] & 0x3F
                    ptype = PDU_TYPES.get(hdr & 0x0F, f'type{hdr & 0x0F}')
                    if 2 + ln + 3 <= 32:
                        ok = bytes(rev8(x) for x in crc24(pkt[:2 + ln])) == pkt[2 + ln:5 + ln]
                        crc = 'OK' if ok else 'BAD'
                    else:
                        ok, crc = None, '--'
                    if ok is False or (ok is None and not SHOW_ALL) or ln < 6:
                        continue
                    body = pkt[2:min(2 + ln, 32)]
                    addr = mac(body[:6])
                    kind = 'rand' if hdr & 0x40 else 'pub '
                    if hdr & 0x0F in (0, 2, 4, 6):
                        info = decode_ad(body[6:])
                    elif hdr & 0x0F in (1, 3) and len(body) >= 12:
                        info = f'target={mac(body[6:12])}'
                    else:
                        info = body[6:].hex()
                    key = (addr, info)
                    seen[key] = seen.get(key, 0) + 1
                    if seen[key] == 1:
                        print(f'{time.strftime("%H:%M:%S")} ch{ble_ch} crc={crc:3s} {ptype:15s} '
                              f'{kind} {addr}  {info}', flush=True)
        good = sum(seen.values())
        print(f'\n{raw_hits} address matches, {good} decoded packets, '
              f'{len({a for a, _ in seen})} distinct devices')
    finally:
        lgpio.gpio_write(h, CE, 0)
        wr(0x00, 0x08)
        lgpio.gpiochip_close(h); spi.close()


if __name__ == '__main__':
    main()
