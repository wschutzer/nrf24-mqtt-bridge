#!/usr/bin/env python3
"""rf_monitor.py - 2.4 GHz scanner / monitor dashboard for the nRF24L01 on the Pi.

One radio, several modes (only one runs at a time):

  Spectrum   sweep channels 0-125 (2400-2525 MHz) reading the RPD/CD bit
             (signal > about -64 dBm). Shows occupancy bars, a waterfall and
             a guess of what is there: Wi-Fi channels, BLE advertising,
             narrowband links (nRF24 / Zigbee / proprietary), hoppers.
  BLE        decode Bluetooth LE advertising on BLE ch 37/38/39 (1 Mbps
             GFSK, CRC24 verified in software). Uses ble_sniff.py.
  nRF24/ESB  pseudo-promiscuous Enhanced ShockBurst sniffer (Goodspeed /
             Bastille trick: 2-byte address matching the preamble, CRC off,
             then find a frame whose CRC16 checks out in software). Finds
             other nRF24-type devices: Logitech/MS keyboards & mice, RF24
             sketches, RF24Network nodes ... at 2M / 1M / 250k.
  Listen     normal receiver on a given channel / rate / address (for your
             own sensor nodes later). Passive unless auto-ACK is ticked.
  Auto       cycles Spectrum -> BLE -> nRF24/ESB and fills "Identified".

The radio is only ever put in RX mode; it never transmits, except ACK
packets in Listen mode when "auto-ACK" is ticked.

usage: python3 rf_monitor.py [auto|spectrum|ble|esb]   (optional mode to start at once;
       needs a desktop session, user in the spi + gpio groups)
"""
import collections
import sys
import queue
import statistics
import struct
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import lgpio
import spidev

from ble_sniff import PDU_TYPES, rev8, dewhiten, crc24, mac, decode_ad
from ble_track import apple_hint

CE_GPIO = 22
NCH = 126
RATES = {'2M': 0x0F, '1M': 0x07, '250k': 0x27}     # RF_SETUP, max power/LNA bits
BLE_CH = [(37, 2), (38, 26), (39, 80)]             # (BLE adv channel, nRF channel)
WIFI = {k: 12 + 5 * (k - 1) for k in range(1, 14)}  # Wi-Fi ch -> nRF ch of centre
WIFI[14] = 84


# --------------------------------------------------------------------------- radio
class Radio:
    """Bare-register nRF24L01 access (spidev + lgpio), RX only."""

    def __init__(self):
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)
        self.spi.max_speed_hz = 4_000_000
        self.h = lgpio.gpiochip_open(0)
        try:
            lgpio.gpio_claim_output(self.h, CE_GPIO, 0)
        except lgpio.error as e:
            lgpio.gpiochip_close(self.h)
            self.spi.close()
            raise RuntimeError(f'GPIO{CE_GPIO} (CE) is busy - is another radio script running? ({e})')

    def wr(self, reg, val):
        data = list(val) if isinstance(val, (list, tuple, bytes, bytearray)) else [val]
        self.spi.xfer2([0x20 | reg] + data)

    def rd(self, reg):
        return self.spi.xfer2([reg, 0xFF])[1]

    def status(self):
        return self.spi.xfer2([0xFF])[0]

    def ce(self, v):
        lgpio.gpio_write(self.h, CE_GPIO, v)

    def flush(self):
        self.spi.xfer2([0xE2])
        self.spi.xfer2([0xE1])
        self.wr(0x07, 0x70)

    def payload(self, n=32):
        return bytes(self.spi.xfer2([0x61] + [0xFF] * n)[1:])

    def probe(self):
        self.ce(0)
        self.wr(0x00, 0x08)
        ok = True
        for v in (0x4C, 0x15, 0x02):
            self.wr(0x05, v)
            ok &= self.rd(0x05) == v
        return ok

    def set_feature(self, val):
        self.wr(0x1D, val)
        if self.rd(0x1D) != val:            # old/clone chip: needs ACTIVATE first
            self.spi.xfer2([0x50, 0x73])
            self.wr(0x1D, val)

    def rx(self, ch, rate, aw_reg, addr_lsb_first, crc=0, size=32, en_aa=0, dyn=False):
        """Configure pipe 0 for reception and enter RX (CE high)."""
        self.ce(0)
        self.wr(0x00, 0x00)                       # power down while configuring
        self.wr(0x01, 0x01 if en_aa else 0x00)    # EN_AA
        self.wr(0x02, 0x01)                       # EN_RXADDR: pipe 0
        self.wr(0x03, aw_reg)                     # SETUP_AW
        self.wr(0x04, 0x00)                       # no retransmits (we never TX data)
        self.wr(0x05, ch)
        self.wr(0x06, RATES[rate])
        self.wr(0x0A, addr_lsb_first)
        self.wr(0x11, 0 if dyn else size)
        self.set_feature(0x04 if dyn else 0x00)   # EN_DPL
        self.wr(0x1C, 0x01 if dyn else 0x00)      # DYNPD pipe 0
        cfg = 0x03 | {0: 0x00, 1: 0x08, 2: 0x0C}[crc]
        self.wr(0x00, cfg)                        # PWR_UP | PRIM_RX | CRC bits
        time.sleep(0.005)
        self.flush()
        self.ce(1)

    def retune(self, ch, rate=None):
        self.ce(0)
        self.wr(0x05, ch)
        if rate:
            self.wr(0x06, RATES[rate])
        self.flush()
        self.ce(1)

    def close(self):
        try:
            self.ce(0)
            self.wr(0x00, 0x08)       # power down, reset values for the bits we used
            self.wr(0x01, 0x3F); self.wr(0x03, 0x03); self.wr(0x04, 0x03)
            self.wr(0x05, 0x02); self.wr(0x06, 0x0F); self.wr(0x11, 0)
            self.wr(0x1C, 0); self.set_feature(0)
            self.wr(0x0A, [0xE7] * 5)
        finally:
            lgpio.gpiochip_close(self.h)
            self.spi.close()


# ------------------------------------------------------------------ ESB decoding
def crc16_bits(val, nbits, crc=0xFFFF):
    """CRC-16-CCITT over the top nbits of val, MSB first (as the nRF24 does)."""
    for i in range(nbits - 1, -1, -1):
        if ((crc >> 15) ^ (val >> i)) & 1:
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF
        else:
            crc = (crc << 1) & 0xFFFF
    return crc


def esb_decode(raw):
    """Find an Enhanced ShockBurst frame (addr | 9-bit PCF | payload | CRC16) in
    the bytes captured after our fake 2-byte address. shift=1 handles packets
    with a 0x55 preamble, where the address' first bit (0) was eaten by the match."""
    base, t0 = int.from_bytes(raw, 'big'), len(raw) * 8
    for shift in (0, 1):
        t = t0 + shift
        for aw in (5, 4, 3):
            hdr = aw * 8 + 9
            pcf = (base >> (t - hdr)) & 0x1FF
            ln = pcf >> 3
            n = hdr + ln * 8
            if ln > 32 or n + 16 > t:
                continue
            body = base >> (t - n)
            if crc16_bits(body, n) != (base >> (t - n - 16)) & 0xFFFF:
                continue
            addr = (body >> (n - aw * 8)).to_bytes(aw, 'big')
            if len(set(addr)) == 1 or addr[:2] in (b'\xaa\xaa', b'\x55\x55'):
                continue                      # noise-like address, almost surely a fluke
            return {'addr': addr, 'pid': (pcf >> 1) & 3, 'noack': pcf & 1,
                    'payload': (body & ((1 << ln * 8) - 1)).to_bytes(ln, 'big'), 'shift': shift}
    return None


LOGI_TYPES = {0x40: 'keep-alive', 0x4F: 'set keep-alive', 0xC2: 'mouse', 0xC3: 'multimedia key',
              0xC1: 'unencrypted keystroke', 0xD3: 'encrypted keystroke', 0x5F: 'pairing',
              0x51: 'HID++', 0x10: 'HID++ short', 0x11: 'HID++ long', 0x0E: 'wake-up'}


def esb_guess(addr, payload):
    rev = addr[::-1]
    if addr == b'\xe7' * 5:
        return 'nRF24 factory-default address E7E7E7E7E7'
    if all(32 <= b < 127 for b in rev):
        return f'ASCII address "{rev.decode()}" - Arduino RF24 sketch?'
    if addr.count(0xCC) >= 3:
        return 'RF24Network / RF24Mesh node'
    if not payload:
        return 'ESB ACK / empty frame'
    if len(payload) in (5, 10, 22) and sum(payload) & 0xFF == 0:
        t = payload[1]
        return f'Logitech Unifying/Lightspeed ({LOGI_TYPES.get(t, f"type {t:02X}")})'
    if len(payload) == 19 and payload[0] in (0x08, 0x0A, 0x0E):
        return 'Microsoft wireless keyboard/mouse?'
    return 'Enhanced ShockBurst device (nRF24 or compatible)'


def decode_station(d):
    """Packet from station/station.ino (32 bytes, 'TS' magic, little-endian)."""
    if len(d) != 32 or d[:2] != b'TS' or d[2] != 1:
        return None
    seq, up, sent, acked, temp, vdd = struct.unpack_from('<IIIIhH', d, 4)
    return {'retries': d[3], 'seq': seq, 'uptime_ms': up, 'sent': sent, 'acked': acked,
            'temp_c': temp, 'vdd_mv': vdd, 'channel': d[24], 'rate': d[25], 'pa': d[26]}


def fmt_addr(a):
    return ':'.join(f'{b:02X}' for b in a)


# --------------------------------------------------------------------- analysis
def analyse(occ):
    """Turn per-channel occupancy (0..1) into a list of findings."""
    out = []
    floor = statistics.median(occ)
    cands = []
    for k, c in WIFI.items():
        band = occ[max(0, c - 9):c + 10]
        busy = sum(v > floor + 0.02 for v in band) / len(band)
        mean = sum(band) / len(band)
        if busy >= 0.5 and mean >= floor + 0.03:
            cands.append((mean, k, c, busy))
    taken = []
    for mean, k, c, busy in sorted(cands, reverse=True):
        if all(abs(c - t) >= 15 for t in taken):
            taken.append(c)
            out.append(('Wi-Fi', f'Wi-Fi 802.11 network on channel {k}', f'{2400 + c - 10}-{2400 + c + 10} MHz',
                        f'{busy:.0%} of the 20 MHz block busy, mean occupancy {mean:.0%}', c))
    for b, c in BLE_CH:
        side = [occ[i] for i in range(c - 5, c + 6) if 0 <= i < NCH and abs(i - c) > 1]
        s = sum(side) / len(side)
        if occ[c] >= 0.03 and occ[c] > 2.5 * s + 0.01:
            out.append(('BLE', f'Bluetooth LE advertising (BLE ch {b})', f'{2400 + c} MHz',
                        f'spike {occ[c]:.0%} vs {s:.0%} around it', c))
    for c in range(NCH):
        v = occ[c]
        if v < 0.05 or c in (2, 26, 80) or v < max(occ[max(0, c - 1):c + 2]):
            continue
        side = [occ[i] for i in range(c - 6, c + 7) if 0 <= i < NCH and abs(i - c) > 2]
        s = sum(side) / len(side)
        if v > 3 * s + 0.02:
            g = 'nRF24 / ESB or other proprietary narrowband link'
            if 5 <= c <= 80 and c % 5 == 0:
                g = f'Zigbee/Thread 802.15.4 ch {11 + (c - 5) // 5}, or ' + g
            out.append(('narrowband', g, f'{2400 + c} MHz (nRF ch {c})',
                        f'peak {v:.0%} vs {s:.0%} beside it; try nRF24/ESB mode here', c))
    sub = occ[2:81]
    if sum(v > 0 for v in sub) >= 0.7 * len(sub) and max(sub) < 0.15:
        out.append(('hopping', 'Frequency hopper (Bluetooth Classic / BLE connections)', '2402-2480 MHz',
                    'weak activity spread evenly over the whole BT band', 41))
    best = min(range(72, 124), key=lambda c: (sum(occ[c - 2:c + 3]), abs(c - 100)))
    out.append(('advice', f'Quietest spot for your sensor network: nRF ch {best}', f'{2400 + best} MHz',
                f'occupancy {sum(occ[best - 2:best + 3]) / 5:.1%} over ch {best - 2}-{best + 2}', best))
    return out


# ----------------------------------------------------------------------- worker
class Worker(threading.Thread):
    """Owns the radio. GUI talks to it via request(); it posts events to q."""

    def __init__(self, q):
        super().__init__(daemon=True)
        self.q = q
        self.stop = threading.Event()
        self.req = None
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.radio = None

    def post(self, *ev):
        self.q.put(ev)

    def request(self, mode, cfg=None):
        with self.lock:
            self.req = (mode, cfg or {})
        self.stop.set()
        self.wake.set()

    def run(self):
        try:
            self.radio = Radio()
            if not self.radio.probe():
                self.post('error', 'Radio does not answer on SPI (registers read back wrong). '
                                   'Check the HAT / power, then restart.')
        except Exception as e:
            self.post('error', str(e))
            return
        self.post('log', 'radio ready')
        try:
            while True:
                self.wake.wait()
                with self.lock:
                    mode, cfg = self.req
                    self.wake.clear()
                    self.stop.clear()
                if mode == 'quit':
                    return
                if mode == 'idle':
                    self.radio.ce(0)
                    self.radio.wr(0x00, 0x08)
                    self.post('mode', 'idle')
                    continue
                try:
                    getattr(self, 'm_' + mode)(cfg, None)
                except Exception as e:
                    self.post('error', f'{mode}: {e!r}')
                if not self.stop.is_set():
                    self.post('mode', 'idle')
        finally:
            self.radio.close()

    def done(self, until):
        return self.stop.is_set() or (until is not None and time.time() >= until)

    # -- spectrum
    def m_spectrum(self, cfg, until):
        r = self.radio
        self.post('mode', 'spectrum')
        r.rx(0, '1M', 0x03, [0xE7] * 5)
        r.ce(0)
        while not self.done(until):
            t0 = time.time()
            hits = []
            for ch in range(NCH):
                r.wr(0x05, ch)
                r.ce(1)
                time.sleep(0.00025)       # >130 us settle + >40 us AGC/listen
                r.ce(0)
                hits.append(r.rd(0x09) & 1)
            self.post('sweep', hits, time.time() - t0)

    # -- BLE
    def m_ble(self, cfg, until):
        r = self.radio
        self.post('mode', 'ble')
        r.rx(2, '1M', 0x02, [rev8(x) for x in (0x8E, 0x89, 0xBE, 0xD6)])
        while not self.done(until):
            for ble_ch, nrf_ch in BLE_CH:
                r.retune(nrf_ch)
                t_end = time.time() + 0.4
                while time.time() < t_end and not self.done(until):
                    if not r.status() & 0x40:
                        time.sleep(0.0005)
                        continue
                    strong = r.rd(0x09) & 1
                    raw = r.payload()
                    r.wr(0x07, 0x40)
                    self.post('raw', 'ble')
                    pkt = dewhiten(bytes(rev8(b) for b in raw), ble_ch)
                    hdr, ln = pkt[0], pkt[1] & 0x3F
                    if ln < 6 or 2 + ln + 3 > 32:
                        continue
                    if bytes(rev8(x) for x in crc24(pkt[:2 + ln])) != pkt[2 + ln:5 + ln]:
                        continue
                    ptype = hdr & 0x0F
                    body = pkt[2:2 + ln]
                    if ptype in (0, 2, 4, 6):
                        info = decode_ad(body[6:])
                    elif ptype in (1, 3) and len(body) >= 12:
                        info = f'-> {mac(body[6:12])}'
                    else:
                        info = body[6:].hex()
                    self.post('ble', {'addr': mac(body[:6]), 'ptype': PDU_TYPES.get(ptype, str(ptype)),
                                      'rand': bool(hdr & 0x40), 'info': info, 'hint': apple_hint(info),
                                      'strong': strong, 'ch': ble_ch, 't': time.time()})
                if self.done(until):
                    break

    # -- ESB promiscuous
    def m_esb(self, cfg, until):
        r = self.radio
        self.post('mode', 'esb')
        rates = cfg.get('rates') or ['2M', '1M']
        chs = list(range(cfg.get('ch_lo', 0), cfg.get('ch_hi', 125) + 1))
        dwell = cfg.get('dwell', 0.08)
        # On-air "00 AA": noise byte + the real packet's 0xAA preamble -> what
        # follows is the real address. SETUP_AW=0 (officially illegal) = 2 bytes.
        r.rx(chs[0], rates[0], 0x00, [0xAA, 0x00])
        noise, last_stat = 0, time.time()
        while not self.done(until):
            for rate in rates:
                for ch in chs:
                    if self.done(until):
                        return
                    r.retune(ch, rate)
                    t_end = time.time() + dwell
                    while time.time() < t_end:
                        if not r.status() & 0x40:
                            time.sleep(0.0002)
                            continue
                        raw = r.payload()
                        r.wr(0x07, 0x40)
                        noise += 1
                        f = esb_decode(raw)
                        if f:
                            f.update(rate=rate, ch=ch, t=time.time(), strong=r.rd(0x09) & 1)
                            self.post('esb', f)
                            t_end = max(t_end, time.time() + 1.5)    # stay: device lives here
                    now = time.time()
                    if now - last_stat > 0.5:
                        self.post('esbstat', rate, ch, noise / (now - last_stat))
                        noise, last_stat = 0, now

    # -- targeted listen
    def m_listen(self, cfg, until):
        r = self.radio
        self.post('mode', 'listen')
        a = cfg['addr']
        r.rx(cfg['ch'], cfg['rate'], len(a) - 2, a, crc=cfg['crc'], size=cfg['size'],
             en_aa=cfg['ack'], dyn=cfg['dyn'])
        while not self.done(until):
            st = r.status()
            if not st & 0x40:
                time.sleep(0.001)
                continue
            while (r.rd(0x17) & 0x01) == 0:          # FIFO not empty
                n = r.spi.xfer2([0x60, 0xFF])[1] if cfg['dyn'] else cfg['size']
                if n > 32:
                    r.flush()
                    break
                data = r.payload(n)
                self.post('rx', {'t': time.time(), 'data': data, 'strong': r.rd(0x09) & 1})
            r.wr(0x07, 0x40)

    # -- auto survey
    def m_auto(self, cfg, until):
        plan = [('spectrum', cfg.get('t_spec', 8)), ('ble', cfg.get('t_ble', 12)),
                ('esb', cfg.get('t_esb', 40))]
        while not self.stop.is_set():
            for m, secs in plan:
                if self.stop.is_set():
                    return
                self.post('log', f'auto: {m} for {secs}s')
                getattr(self, 'm_' + m)(cfg, time.time() + secs)
                self.post('auto', m)


# -------------------------------------------------------------------------- GUI
BG, FG, PANEL, ACC = '#14161a', '#d8dee9', '#1e2127', '#5fb3f9'
CW, X0, SPEC_H, WF_H = 7, 46, 200, 120


def heat(v):
    """0..1 -> black/blue/cyan/yellow/red."""
    stops = [(0, (12, 14, 20)), (0.15, (20, 50, 140)), (0.4, (30, 170, 200)),
             (0.7, (240, 220, 60)), (1.0, (240, 60, 40))]
    v = max(0.0, min(1.0, v))
    for (a, ca), (b, cb) in zip(stops, stops[1:]):
        if v <= b:
            f = (v - a) / (b - a)
            return '#%02x%02x%02x' % tuple(int(x + (y - x) * f) for x, y in zip(ca, cb))
    return '#f03c28'


class App:
    def __init__(self, root):
        self.root = root
        root.title('nRF24 RF monitor - 2.4 GHz')
        root.configure(bg=BG)
        self.q = queue.Queue()
        self.worker = Worker(self.q)
        self.mode = self.req_mode = 'idle'
        self.recent = collections.deque(maxlen=12)     # last sweeps (bars)
        self.total = [0] * NCH                          # since reset (analysis)
        self.nsweeps = 0
        self.wf_acc, self.wf_n = [0] * NCH, 0
        self.sweep_dt = 0
        self.ble, self.esb = {}, {}
        self.spec_findings = []
        self.rate_cnt = collections.Counter()
        self.rate_t0 = time.time()
        self.rates_txt = ''
        self.esb_noise = ''
        self.dirty = set()
        self._style()
        self._build()
        self.worker.start()
        root.protocol('WM_DELETE_WINDOW', self.quit)
        root.after(100, self.poll)
        root.after(1000, self.refresh)

    # ---- layout
    def _style(self):
        s = ttk.Style()
        s.theme_use('clam')
        s.configure('.', background=BG, foreground=FG, fieldbackground=PANEL, bordercolor='#333')
        s.configure('TNotebook.Tab', background=PANEL, foreground=FG, padding=(10, 3))
        s.map('TNotebook.Tab', background=[('selected', '#2b3038')])
        s.configure('Treeview', background=PANEL, fieldbackground=PANEL, foreground=FG, rowheight=20)
        s.configure('Treeview.Heading', background='#2b3038', foreground=FG)
        s.configure('TButton', background='#2b3038', foreground=FG)
        s.map('TButton', background=[('active', '#3b4250')])
        s.configure('TRadiobutton', background=BG, foreground=FG)
        s.configure('TCheckbutton', background=BG, foreground=FG)
        s.configure('TLabel', background=BG, foreground=FG)
        s.configure('TFrame', background=BG)
        s.configure('Status.TLabel', foreground=ACC)

    def _build(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill='x')
        self.modevar = tk.StringVar(value='auto')
        for m, lbl in [('auto', 'Auto survey'), ('spectrum', 'Spectrum'), ('ble', 'BLE'),
                       ('esb', 'nRF24/ESB sniff'), ('listen', 'Listen')]:
            ttk.Radiobutton(top, text=lbl, value=m, variable=self.modevar).pack(side='left', padx=4)
        self.startbtn = ttk.Button(top, text='Start', command=self.toggle)
        self.startbtn.pack(side='left', padx=10)
        ttk.Button(top, text='Clear', command=self.clear).pack(side='left')
        self.status = ttk.Label(self.root, text='starting radio...', style='Status.TLabel')
        self.status.pack(fill='x', padx=10, pady=(0, 4))

        w = X0 + NCH * CW + 10
        self.spec = tk.Canvas(self.root, width=w, height=SPEC_H, bg=PANEL, highlightthickness=0)
        self.spec.pack(padx=6)
        self.wf = tk.Canvas(self.root, width=w, height=WF_H, bg=PANEL, highlightthickness=0)
        self.wf.pack(padx=6, pady=(0, 4))
        self._draw_axes()

        nb = ttk.Notebook(self.root)
        nb.pack(fill='both', expand=True, padx=6, pady=6)
        self.nb = nb
        self.t_id = self._tree(nb, 'Identified', [('kind', 90), ('what', 380), ('where', 170),
                                                   ('evidence', 340), ('seen', 70)])
        self.t_ble = self._tree(nb, 'BLE devices', [('addr', 140), ('type', 120), ('pkts', 50),
                                                     ('strong', 55), ('ch', 35), ('decoded', 520),
                                                     ('seen', 70)])
        esbf = ttk.Frame(nb)
        nb.add(esbf, text='nRF24/ESB devices')
        self._esb_opts(esbf)
        self.t_esb = self._tree(esbf, None, [('addr', 140), ('rate', 45), ('chs', 90), ('pkts', 45),
                                             ('payload', 260), ('guess', 330), ('seen', 70)])
        lf = ttk.Frame(nb)
        nb.add(lf, text='Listen')
        self._listen_opts(lf)
        self.t_rx = self._text(lf)
        logf = ttk.Frame(nb)
        nb.add(logf, text='Log')
        b = ttk.Frame(logf)
        b.pack(fill='x')
        ttk.Button(b, text='Save log...', command=self.save_log).pack(side='right', padx=4, pady=2)
        self.t_log = self._text(logf)

    def _tree(self, parent, title, cols):
        f = ttk.Frame(parent)
        if title:
            parent.add(f, text=title)
        else:
            f.pack(fill='both', expand=True)
        t = ttk.Treeview(f, columns=[c for c, _ in cols], show='headings', height=9)
        for c, wd in cols:
            t.heading(c, text=c, command=lambda c=c, t=t: self._sort(t, c))
            t.column(c, width=wd, stretch=c in ('what', 'decoded', 'guess', 'evidence'))
        sb = ttk.Scrollbar(f, orient='vertical', command=t.yview)
        t.configure(yscrollcommand=sb.set)
        sb.pack(side='right', fill='y')
        t.pack(fill='both', expand=True)
        return t

    def _sort(self, t, col):
        rows = [(t.set(i, col), i) for i in t.get_children('')]
        num = lambda s: (0, float(s.rstrip('%'))) if s.rstrip('%').replace('.', '', 1).isdigit() else (1, s)
        rows.sort(key=lambda r: num(r[0]), reverse=col in ('pkts', 'strong'))
        for k, (_, i) in enumerate(rows):
            t.move(i, '', k)

    def _text(self, parent):
        t = tk.Text(parent, bg=PANEL, fg=FG, insertbackground=FG, height=10, font=('monospace', 9))
        t.pack(fill='both', expand=True)
        return t

    def _esb_opts(self, f):
        o = ttk.Frame(f)
        o.pack(fill='x', pady=2)
        ttk.Label(o, text='rates').pack(side='left')
        self.esb_rates = {r: tk.BooleanVar(value=r != '250k') for r in RATES}
        for r, v in self.esb_rates.items():
            ttk.Checkbutton(o, text=r, variable=v).pack(side='left')
        self.esb_lo, self.esb_hi = tk.IntVar(value=2), tk.IntVar(value=84)
        self.esb_dwell = tk.IntVar(value=80)
        for lbl, var, lo, hi in [('  ch from', self.esb_lo, 0, 125), ('to', self.esb_hi, 0, 125),
                                 ('  dwell ms', self.esb_dwell, 10, 2000)]:
            ttk.Label(o, text=lbl).pack(side='left', padx=(6, 2))
            tk.Spinbox(o, from_=lo, to=hi, textvariable=var, width=5, bg=PANEL, fg=FG).pack(side='left')
        self.esb_lbl = ttk.Label(o, text='', style='Status.TLabel')
        self.esb_lbl.pack(side='left', padx=10)

    def _listen_opts(self, f):
        o = ttk.Frame(f)
        o.pack(fill='x', pady=2)
        self.l_ch, self.l_rate = tk.IntVar(value=100), tk.StringVar(value='1M')
        self.l_addr = tk.StringVar(value='"1Node"')
        self.l_crc, self.l_size = tk.IntVar(value=2), tk.IntVar(value=32)
        self.l_dyn, self.l_ack = tk.BooleanVar(value=False), tk.BooleanVar(value=False)
        ttk.Label(o, text='ch').pack(side='left')
        tk.Spinbox(o, from_=0, to=125, textvariable=self.l_ch, width=4, bg=PANEL, fg=FG).pack(side='left')
        ttk.Label(o, text=' rate').pack(side='left')
        ttk.Combobox(o, values=list(RATES), textvariable=self.l_rate, width=5, state='readonly').pack(side='left')
        ttk.Label(o, text=' address').pack(side='left')
        tk.Entry(o, textvariable=self.l_addr, width=14, bg=PANEL, fg=FG, insertbackground=FG).pack(side='left')
        ttk.Label(o, text=' CRC bytes').pack(side='left')
        ttk.Combobox(o, values=[0, 1, 2], textvariable=self.l_crc, width=2, state='readonly').pack(side='left')
        ttk.Label(o, text=' size').pack(side='left')
        tk.Spinbox(o, from_=1, to=32, textvariable=self.l_size, width=3, bg=PANEL, fg=FG).pack(side='left')
        ttk.Checkbutton(o, text='dynamic', variable=self.l_dyn).pack(side='left', padx=4)
        ttk.Checkbutton(o, text='auto-ACK (transmits ACKs)', variable=self.l_ack).pack(side='left')
        ttk.Label(f, text='Address: hex MSB-first as seen on air (E7E7E7E7E7, as listed in the ESB tab), '
                          'or "quoted text" written like the RF24 library does (e.g. "1Node"). '
                          'Dynamic payloads need auto-ACK.').pack(fill='x')

    def _draw_axes(self):
        c = self.spec
        base = SPEC_H - 22
        for ch in range(0, NCH, 10):
            x = X0 + ch * CW
            c.create_line(x, base, x, base + 4, fill='#666')
            c.create_text(x, base + 9, text=f'{2400 + ch}', fill='#888', font=('sans', 7))
        c.create_text(4, base + 9, text='MHz', fill='#888', anchor='w', font=('sans', 7))
        for frac in (0.25, 0.5, 0.75, 1.0):
            y = base - frac * (base - 36)
            c.create_line(X0, y, X0 + NCH * CW, y, fill='#2a2e36', dash=(2, 3))
            c.create_text(X0 - 4, y, text=f'{frac:.0%}', fill='#777', anchor='e', font=('sans', 7))
        for k, ch in WIFI.items():   # Wi-Fi channel brackets (1/6/11 stronger)
            main = k in (1, 6, 11)
            y = 8 + (k % 3) * 8 if not main else 6
            x1, x2 = X0 + (ch - 10) * CW, X0 + (ch + 10) * CW
            col = '#8a6dd8' if main else '#3d3557'
            if main:
                c.create_line(x1, y + 4, x1, y, x2, y, x2, y + 4, fill=col)
                c.create_text((x1 + x2) / 2, y + 7, text=f'Wi-Fi {k}', fill=col, font=('sans', 7))
        for b, ch in BLE_CH:
            x = X0 + ch * CW + CW / 2
            c.create_polygon(x - 4, 28, x + 4, 28, x, 34, fill=ACC)
            c.create_text(x, 22, text=f'BLE{b}', fill=ACC, font=('sans', 7))
        self.bars = [c.create_rectangle(X0 + i * CW, base, X0 + i * CW + CW - 1, base, fill=ACC, width=0)
                     for i in range(NCH)]
        self.avgline = c.create_line(0, 0, 0, 0, fill='#f0a040', width=1)
        c.create_text(X0 + 4, 44, anchor='w', fill='#777', font=('sans', 7),
                      text='bars: last 12 sweeps   orange: average since Clear   (RPD bit: signal > about -64 dBm)')
        self.marks = []
        # waterfall: small image, one row per 4 sweeps, zoomed into a big one
        self.wf_small = tk.PhotoImage(width=NCH, height=WF_H // 2)
        self.wf_tmp = tk.PhotoImage(width=NCH, height=WF_H // 2)
        self.wf_big = tk.PhotoImage(width=NCH * CW, height=WF_H)
        self.wf_small.put(heat(0), to=(0, 0, NCH, WF_H // 2))
        self.wf.create_image(X0, 0, image=self.wf_big, anchor='nw')
        self.wf.create_text(4, 6, text='time\n  v', fill='#888', anchor='nw', font=('sans', 7))
        self._wf_blit()

    def _wf_blit(self):
        self.root.tk.call(self.wf_big, 'copy', self.wf_small, '-zoom', CW, 2)

    # ---- control
    def toggle(self):
        if self.mode != 'idle':
            self.worker.request('idle')
            return
        m = self.modevar.get()
        cfg = {}
        if m in ('esb', 'auto'):
            rates = [r for r, v in self.esb_rates.items() if v.get()] or ['2M']
            lo, hi = sorted((self.esb_lo.get(), self.esb_hi.get()))
            cfg.update(rates=rates, ch_lo=lo, ch_hi=hi, dwell=self.esb_dwell.get() / 1000)
        if m == 'listen':
            try:
                cfg = self._listen_cfg()
            except ValueError as e:
                messagebox.showerror('Listen settings', str(e))
                return
            self.nb.select(3)
        self.req_mode = m
        self.worker.request(m, cfg)

    def _listen_cfg(self):
        a = self.l_addr.get().strip()
        if a[:1] in '"\'' and a[-1:] == a[:1] and len(a) > 2:
            addr = list(a[1:-1].encode())           # RF24 style: bytes go in LSB first
        else:
            h = a.replace(':', '').replace(' ', '').removeprefix('0x')
            addr = list(bytes.fromhex(h))[::-1]      # shown MSB first -> register LSB first
        if not 3 <= len(addr) <= 5:
            raise ValueError('address must be 3-5 bytes')
        dyn, ack = self.l_dyn.get(), self.l_ack.get()
        if dyn and not ack:
            raise ValueError('dynamic payloads need auto-ACK ticked (nRF24 requirement)')
        if dyn and self.l_crc.get() == 0:
            raise ValueError('auto-ACK / dynamic payloads need CRC')
        return {'ch': self.l_ch.get(), 'rate': self.l_rate.get(), 'addr': addr,
                'crc': int(self.l_crc.get()), 'size': self.l_size.get(), 'dyn': dyn, 'ack': ack}

    def clear(self):
        self.recent.clear()
        self.total, self.nsweeps = [0] * NCH, 0
        self.ble.clear(); self.esb.clear(); self.spec_findings = []
        for t in (self.t_ble, self.t_esb, self.t_id):
            t.delete(*t.get_children())
        self.t_rx.delete('1.0', 'end')
        self._draw_spectrum()

    def quit(self):
        self.worker.request('quit')
        self.worker.join(2)
        self.root.destroy()

    def log(self, msg):
        self.t_log.insert('end', time.strftime('%H:%M:%S ') + msg + '\n')
        self.t_log.see('end')

    def save_log(self):
        p = filedialog.asksaveasfilename(defaultextension='.txt', initialfile='rf_monitor_log.txt')
        if p:
            with open(p, 'w') as f:
                f.write(self.t_log.get('1.0', 'end'))

    # ---- events from worker
    def poll(self):
        n = 0
        try:
            while n < 2000:
                ev = self.q.get_nowait()
                n += 1
                getattr(self, 'ev_' + ev[0])(*ev[1:])
        except queue.Empty:
            pass
        self.root.after(100, self.poll)

    def ev_error(self, msg):
        self.log('ERROR ' + msg)
        self.status.config(text='ERROR: ' + msg, foreground='#ff6b6b')
        messagebox.showerror('Radio', msg)

    def ev_log(self, msg):
        self.log(msg)
        if msg == 'radio ready':
            self.status.config(text='radio ready - pick a mode and press Start')
            if len(sys.argv) > 1 and sys.argv[1] in ('auto', 'spectrum', 'ble', 'esb'):
                self.modevar.set(sys.argv[1])
                self.toggle()

    def ev_mode(self, m):
        if m == 'idle' or self.req_mode != 'auto' or self.mode == 'idle':
            self.log(f'mode: {m}')
        self.mode = 'idle' if m == 'idle' else ('auto:' + m if self.req_mode == 'auto' else m)
        self.startbtn.config(text='Start' if m == 'idle' else 'Stop')
        if m == 'idle':
            self.status.config(text='stopped')

    def ev_auto(self, m):
        if m == 'spectrum':
            self.spec_findings = analyse(self._occ())

    def ev_raw(self, kind):
        self.rate_cnt['raw'] += 1

    def ev_sweep(self, hits, dt):
        self.sweep_dt = dt
        self.rate_cnt['sweeps'] += 1
        self.recent.append(hits)
        self.nsweeps += 1
        for i, h in enumerate(hits):
            self.total[i] += h
            self.wf_acc[i] += h
        self.wf_n += 1
        if self.wf_n == 4:
            row = '{' + ' '.join(heat(v / 4) for v in self.wf_acc) + '}'
            self.root.tk.call(self.wf_tmp, 'copy', self.wf_small)
            self.wf_small.put(row, to=(0, 0))
            self.root.tk.call(self.wf_small, 'copy', self.wf_tmp, '-from', 0, 0, NCH, WF_H // 2 - 1,
                              '-to', 0, 1)
            self._wf_blit()
            self.wf_acc, self.wf_n = [0] * NCH, 0
        self.dirty.add('spec')

    def ev_ble(self, d):
        self.rate_cnt['ble'] += 1
        s = self.ble.setdefault(d['addr'], {'n': 0, 'strong': 0, 'type': '', 'info': '', 'hint': ''})
        s['n'] += 1
        s['strong'] += d['strong']
        s['ch'], s['t'], s['rand'] = d['ch'], d['t'], d['rand']
        if d['ptype'] in ('ADV_IND', 'ADV_NONCONN_IND', 'ADV_SCAN_IND', 'SCAN_RSP') or not s['type']:
            s['type'] = d['ptype']
            if d['info'] and not d['info'].startswith('->'):
                s['info'], s['hint'] = d['info'], d['hint']
        if s['n'] == 1:
            self.log(f"BLE {d['addr']} {d['ptype']} {d['hint'] or d['info']}")
        self.dirty.add('ble')

    def ev_esb(self, f):
        self.rate_cnt['esb'] += 1
        key = fmt_addr(f['addr'])
        s = self.esb.setdefault(key, {'n': 0, 'chs': set(), 'rates': set(), 'payload': b'', 'guess': ''})
        s['n'] += 1
        s['chs'].add(f['ch'])
        s['rates'].add(f['rate'])
        s['t'] = f['t']
        if f['payload'] or not s['payload']:
            s['payload'] = f['payload']
        s['guess'] = esb_guess(f['addr'], f['payload']) if f['payload'] or not s['guess'] else s['guess']
        if s['n'] in (1, 2):
            self.log(f"ESB {'candidate' if s['n'] == 1 else 'CONFIRMED'} {key} {f['rate']} ch{f['ch']} "
                     f"len={len(f['payload'])} {f['payload'].hex()}  {s['guess']}")
        self.dirty.add('esb')

    def ev_esbstat(self, rate, ch, noise):
        self.esb_noise = f'{rate} ch{ch}  {noise:.0f} raw frames/s'
        if noise == 0:
            self.esb_noise += '  (none: chip may not accept the 2-byte address trick)'

    def ev_rx(self, d):
        self.rate_cnt['rx'] += 1
        data = d['data']
        asc = ''.join(chr(b) if 32 <= b < 127 else '.' for b in data)
        ts = decode_station(data)
        if ts:
            last = getattr(self, 'ts_last', None)
            self.ts_last = ts['seq']
            if last is None or ts['seq'] == last:
                gap = '' if last is None else '  (repeat: our ACK was lost)'
            elif ts['seq'] < last:
                gap = '  (station restarted / counters zeroed)'
            else:
                gap = f"  ** {ts['seq'] - last - 1} lost **" if ts['seq'] - last > 1 else ''
            asc = (f"STATION seq {ts['seq']}  up {ts['uptime_ms'] / 1000:.0f}s  acked {ts['acked']}/{ts['sent']}  "
                   f"prev-retries {ts['retries']}  {ts['temp_c']}C {ts['vdd_mv']}mV{gap}")
            data = data[:4]
        self.t_rx.insert('end', f"{time.strftime('%H:%M:%S', time.localtime(d['t']))} "
                                f"{'STRONG' if d['strong'] else 'weak  '} len={len(data):2d}  "
                                f"{data.hex(' ')}  {asc if ts else '|' + asc + '|'}\n")
        self.t_rx.see('end')

    # ---- periodic redraw
    def _occ(self):
        return [t / self.nsweeps for t in self.total] if self.nsweeps else [0.0] * NCH

    def _draw_spectrum(self):
        base = SPEC_H - 22
        top = 36
        n = len(self.recent) or 1
        rec = [sum(s[i] for s in self.recent) / n for i in range(NCH)]
        for i, v in enumerate(rec):
            self.spec.coords(self.bars[i], X0 + i * CW, base - v * (base - top), X0 + i * CW + CW - 1, base)
            self.spec.itemconfigure(self.bars[i], fill=heat(0.3 + 0.7 * v) if v else '#2a2e36')
        occ = self._occ()
        pts = []
        for i, v in enumerate(occ):
            pts += [X0 + i * CW + CW / 2, base - v * (base - top)]
        self.spec.coords(self.avgline, *pts)
        for m in self.marks:
            self.spec.delete(m)
        self.marks = []
        for kind, what, where, ev, ch in self.spec_findings:
            if kind in ('narrowband', 'advice'):
                x = X0 + ch * CW + CW / 2
                col = '#7bd88f' if kind == 'advice' else '#ff6b6b'
                self.marks.append(self.spec.create_line(x, 36, x, base, fill=col, dash=(3, 2)))
                self.marks.append(self.spec.create_text(x + 3, 52, anchor='w', fill=col, font=('sans', 7),
                                                        text='your net?' if kind == 'advice' else f'ch{ch}'))

    def refresh(self):
        now = time.time()
        if 'spec' in self.dirty:
            if self.nsweeps and (self.nsweeps % 10 == 0 or not self.spec_findings):
                self.spec_findings = analyse(self._occ())
            self._draw_spectrum()
        if 'ble' in self.dirty:
            for addr, s in self.ble.items():
                vals = (addr + (' r' if s.get('rand') else ''), s['type'], s['n'],
                        f"{100 * s['strong'] / s['n']:.0f}%", s['ch'], s['hint'] or s['info'],
                        f"{now - s['t']:.0f}s ago")
                if self.t_ble.exists(addr):
                    self.t_ble.item(addr, values=vals)
                else:
                    self.t_ble.insert('', 'end', iid=addr, values=vals)
        if 'esb' in self.dirty:
            for key, s in self.esb.items():
                vals = (key, '/'.join(sorted(s['rates'])), ','.join(map(str, sorted(s['chs'])))[:20], s['n'],
                        s['payload'].hex(' ')[:90], s['guess'] + ('' if s['n'] > 1 else '  (seen once)'),
                        f"{now - s['t']:.0f}s ago")
                if self.t_esb.exists(key):
                    self.t_esb.item(key, values=vals)
                else:
                    self.t_esb.insert('', 'end', iid=key, values=vals)
        self.dirty.clear()
        self._refresh_identified(now)
        dt = now - self.rate_t0
        if dt >= 2:
            c = self.rate_cnt
            parts = []
            if c['sweeps']:
                parts.append(f"{c['sweeps'] / dt:.1f} sweeps/s ({self.sweep_dt * 1000:.0f} ms)")
            if c['raw'] or c['ble']:
                parts.append(f"BLE {c['ble'] / dt:.1f} pkt/s ({c['raw'] / dt:.0f} raw)")
            if c['esb']:
                parts.append(f"ESB {c['esb'] / dt:.1f} frames/s")
            if c['rx']:
                parts.append(f"RX {c['rx'] / dt:.1f} pkt/s")
            self.rates_txt = '  '.join(parts)
            self.rate_cnt.clear()
            self.rate_t0 = now
        if not self.status.cget('text').startswith('ERROR'):
            if self.mode != 'idle':
                self.status.config(text=f'running: {self.mode}   {self.rates_txt}   {len(self.ble)} BLE, '
                                        f'{sum(s["n"] > 1 for s in self.esb.values())} ESB devices   '
                                        f'{self.nsweeps} sweeps')
        if self.mode.endswith('esb'):
            self.esb_lbl.config(text=self.esb_noise)
        self.root.after(1000, self.refresh)

    def _refresh_identified(self, now):
        rows = []
        for kind, what, where, ev, ch in self.spec_findings:
            rows.append((kind, what, where, ev, f'{self.nsweeps} sweeps'))
        if self.ble:
            vendors = collections.Counter()
            for s in self.ble.values():
                info = s['info'] + ' ' + s['hint']
                v = info.split('mfr=')[1].split()[0] if 'mfr=' in info else (
                    'named' if 'name=' in info else 'other')
                vendors[v] += 1
            live = sum(now - s['t'] < 60 for s in self.ble.values())
            rows.append(('BLE', f'{len(self.ble)} Bluetooth LE devices ({live} active in last minute)',
                         '2402/2426/2480 MHz', ', '.join(f'{k}: {n}' for k, n in vendors.most_common(6)),
                         f"{now - max(s['t'] for s in self.ble.values()):.0f}s ago"))
            for addr, s in sorted(self.ble.items(), key=lambda kv: -kv[1]['n'])[:8]:
                name = s['info'].split("name='")[1].split("'")[0] if "name='" in s['info'] else ''
                what = s['hint'] or (f'"{name}"' if name else '') or s['info'][:60] or s['type']
                rows.append(('  BLE dev', what, addr, f"{s['n']} pkts, {100 * s['strong'] / s['n']:.0f}% strong",
                             f"{now - s['t']:.0f}s ago"))
        for key, s in self.esb.items():
            if s['n'] < 2:
                continue
            rows.append(('nRF24/ESB', s['guess'], f"{key} @ {'/'.join(sorted(s['rates']))} ch "
                         f"{','.join(map(str, sorted(s['chs'])))[:20]}", f"{s['n']} CRC-valid frames",
                         f"{now - s['t']:.0f}s ago"))
        old = self.t_id.get_children()
        for i, r in enumerate(rows):
            if i < len(old):
                self.t_id.item(old[i], values=r)
            else:
                self.t_id.insert('', 'end', values=r)
        if len(old) > len(rows):
            self.t_id.delete(*old[len(rows):])


def main():
    root = tk.Tk()
    root.geometry(f'{X0 + NCH * CW + 30}x780')
    App(root)
    root.mainloop()


if __name__ == '__main__':
    main()
