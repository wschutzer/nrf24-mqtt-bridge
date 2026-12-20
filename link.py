#!/usr/bin/env python3
"""Radio-only control and link testing for the STM32 station v3 (station/station.ino).

The station is controlled ONLY over the radio (commands ride on the Pi's ACK payloads),
so it can sit wherever the sensor will live. Both sides fall back to the SAFE config
(ch 80 = 2480 MHz, 250 kbps) when contact is lost, so they always find each other again. On SAFE
both step their PA (the station per packet, the Pi every 4.5 s) until ACKs get through,
because full power overloads the receivers when the boards are close together.

    .venv/bin/python link.py monitor                      live telemetry (Ctrl-C to stop)
    .venv/bin/python link.py set --rate 1M --pa low       switch config, then monitor
    .venv/bin/python link.py sweep                        rate x power matrix
    .venv/bin/python link.py channels --rate 250k --pa max   which channels work best
    .venv/bin/python link.py soak --minutes 30            long run, one line per minute
    .venv/bin/python link.py uplink                       transmit-only test: NO_ACK bursts per rate x PA
    .venv/bin/python link.py selftest                     bench check of handshake + fallbacks
    .venv/bin/python link.py reboot                       reboot the station by radio
    .venv/bin/python link.py info                         firmware build, bootloader, update state
    .venv/bin/python link.py ota station/build/station.ino.bin   firmware update over the radio
    .venv/bin/python link.py confirm                      confirm a new firmware by hand

OTA (station v4 + bootloader): the image goes over in 28-byte chunks on ACK payloads, the
station checks the CRC32 and reboots, the bootloader backs up the old firmware and installs
the new one, and `ota` confirms it once it reports the expected build. An unconfirmed
firmware resets itself after 5 min; after 3 such boots the bootloader rolls back.

Common options: --ch --rate 250k|1M|2M --pa min|low|high|max --pi-pa ... --arc 0-15 --no-lna
Channels: only 0-83 (2400-2483 MHz) are inside the 2.4 GHz ISM band; higher ones are refused.
--no-lna: clear RF_SETUP bit 0 on the station (RF24 sets it by default; on Si24R1 clones it is
the 3rd TX power bit, +6 dB). The station reports RF_SETUP as read back from its chip.
--interval ms. Results of sweep/channels/soak are saved as CSV under results/.
"""
import argparse
import zlib
import csv
import datetime
import os
import random
import struct
import sys
import time
from collections import namedtuple
from dataclasses import dataclass, replace

from pyrf24 import (RF24, RF24_1MBPS, RF24_250KBPS, RF24_2MBPS, RF24_PA_HIGH, RF24_PA_LOW,
                    RF24_PA_MAX, RF24_PA_MIN)

ADDRESS = b'1Node'
RATES = [RF24_250KBPS, RF24_1MBPS, RF24_2MBPS]
RATE_NAMES = ['250k', '1M', '2M']
PAS = [RF24_PA_MIN, RF24_PA_LOW, RF24_PA_HIGH, RF24_PA_MAX]
PA_NAMES = ['min', 'low', 'high', 'max']
PA_DBM = [-18, -12, -6, 0]
F_TRIAL, F_SAFE, F_REVERTED, F_BURST = 1, 2, 4, 8
F_FW_TRIAL, F_FW_ROLLEDBACK, F_NO_OTA, F_RTC_UNSET = 16, 32, 64, 128
F_NO_BOOTLOADER = F_NO_OTA        # v4 name
TEL_VERSIONS = (3, 4, 5, 6)
# 'BM' v1: station "bme280" (Blue Pill + BME280), sent to pipe 2 ("2Node") so it never takes
# the ACK payloads queued for station1 on pipe 1. See station/f1/bme280/bme280.ino (struct Report).
BME_ADDRESS = b'2Node'
BME_PKT = struct.Struct('<2sBBIhHIHHHBBHHI')
BmeReport = namedtuple('BmeReport', 'magic ver flags runs temp hum pres vdd bat sol tries lost awake_ms '
                       'interval build')
BME_SENSOR_OK, BME_BAT, BME_SOL, BME_COLD, BME_USB, BME_WDT, BME_PA_LOW = 1, 2, 4, 8, 16, 32, 64
# BmeReport.tries: low nibble = attempt of this packet, high nibble = auto-retransmits the
# previous delivered report needed (link margin: 0 is perfect, 15 + a new attempt is the edge)
REPORT_PKT = struct.Struct('<2sBBIIHHhHBBHHIBB')   # 'TR': one per wake of a sleeping station (v6)
assert REPORT_PKT.size == 32
Report = namedtuple('Report', 'magic ver flags wake rtc vdd vbat temp10 last_awake_ms tries pa failed '
                              'interval build reset rfsetup')
SLEEP_NEVER = 0xFFFF

TEL = struct.Struct('<2sBBIIHHBBBBHH3sBHbB')
assert TEL.size == 32
Tel = namedtuple('Tel', 'magic ver flags seq uptime cfg echo ch rate pa arc sent acked attempts rfsetup '
                        'vdd temp reset lna')
PA_NOLNA = 0x80                    # in the wire pa byte: RF_SETUP bit 0 forced off
ISM_MAX_CH = 83                    # 2483 MHz


def parse_tel(data):
    v = list(TEL.unpack(data))
    v[13] = int.from_bytes(v[13], 'little')        # attempts u24
    raw_pa = v[9]
    v[9] = raw_pa & 3
    return Tel._make(v + [not raw_pa & PA_NOLNA])


def pa_text(pa, lna=True):
    return PA_NAMES[pa] + ('' if lna else '-nolna')
CMD = struct.Struct('<cBHBBBBHH')
assert CMD.size == 12
OTA_BEGIN = struct.Struct('<cBHIIIBB')         # 'C' 4 id size crc build gap_ms trial_10s
assert OTA_BEGIN.size == 18
OTA_PKT = struct.Struct('<2sBBHHHHIIIII')
assert OTA_PKT.size == 32
OtaPkt = namedtuple('OtaPkt', 'magic ver state session want have total build seq uptime sent acked')
OTA_STATES = {1: 'receiving', 2: 'committed', 3: 'FAILED (CRC)', 4: 'aborted', 5: 'FAILED (bad vectors)',
              6: 'refused', 7: 'FAILED (flash write)'}
REFUSALS = {1: 'bootloader too old (it updates itself 1 min after the firmware is confirmed)',
            2: 'no external flash', 3: 'bad image size', 4: 'external flash erase failed',
            6: 'a new firmware is still unconfirmed',
            8: 'the bootloader cannot read the external flash (the firmware rewrites it 1 min after boot)'}
HEALTH_PKT = struct.Struct('<2sBBIHH3sBIBBBBII')
assert HEALTH_PKT.size == 32
Health = namedtuple('Health', 'magic ver flags rtc vbat vdd xflash rtc_state golden backup_ok fallback crashes '
                              'event event_build boots')
EVENTS = {0: 'none', 1: 'installed', 2: 'REJECTED by the bootloader', 3: 'ROLLED BACK (not confirmed)',
          4: 'CRASH LOOP -> backup restored', 5: 'CRASH LOOP -> golden restored', 6: 'crash loop, nothing left to restore',
          7: 'bootloader updated', 8: 'empty app slot -> recovered'}
FALLBACKS = {0: 'none', 1: 'running the backup', 2: 'running the golden image', 3: 'out of fallbacks'}
INFO_PKT = struct.Struct('<2sBBIHHIBB2xIII')
assert INFO_PKT.size == 32
Info = namedtuple('Info', 'magic ver flags fw_build boot_ver flash_kb max_image stage_ok stage_bits '
                          'stage_size stage_build seq')
OTA_CHUNK = 28
OTA_MAX_IMAGE = 130560
APP_ADDR = 0x08010000


def fw_flags_text(flags):
    parts = [n for bit, n in ((F_FW_TRIAL, 'NEW FIRMWARE, UNCONFIRMED'), (F_FW_ROLLEDBACK, 'last update ROLLED BACK'),
                              (F_NO_OTA, 'no OTA possible'), (F_RTC_UNSET, 'RTC not set')) if flags & bit]
    return ', '.join(parts)


def rtc_cmd(cmd_id):
    """op 7 payload: Unix time in bytes 4-7. It waits in the ACK FIFO for the next station packet
    (up to one interval, ~0.5 s on average): rounded up by that."""
    return struct.pack('<cBHI', b'C', 7, cmd_id, int(time.time() + 1.0)) + b'\0' * 4


def build_text(b):
    return f'{b} ({datetime.datetime.fromtimestamp(b):%Y-%m-%d %H:%M:%S})' if b else '0 (unstamped)'
RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')


@dataclass
class Cfg:
    ch: int = 80
    rate: int = 0
    pa: int = 3          # station PA
    arc: int = 15
    interval: int = 1000
    pi_pa: int = 3       # Pi PA (its ACKs / commands); not sent to the station
    id: int = 0
    lna: bool = True     # station RF_SETUP bit 0 (RF24 default on)

    def trial_s(self):
        return max(8.0, 4 * self.interval / 1000)

    def lost_s(self):
        return max(30.0, 10 * self.interval / 1000)

    def __str__(self):
        return (f'ch {self.ch} {RATE_NAMES[self.rate]} station PA {pa_text(self.pa, self.lna)} '
                f'Pi PA {PA_NAMES[self.pi_pa]} arc {self.arc} every {self.interval} ms')


SAFE = Cfg()


def log(msg):
    print(f'{datetime.datetime.now():%H:%M:%S} {msg}', flush=True)


def reset_text(r):
    parts = [n for bit, n in ((1, 'WATCHDOG'), (2, 'power-on'), (4, 'reset pin'), (8, 'software'),
                              (16, 'standby wake')) if r & bit]
    return '+'.join(parts) or 'none'


def report_text(r):
    clock = 'clock not set' if r.flags & F_RTC_UNSET else f'{datetime.datetime.fromtimestamp(r.rtc):%H:%M:%S}'
    return (f'report #{r.wake}: {r.temp10 / 10:.1f} C, Vdd {r.vdd} mV, VBAT {r.vbat} mV, station clock {clock}, '
            f'try {r.tries >> 4}, PA {pa_text(r.pa & 3, not r.pa & PA_NOLNA)}, previous wake {r.last_awake_ms} ms'
            + (f', {r.failed} reports lost before' if r.failed else '') + f', every {r.interval} s')


class Link:
    def __init__(self, quiet=False):
        r = RF24(22, 0)
        if not r.begin():
            sys.exit('radio.begin() failed - check the HAT')
        r.set_auto_ack(True)
        r.dynamic_payloads = True
        r.ack_payloads = True
        r.open_rx_pipe(1, ADDRESS)
        r.open_rx_pipe(2, BME_ADDRESS)
        self.r = r
        self.quiet = quiet
        self.known = {0: SAFE}
        self.cur = self.prev = SAFE
        self.outstanding = None        # (op, cfg, bytes) waiting for the station's echo
        self.follow = True
        self.trial_until = None
        self.last_rx = time.monotonic()
        self.last_seq = None
        self.last_tel = None
        self.dups = 0
        self.safe_locked = False
        self.safe_step = 0
        self.safe_prev = None
        self.last_step = time.monotonic()
        self.burst = None              # uplink burst in progress (dict)
        self.burst_result = None
        self.pi_lna = True             # Pi RF_SETUP bit 0 (whole run; --pi-no-lna)
        self.rx_offset = 0             # Pi listens on ch+rx_offset during bursts only
        self.outstanding_count = 0
        self.outstanding_raw = None
        self.ota = None                # OTA session being served (dict)
        self.last_info = None
        self.last_health = None
        self.auto_rtc = True           # set the station clock whenever it reports it unset
        self.rtc_sent = 0.0
        self.test_corrupt = None       # OTA tests: corrupt chunk N once / stall at N chunks
        self.test_stall = None
        self.auto_confirm = True       # confirm a new firmware whenever one shows up
        self.confirm_sent = 0.0
        self.next_id = random.randint(1, 50000)
        self.want_awake = not os.environ.get('LINK_NO_WAKE')   # "stay awake" in the ACK payload (v6)
        self.last_report = None
        self.on_report = None          # callback(Report) for each sensor report
        self.on_bme = None             # callback(BmeReport) for each bme280 station report
        self._apply()

    # ---- radio -------------------------------------------------------------------
    def _apply(self):
        r, c = self.r, self.cur
        r.listen = False
        r.channel = c.ch + (self.rx_offset if self.burst else 0)
        r.data_rate = RATES[c.rate]
        r.set_pa_level(PAS[c.pi_pa], self.pi_lna)
        r.flush_tx()
        r.flush_rx()
        r.listen = True
        self._load()

    def _load(self):
        if self.outstanding:
            if self.outstanding[0] == 7:           # clock: always the current time
                op, cfg, _ = self.outstanding
                self.outstanding = (op, cfg, rtc_cmd(cfg.id))
            self.r.flush_tx()
            self.r.write_ack_payload(1, self.outstanding[2])
        elif self.want_awake and not self.burst and not self.ota and self.cur.id == 0:
            # a sleeping station that finds any payload in our ACK stays awake; an awake one
            # restarts its idle time with each new id
            self.next_id = self.next_id % 65535 + 1
            self.r.flush_tx()
            self.r.write_ack_payload(1, CMD.pack(b'C', 12, self.next_id, 0, 0, 0, 0, 0, 0))

    def close(self):
        self.r.listen = False
        self.r.power = False

    # ---- receive + state machine -------------------------------------------------
    def poll(self, block=0.0):
        """Read packets for `block` seconds; returns list of (Tel, duplicate)."""
        end = time.monotonic() + block
        out = []
        while True:
            while self.r.available():
                n = self.r.get_dynamic_payload_size()
                if n < 1 or n > 32:
                    self.r.flush_rx()
                    break
                data = bytes(self.r.read(n))
                if n == 32 and data[:2] == b'BM':
                    if self.on_bme and data[2] == 1:
                        self.on_bme(BmeReport._make(BME_PKT.unpack(data)))
                    continue
                if n != 32 or data[2] not in TEL_VERSIONS:
                    continue
                if data[:2] == b'TO':
                    self._ota_packet(OtaPkt._make(OTA_PKT.unpack(data)))
                    continue
                if data[:2] in (b'TI', b'TH'):
                    if data[:2] == b'TI':
                        self.last_info = Info._make(INFO_PKT.unpack(data))
                    else:
                        self.last_health = Health._make(HEALTH_PKT.unpack(data))
                    self.last_rx = time.monotonic()
                    self._load()
                    continue
                if data[:2] == b'TR':
                    rep = Report._make(REPORT_PKT.unpack(data))
                    if os.environ.get('LINK_DEBUG'):
                        log(f'  debug: report received, Pi ACK FIFO empty now: {self.r.is_fifo(True)}, '
                            f'want_awake {self.want_awake}, outstanding {self.outstanding and self.outstanding[0]}')
                    if self.last_report is None or rep.wake != self.last_report.wake:
                        if self.on_report:
                            self.on_report(rep)
                        elif not self.quiet:
                            log(report_text(rep) + (' - waking it' if self.want_awake else ''))
                    self.last_report = rep
                    self._load()
                    continue
                if data[:2] != b'TS':
                    continue
                out.append(self._handle(parse_tel(data)))
            if self.burst:                 # carrier detect (RPD, > -64 dBm) while the station bursts
                self.burst['rpd_n'] += 1
                self.burst['rpd_hi'] += self.r.rpd
            self._timers()
            if time.monotonic() >= end:
                return out
            if not self.ota:               # OTA: answer every request at once
                time.sleep(0.001)

    def _handle(self, t):
        now = time.monotonic()
        self.last_rx = now
        dup = t.seq == self.last_seq
        self.dups += dup
        self.last_seq = t.seq
        if self.last_tel is None or t.uptime < self.last_tel.uptime:
            fw = fw_flags_text(t.flags) if t.ver >= 4 else 'firmware v3 (no OTA)'
            log(f'station: uptime {t.uptime / 1000:.1f} s, last reset: {reset_text(t.reset)}, '
                f'Vdd {t.vdd} mV, {t.temp} C, on cfg {t.cfg}' + (f'  [{fw}]' if fw else ''))
        self.last_tel = t

        if self.outstanding and t.echo == self.outstanding[1].id:
            op, cfg, _ = self.outstanding
            self.outstanding = None
            self.r.flush_tx()
            if op in (5, 6, 7, 8, 10, 11):
                return t, dup          # info / confirm / clock / golden / test: nothing to switch
            if op == 4:
                self._ota_start(cfg.id)
                return t, dup
            if op == 3:
                count = self.outstanding_count
                self.burst = dict(id=cfg.id, echo_seq=t.seq, count=count, seqs=set(), rpd_n=0, rpd_hi=0, prev=self.cur,
                                  until=now + count * cfg.interval / 1000 + 1.0)
                self.cur = cfg
                self._apply()
                return t, dup
            if op == 2:
                log('station echoed REBOOT - expecting it on SAFE')
                self.cur = self.prev = SAFE
                self.safe_locked = False
                self._apply()
            elif self.follow:
                self.prev, self.cur = self.cur, cfg
                self.trial_until = now + cfg.trial_s() + 3
                self._apply()
                if not self.quiet:
                    log(f'switched to cfg {cfg.id}: {cfg} (trial)')
            else:
                log(f'station echoed cfg {cfg.id}; Pi deliberately NOT following')
            return t, dup
        if self.outstanding:
            self._load()               # the ACK payload went out with this packet: queue it again
        elif t.ver >= 4 and t.flags & F_FW_TRIAL and self.auto_confirm and not self.burst \
                and time.monotonic() - self.confirm_sent > 5:
            # unattended: whoever talks to the station confirms a freshly installed firmware,
            # since it evidently works (it reached us over the radio)
            self.confirm_sent = time.monotonic()
            self._queue(6, CMD.pack(b'C', 6, 0, 0, 0, 0, 0, 0, 0))
            log('station runs an unconfirmed new firmware - confirming it')
        elif t.ver >= 5 and t.flags & F_RTC_UNSET and self.auto_rtc and not self.burst \
                and time.monotonic() - self.rtc_sent > 10:
            self.rtc_sent = time.monotonic()
            self._queue(7, rtc_cmd(0))
            log('station clock not set - setting it')
        elif self.want_awake and not self.burst:
            self._load()

        if self.burst:
            if t.cfg == self.burst['id']:
                self.burst['rfsetup'] = t.rfsetup
                self.burst['seqs'].add(t.seq)
            return t, dup
        if t.flags & F_BURST:
            return t, dup              # straggler from a finished burst: not a config change

        if t.cfg == 0 and self.cur.id == 0:
            p = self.safe_prev
            if p is not None and t.sent > p.sent and t.sent - p.sent >= 3 and t.acked == p.acked \
                    and self.safe_locked:
                self.safe_locked = False      # our ACKs stopped reaching the station: step PA again
                log('SAFE: station gets no ACKs - stepping Pi PA again')
            elif t.acked >= 1 and not self.safe_locked and (p is None or t.acked > p.acked):
                self.safe_locked = True
                if not self.quiet:
                    log(f'SAFE: link up (station PA {pa_text(t.pa, t.lna)}, RF_SETUP 0x{t.rfsetup:02X}, Pi PA {pa_text(self.cur.pi_pa, self.pi_lna)})')
            self.safe_prev = t
        else:
            self.safe_prev = None
        if self.trial_until and t.cfg == self.cur.id and t.acked >= 1:
            self.trial_until = None
            if not self.quiet:
                log(f'cfg {self.cur.id} confirmed by the station')
        elif t.cfg != self.cur.id:
            c = self.known.get(t.cfg) or Cfg(t.ch, t.rate, t.pa, t.arc, 1000, self.cur.pi_pa, t.cfg, t.lna)
            why = 'reverted' if t.flags & F_REVERTED else 'safe mode' if t.flags & F_SAFE else 'other'
            log(f'station is on cfg {t.cfg} ({why}) - following it')
            if t.cfg == 0:
                c, self.safe_locked = replace(SAFE, pi_pa=self.cur.pi_pa), t.acked >= 1
            self.cur, self.trial_until = c, None
            self._apply()
        return t, dup

    def _timers(self):
        now = time.monotonic()
        if self.burst:
            if now > self.burst['until']:
                b, self.burst = self.burst, None
                lo = b['echo_seq'] + 1
                got = sum(1 for q in b['seqs'] if lo <= q < lo + b['count'])
                self.burst_result = dict(sent=b['count'], got=got, rpd=b['rpd_hi'] / max(1, b['rpd_n']),
                                         rfsetup=b.get('rfsetup'))
                self.cur = b['prev']
                self.last_rx = now
                self._apply()
            return
        if self.trial_until and now > self.trial_until:
            log(f'cfg {self.cur.id} trial FAILED - back to cfg {self.prev.id}')
            self.cur, self.trial_until, self.last_rx = self.prev, None, now
            self._apply()
        elif now - self.last_rx > self.cur.lost_s() + 5 and self.cur.id != 0:
            log(f'no packets for {now - self.last_rx:.0f} s - LOST, going to SAFE')
            self.cur = self.prev = SAFE
            self.safe_locked = False
            self.last_rx = now
            self._apply()
        elif self.cur.id == 0 and not self.safe_locked and not self.ota and now - self.last_step > 4.5:
            self.last_step = now
            self.safe_step += 1
            self.cur = replace(SAFE, pi_pa=3)   # always MAX: lower levels only lose ACKs (20 m, sleeping station)
            self._apply()

    def _queue(self, op, payload):
        """Fire-and-forget command (its id patched in); the echo just clears it."""
        self.next_id = self.next_id % 65535 + 1
        if op == 7:
            payload = rtc_cmd(self.next_id)                # fresh time at the last moment
        payload = payload[:2] + struct.pack('<H', self.next_id) + payload[4:]
        self.outstanding = (op, replace(self.cur, id=self.next_id), payload)
        self._load()

    # ---- commands ------------------------------------------------------------------
    def _send(self, op, cfg, timeout, count=0, raw=None):
        """raw(id) -> payload bytes, for commands that are not a config (OTA begin)."""
        self.next_id = self.next_id % 65535 + 1
        cfg = replace(cfg, id=self.next_id)
        if op in (1, 3):
            self.known[cfg.id] = cfg
        self.outstanding_count = count
        payload = raw(cfg.id) if raw else CMD.pack(b'C', op, cfg.id, cfg.ch, cfg.rate,
                                                   cfg.pa | (0 if cfg.lna else PA_NOLNA), cfg.arc, cfg.interval, count)
        self.outstanding = (op, cfg, payload)
        self._load()
        end = time.monotonic() + (timeout or max(15.0, 5 * self.cur.interval / 1000))
        while self.outstanding and time.monotonic() < end:
            self.poll(0.01)
        if self.outstanding:
            self.outstanding = None
            self.r.flush_tx()
            log(f'command {cfg.id} not echoed in time - cancelled')
            return None
        return cfg

    def change(self, cfg, follow=True, timeout=None):
        """Switch both ends to cfg. True when the station confirmed it."""
        self.follow = follow
        sent = self._send(1, cfg, timeout)
        if sent is None or not follow:
            return sent is not None
        while self.trial_until:
            self.poll(0.01)
        return self.cur.id == sent.id

    def uplink_burst(self, cfg, count):
        """Station sends `count` NO_ACK packets on cfg, then returns by itself.
        Returns dict(sent, got) or None if the command didn't get through."""
        base = self.cur
        self.burst_result = None
        if self._send(3, replace(cfg, arc=0, pi_pa=base.pi_pa), None, count) is None:
            return None
        while self.burst or self.burst_result is None:
            self.poll(0.005)
        t0 = time.monotonic()          # wait until the station is heard back on the base config
        while time.monotonic() - t0 < max(10, 3 * base.interval / 1000):
            if any(t.cfg == base.id for t, _ in self.poll(0.02)):
                break
        return self.burst_result

    def reboot(self):
        return self._send(2, SAFE, None) is not None

    # ---- OTA -------------------------------------------------------------------------
    def info(self, page=0, timeout=None):
        """Ask for an info packet: page 0 -> Info, page 1 -> Health (v5+). None if none came."""
        for attempt in range(3):
            self.last_info = self.last_health = None
            if self._send(5, replace(self.cur, ch=page), timeout) is None:
                continue
            t0 = time.monotonic()
            while time.monotonic() - t0 < max(6, 4 * self.cur.interval / 1000):
                self.poll(0.02)
                if page == 0 and self.last_info:
                    return self.last_info
                if page == 1 and self.last_health:
                    return self.last_health
                if page == 1 and self.last_info:
                    return None                            # older firmware: page 0 only
        return None

    def confirm(self):
        return self._send(6, self.cur, None) is not None

    def set_clock(self):
        return self._send(7, self.cur, None, raw=rtc_cmd) is not None

    def save_golden(self):
        return self._send(8, self.cur, None) is not None

    def sleep_cfg(self, every_s, idle_s):
        raw = lambda i: CMD.pack(b'C', 11, i, 0, 0, 0, 0, every_s, idle_s)
        return self._send(11, self.cur, None, raw=raw) is not None

    def hang(self):
        return self._send(10, self.cur, None) is not None

    def ota_send(self, image, build, gap_ms=3, trial_s=0):
        """Upload image; returns (final OTA state, refusal reason). State 2 = committed."""
        crc = zlib.crc32(image)
        self.ota_image = image
        self.ota_total = (len(image) + OTA_CHUNK - 1) // OTA_CHUNK
        raw = lambda i: OTA_BEGIN.pack(b'C', 4, i, len(image), crc, build, gap_ms, min(255, trial_s // 10))
        if self._send(4, self.cur, None, raw=raw) is None:
            return None, 0
        state, reason, self.ota = self.ota['state'], self.ota.get('reason', 0), None
        return state, reason

    def _chunk(self, idx):
        d = self.ota_image[idx * OTA_CHUNK:(idx + 1) * OTA_CHUNK].ljust(OTA_CHUNK, b'\xff')
        if self.test_corrupt == idx:               # TEST: chunk sent corrupted for a whole attempt
            d = bytes([d[0] ^ 0x5A]) + d[1:]
            log(f'  TEST: chunk {idx} sent corrupted')
        return b'D' + bytes([self.ota['session'] & 0xFF]) + struct.pack('<H', idx) + d

    def _ota_start(self, session):
        now = time.monotonic()
        self.ota = dict(session=session, state=1, start=now, last=now, have=0, sent=0, acked=0, seen=0,
                        last_print=now, first=None)
        self.r.flush_tx()
        self.r.write_ack_payload(1, self._chunk(0))   # the station's first request is chunk 0
        log(f'OTA session {session}: station erasing its staging sector...')
        while self.ota['state'] == 1 and time.monotonic() - self.ota['last'] < 25:
            self.poll(0.05)
            o = self.ota
            if self.test_stall is not None and o['have'] >= self.test_stall:
                self.test_stall = None             # TEST: the Pi goes deaf mid-transfer
                log(f'  TEST: Pi stops answering at {o["have"]} chunks for 25 s')
                self.r.listen = False
                time.sleep(25)
                self.r.listen = True
                o['state'] = 4
                break
            if time.monotonic() - o['last_print'] >= 2 and o['first']:
                o['last_print'] = time.monotonic()
                el = time.monotonic() - o['first']
                log(f'  {o["have"]}/{self.ota_total} chunks ({100 * o["have"] / self.ota_total:5.1f}%)  '
                    f'{o["have"] * OTA_CHUNK / max(el, 0.01) / 1024:.2f} KB/s  '
                    f'station packets ACKed {100 * o["acked"] / max(1, o["sent"]):.0f}%')
        o = self.ota
        if o['state'] == 1:
            o['state'] = 4
            log('OTA: station silent for 25 s - given up (it aborts by itself after 20 s)')
        else:
            el = time.monotonic() - (o['first'] or o['start'])
            log(f'OTA: station reports {OTA_STATES.get(o["state"], o["state"])} after {el:.1f} s '
                f'({o["have"]}/{self.ota_total} chunks, {o["sent"]} requests, {o["seen"]} heard here)')
        self.ota = None
        self.r.flush_tx()
        self.cur = self.prev = SAFE                       # either way the station ends on SAFE
        self.safe_locked = False
        self.trial_until = None
        self.last_tel = None
        self.last_rx = time.monotonic()
        self._apply()
        self.ota = o                                      # keep the result for ota_send()

    def _ota_packet(self, p):
        o = self.ota
        self.last_rx = time.monotonic()
        if not o or p.session != o['session']:
            return
        o['last'] = time.monotonic()
        o['first'] = o['first'] or o['last']
        o['seen'] += 1
        o.update(have=p.have, sent=p.sent, acked=p.acked)
        if p.state == 1:
            if p.want < self.ota_total:
                self.r.flush_tx()
                self.r.write_ack_payload(1, self._chunk(p.want))
        else:
            o['state'] = p.state
            if p.state == 6:
                o['reason'] = p.want

    def wait_contact(self, limit=90):
        t0 = time.monotonic()
        start = self.last_tel
        while time.monotonic() - t0 < limit:
            self.poll(0.05)
            if self.last_tel is not start and time.monotonic() - self.last_rx < 2 and \
                    (self.cur.id != 0 or self.safe_locked):
                return True
        return False

    # ---- measurement -------------------------------------------------------------------
    def measure(self, packets=300, seconds=None):
        """Collect telemetry on the current cfg; returns link statistics."""
        cfg = self.cur
        limit = seconds or packets * cfg.interval / 1000 * 4 + 20
        t0 = time.monotonic()
        rows, dups0 = [], self.dups
        while time.monotonic() - t0 < limit:
            for t, dup in self.poll(0.02):
                if t.cfg == cfg.id and not dup:
                    rows.append(t)
            if self.cur.id != cfg.id or (not seconds and len(rows) > packets):
                break
        return stats(rows, self.dups - dups0, time.monotonic() - t0)


def stats(rows, dups, elapsed):
    if len(rows) < 2:
        return dict(ok=False, got=len(rows), elapsed=elapsed)
    a, b = rows[0], rows[-1]
    span = b.seq - a.seq
    got = sum(1 for t in rows if a.seq <= t.seq < b.seq)
    dsent = (b.sent - a.sent) & 0xFFFF or span
    dacked = (b.acked - a.acked) & 0xFFFF
    datt = (b.attempts - a.attempts) & 0xFFFFFF
    return dict(ok=True, span=span, uplink=got / span, acked=dacked / dsent, tx_per_pkt=datt / dsent,
                dups=dups, elapsed=elapsed, rate_pps=got / elapsed, vdd=b.vdd, temp=b.temp)


def verdict(s):
    if not s.get('ok'):
        return 'NO LINK'
    if s['acked'] >= 0.999 and s['tx_per_pkt'] < 1.1:
        return 'excellent'
    if s['acked'] >= 0.99 and s['tx_per_pkt'] < 1.5:
        return 'good'
    if s['acked'] >= 0.95:
        return 'marginal'
    return 'poor'


def fmt(s):
    if not s.get('ok'):
        return f'{"-":>7} {"-":>7} {"-":>6} {"-":>5}  NO LINK'
    return (f'{100 * s["uplink"]:6.1f}% {100 * s["acked"]:6.1f}% {s["tx_per_pkt"]:6.2f} {s["dups"]:5d}  '
            f'{verdict(s)}')


HEAD = f'{"uplink":>7} {"ACKed":>7} {"tx/pkt":>6} {"dups":>5}  verdict'


def save_csv(name, rows):
    if not rows:
        return
    os.makedirs(RESULTS, exist_ok=True)
    path = os.path.join(RESULTS, f'{name}_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv')
    with open(path, 'w', newline='') as f:
        fields = list(dict.fromkeys(k for r in rows for k in r))
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print(f'saved {path}')


def cfg_from(a, **over):
    c = Cfg(a.ch, RATE_NAMES.index(a.rate), PA_NAMES.index(a.pa), a.arc, a.interval,
            PA_NAMES.index(a.pi_pa or a.pa), lna=not a.no_lna)
    return replace(c, **over)


def connect(link, forever=False, limit=None):
    log(f'listening on SAFE ({SAFE}) for the station...')
    waited = 0
    while not link.wait_contact(30):
        waited += 30
        if limit is not None and waited >= limit:
            sys.exit(f'no contact within {waited} s')
        if not forever and waited >= 90:
            sys.exit('no contact within 90 s - is the station powered? (it returns to SAFE after 30 s alone)')
        heard = 'packets heard but no working ACK yet' if link.last_tel else 'nothing heard'
        log(f'still waiting ({waited} s): {heard}')


def go_home(link):
    """Send the station back to SAFE (by rebooting it: SAFE then finds a working PA by itself),
    so the next run connects at once. If this fails it returns to SAFE alone after 30 s."""
    if link.cur.id != 0:
        link.reboot()


# ---- sub-commands --------------------------------------------------------------------------
def cmd_monitor(link, a, change_first=False):
    connect(link, forever=True)
    if change_first:
        target = cfg_from(a)
        log(f'switching to {target}')
        if not link.change(target):
            log('switch failed - staying on the previous config')
    log('monitoring (Ctrl-C to stop); one line per packet, or per second if faster')
    last_print, rows, d0 = 0, [], link.dups
    while True:
        for t, dup in link.poll(0.05):
            if dup:
                continue
            rows.append(t)
            now = time.monotonic()
            if now - last_print >= 1:
                last_print = now
                s = stats(rows[-200:], link.dups - d0, 1)
                q = f'last {len(rows[-200:])}: up {100 * s["uplink"]:.0f}% ack {100 * s["acked"]:.0f}% ' \
                    f'tx/pkt {s["tx_per_pkt"]:.2f}' if s['ok'] else ''
                print(f'  seq {t.seq:7d} cfg {t.cfg:5d} flags {t.flags} ch {t.ch} {RATE_NAMES[t.rate]} '
                      f'PA {pa_text(t.pa, t.lna)} RF_SETUP 0x{t.rfsetup:02X}  sent/acked {t.sent}/{t.acked}  Vdd {t.vdd} mV {t.temp} C  {q}',
                      flush=True)


def cmd_sweep(link, a):
    connect(link)
    rates = [RATE_NAMES.index(x) for x in a.rates.split(',')]
    out = []
    print(f'\n{"rate":>5} {"st PA":>11} {"Pi PA":>11} {HEAD}')
    for rate in rates:
        for pa in (3, 2, 1, 0):
            cfg = Cfg(a.ch, rate, pa, a.arc, a.interval, pa if a.pi_pa is None else PA_NAMES.index(a.pi_pa),
                      lna=not a.no_lna)
            ok = link.change(cfg)
            s = link.measure(a.packets) if ok else dict(ok=False)
            print(f'{RATE_NAMES[rate]:>5} {pa_text(pa, cfg.lna):>11} {pa_text(cfg.pi_pa, link.pi_lna):>11} '
                  f'{fmt(s)}', flush=True)
            out.append(dict(rate=RATE_NAMES[rate], station_pa=pa_text(pa, cfg.lna),
                            pi_pa=pa_text(cfg.pi_pa, link.pi_lna),
                            ch=a.ch, interval=a.interval, verdict=verdict(s), **s))
            if not ok or not s['ok']:
                link.wait_contact()      # too weak OR overloaded (boards close): keep testing other levels
    go_home(link)
    save_csv('sweep', out)


def cmd_channels(link, a):
    connect(link)
    out = []
    chans = range(a.first, a.last + 1, a.step)
    print(f'\n{"ch":>4} {"MHz":>5} {HEAD}')
    for ch in chans:
        ok = link.change(cfg_from(a, ch=ch))
        s = link.measure(a.packets) if ok else dict(ok=False)
        print(f'{ch:4d} {2400 + ch:5d} {fmt(s)}', flush=True)
        out.append(dict(ch=ch, rate=a.rate, station_pa=a.pa, pi_pa=a.pi_pa or a.pa, verdict=verdict(s), **s))
        if not ok or not s['ok']:
            link.wait_contact()
    go_home(link)
    save_csv('channels', out)


def cmd_soak(link, a):
    connect(link)
    target = cfg_from(a)
    if not link.change(target):
        sys.exit('could not switch to the soak config')
    log(f'soak {a.minutes} min on {target}')
    print(f'{"time":>8} {HEAD}  Vdd/temp')
    out, t_end = [], time.monotonic() + a.minutes * 60
    try:
        while time.monotonic() < t_end:
            if link.cur.id != target.id:           # fell back: try to get back to the soak config
                link.wait_contact()
                link.change(target)
            s = link.measure(seconds=min(60, t_end - time.monotonic()))
            extra = f'  {s["vdd"]} mV {s["temp"]} C' if s['ok'] else ''
            print(f'{datetime.datetime.now():%H:%M:%S} {fmt(s)}{extra}', flush=True)
            out.append(dict(time=f'{datetime.datetime.now():%H:%M:%S}', cfg=str(target), verdict=verdict(s), **s))
    except KeyboardInterrupt:
        pass
    good = [r for r in out if r['ok']]
    if good:
        span = sum(r['span'] for r in good)
        print(f'\noverall: {len(good)}/{len(out)} minutes with link, uplink '
              f'{100 * sum(r["uplink"] * r["span"] for r in good) / span:.2f}%, ACKed '
              f'{100 * sum(r["acked"] * r["span"] for r in good) / span:.2f}%, worst minute ACKed '
              f'{100 * min(r["acked"] for r in good):.1f}%')
    go_home(link)
    save_csv('soak', out)


def cmd_uplink(link, a):
    """Transmit-only test: what a sensor that never listens would get through."""
    connect(link)
    log(f'base link: {link.cur} (commands + results go over this)')
    rates = [RATE_NAMES.index(x) for x in a.rates.split(',')]
    pas = [PA_NAMES.index(x) for x in a.pas.split(',')]
    chans = [int(x) for x in str(a.chs or a.ch).split(',')]
    offsets = [int(x) for x in str(a.offsets).split(',')]
    lnas = [{'on': True, 'off': False}[x] for x in a.lna.split(',')]
    out = []
    print(f'\n{"ch":>4} {"off":>4} {"rate":>5} {"PA":>11} {"dBm":>4}  {"got":>9} {"raw":>7}  {"x2 est":>7} {"x3 est":>7} {"RPD":>6}  RF_SETUP')
    for ch in chans:
        for rate in rates:
            for pa in pas:
             for lna in lnas:
              for off in offsets:
                link.rx_offset = off
                r = link.uplink_burst(Cfg(ch, rate, pa, 0, a.interval, lna=lna), a.count)
                link.rx_offset = 0
                if r is None:
                    print(f'{ch:4d} {off:+4d} {RATE_NAMES[rate]:>5} {pa_text(pa, lna):>11} {PA_DBM[pa]:4d}  command lost '
                          f'(base link weak?)', flush=True)
                    link.wait_contact()
                    continue
                p = r['got'] / r['sent']
                rfs = '-' if r['rfsetup'] is None else f'0x{r["rfsetup"]:02X}'
                print(f'{ch:4d} {off:+4d} {RATE_NAMES[rate]:>5} {pa_text(pa, lna):>11} {PA_DBM[pa]:4d}  '
                      f'{r["got"]:4d}/{r["sent"]:<4d} {100 * p:6.1f}%  {100 * (1 - (1 - p) ** 2):6.1f}% '
                      f'{100 * (1 - (1 - p) ** 3):6.1f}% {100 * r["rpd"]:5.1f}%  {rfs}', flush=True)
                out.append(dict(ch=ch, rx_off=off, rate=RATE_NAMES[rate], pa=PA_NAMES[pa], lna=lna, rf_setup=r['rfsetup'], dbm=PA_DBM[pa],
                                interval=a.interval, sent=r['sent'], got=r['got'], raw=p, rpd=r['rpd']))
    print('(x2/x3 est = delivery if each reading is sent 2/3 times, assuming independent losses)')
    save_csv('uplink', out)


def print_info(i):
    bits = i.stage_bits
    stage = 'empty' if not i.stage_ok else (
        f'{i.stage_size} bytes, build {build_text(i.stage_build)}: '
        + (', '.join(n for b, n in ((1, 'installed'), (2, 'confirmed'), (4, 'ROLLED BACK / rejected')) if bits & b)
           or 'complete, waiting for the bootloader')
        + f', trial boots used {bits >> 4}')
    print(f'  firmware build   {build_text(i.fw_build)}')
    print(f'  bootloader       ' + (f'v{i.boot_ver}' if i.boot_ver else 'NONE - OTA impossible, flash over DFU'))
    print(f'  flash            {i.flash_kb} KB, max OTA image {i.max_image} bytes')
    print(f'  staging          {stage}')
    if fw_flags_text(i.flags):
        print(f'  state            {fw_flags_text(i.flags)}')


def print_health(h):
    rtc = 'not running' if not h.rtc_state & 1 else 'NOT SET' if not h.rtc_state & 2 else \
        f'{datetime.datetime.fromtimestamp(h.rtc):%Y-%m-%d %H:%M:%S} (off by {h.rtc + 0.5 - time.time():+.1f} s)'
    xf = int.from_bytes(h.xflash, 'big')
    print(f'  RTC              {rtc}')
    print(f'  supply           Vdd {h.vdd} mV, RTC cell (VBAT) {h.vbat} mV')
    print(f'  external flash   JEDEC {xf:06X}' + (' (W25Q16)' if xf == 0xEF4015 else ' - NOT the W25Q16!'))
    print(f'  backup / golden  backup {"ok" if h.backup_ok else "none"}, golden '
          + (f'build {build_text(h.golden)}' if h.golden > 1 else 'saved (unstamped)' if h.golden else 'none yet'))
    print(f'  fallback         {FALLBACKS.get(h.fallback, h.fallback)}, early watchdog resets in a row {h.crashes}')
    ev = EVENTS.get(h.event, h.event)
    print(f'  last event       {ev}' + (f', build {build_text(h.event_build)}' if h.event in (1, 2, 3) else
                                      f' (v{h.event_build})' if h.event == 7 else '') + f'; {h.boots} boots counted')


def cmd_info(link, a):
    connect(link)
    i = link.info(0)
    if i is None:
        sys.exit('no info packet (station firmware older than v4?)')
    print_info(i)
    h = link.info(1)
    if h:
        print_health(h)


def cmd_confirm(link, a):
    connect(link)
    if link.last_tel.ver < 4 or not link.last_tel.flags & F_FW_TRIAL:
        log('station is not running an unconfirmed firmware - nothing to confirm')
        return
    log('confirm ' + ('sent' if link.confirm() else 'NOT echoed'))
    link.poll(3)
    log('state: ' + (fw_flags_text(link.last_tel.flags) or 'confirmed'))


def cmd_settime(link, a):
    connect(link)
    log('clock ' + ('set' if link.set_clock() else 'NOT echoed'))
    link.poll(2)
    h = link.info(1)
    if h:
        print_health(h)


def cmd_golden(link, a):
    connect(link)
    log('save golden ' + ('requested' if link.save_golden() else 'NOT echoed'))
    link.poll(5)                                   # the copy takes ~2 s
    h = link.info(1)
    if h:
        print_health(h)


def cmd_sleep(link, a):
    """Low-power mode: report every --every s (0 = never sleep), stay awake --idle s after
    the last command."""
    connect(link)
    every = SLEEP_NEVER if a.every == 0 else a.every
    log(('sleep: never (probe mode)' if every == SLEEP_NEVER else f'sleep: report every {every} s, '
         f'awake {a.idle} s after the last command') + (' - set' if link.sleep_cfg(every, a.idle) else ' - NOT echoed'))


def cmd_reports(link, a):
    """Listen to the sensor reports without waking the station."""
    link.want_awake = False
    link._apply()
    log(f'listening for sensor reports on SAFE for {a.minutes:g} min (the station is not woken)')
    end = time.monotonic() + a.minutes * 60
    while time.monotonic() < end:
        link.poll(0.5)


def cmd_hang(link, a):
    """TEST: the station stops feeding its watchdog -> crash-loop handling."""
    connect(link)
    log('hang ' + ('requested: the station resets in ~4 s' if link.hang() else 'NOT echoed'))
    link.wait_contact(30)
    h = link.info(1)
    if h:
        print_health(h)


def load_image(path):
    image = open(path, 'rb').read()
    sp, rv = struct.unpack_from('<II', image)
    if not (0x20000000 <= sp <= 0x20020000 and APP_ADDR < rv < APP_ADDR + OTA_MAX_IMAGE):
        sys.exit(f'{path}: vectors SP {sp:#x} / reset {rv:#x} are not for {APP_ADDR:#x} - '
                 f'build it with station/build.sh (flash offset 0x10000)')
    if len(image) > OTA_MAX_IMAGE:
        sys.exit(f'{path}: {len(image)} bytes > OTA limit {OTA_MAX_IMAGE}')
    i = image.find(b'FWBUILD!')
    if i < 0:
        sys.exit(f'{path}: no FWBUILD! marker - not a v4+ station firmware')
    return image, struct.unpack_from('<I', image, i + 8)[0]


OTA_CFG = Cfg(80, 0, 2, 15, 1000, 3, lna=False)     # 250k, station HIGH-nolna, Pi MAX: best at 20 m


def cmd_ota(link, a):
    """Unattended update: keeps trying (resuming) until the new build runs confirmed,
    or the deadline passes."""
    if not a.file:
        sys.exit('usage: link.py ota FIRMWARE.bin')
    image, build = load_image(a.file)
    link.auto_confirm = not a.no_confirm
    link.test_corrupt, link.test_stall = a.test_corrupt, a.test_stall
    log(f'{a.file}: {len(image)} bytes, {(len(image) + OTA_CHUNK - 1) // OTA_CHUNK} chunks, '
        f'build {build_text(build)}, CRC32 {zlib.crc32(image):08x}')
    deadline = time.monotonic() + a.deadline * 60
    left = lambda: deadline - time.monotonic()
    tries = 0
    while True:
        if left() <= 0:
            sys.exit(f'OTA: deadline ({a.deadline:g} min) passed after {tries} attempts - the station keeps '
                     f'its current firmware')
        connect(link, forever=True, limit=left())
        t = link.last_tel
        if t.ver < 4 or t.flags & F_NO_OTA:
            sys.exit('station firmware has no OTA support or no bootloader/external flash: flash it over DFU')
        info = link.info(0)
        if info is None:
            log('no info packet - retrying')
            continue
        if info.fw_build == build:
            if a.force and tries == 0:
                log('the station already runs this build - sending it anyway (--force)')
            else:
                break                               # done (after a reboot, or it already had it)
        if t.flags & F_FW_TRIAL:
            log('station runs an unconfirmed firmware: waiting for it to be confirmed first')
            link.poll(6)
            continue
        tries += 1
        log(f'--- attempt {tries}: station runs build {build_text(info.fw_build)}, bootloader v{info.boot_ver}')
        if not a.stay and link.cur.id == 0:
            target = replace(OTA_CFG, interval=1000)
            if a.rate != '250k' or a.pa != 'max' or a.pi_pa:
                target = cfg_from(a)
            log(f'switching to {target} for the upload')
            if not link.change(target):
                log('switch failed - uploading on the current link')
        log(f'uploading on {link.cur}')
        state, reason = link.ota_send(image, build, a.gap, a.trial)
        link.test_corrupt = None
        if state == 6:
            log(f'station refused: {REFUSALS.get(reason, reason)}')
            if reason in (2, 3):
                sys.exit('cannot update this station over the air')
            link.poll(30 if reason in (1, 8) else 6)
            continue
        if state == 5:
            sys.exit('image rejected: bad vectors (not built for 0x08010000?)')
        if state != 2:
            log(f'upload ended: {OTA_STATES.get(state, state or "command lost")} - retrying'
                + (' (the station resumes where it stopped)' if state in (4, None) else ''))
            continue

        log('station rebooting: the bootloader re-checks, backs up and installs...')
        t0 = time.monotonic()
        back = False
        while left() > 0 and time.monotonic() - t0 < 180:
            if link.wait_contact(min(60, left())) and link.last_tel.uptime < (time.monotonic() - t0) * 1000 + 5000:
                back = True
                break
        if not back:
            log('station not heard after the reboot - retrying contact')
            continue
        log(f'station back after {time.monotonic() - t0:.0f} s')
        info = link.info(0)
        if info and info.fw_build != build:
            h = link.info(1)
            ev = EVENTS.get(h.event, h.event) if h else 'unknown'
            log(f'the station does NOT run the new build (bootloader: {ev}) - retrying')
            if h and h.event == 3:
                sys.exit('the new firmware was rolled back: it did not get confirmed - check it on the bench')
            continue
    # the new build runs
    if a.no_confirm:
        log('NOT confirming (--no-confirm): it resets every trial period and rolls back after 3 boots')
        return
    t0 = time.monotonic()
    while link.last_tel.flags & F_FW_TRIAL and time.monotonic() - t0 < 60:
        link.poll(0.5)                              # auto-confirm does the work
    if link.last_tel.flags & F_FW_TRIAL:
        sys.exit('could not confirm - it rolls back by itself unless confirmed (`link.py confirm`)')
    i, h = link.info(0), link.info(1)
    if i:
        print_info(i)
    if h:
        print_health(h)
    log(f'UPDATE DONE: build {build_text(build)} runs confirmed ({tries} upload attempt(s))')
    go_home(link)


def cmd_selftest(link, a):
    results = []

    def check(name, cond):
        results.append((name, cond))
        log(f'{"PASS" if cond else "FAIL"}: {name}')

    connect(link)
    check('contact on SAFE', link.cur.id == 0 or link.last_tel is not None)

    A = Cfg(90, 1, 1, 15, 200, 1)
    check(f'switch to A ({A})', link.change(A))
    s = link.measure(50)
    check('traffic on A', s.get('ok') and s['acked'] > 0.9)
    a_id = link.cur.id

    log('station-only switch: Pi will NOT follow, the station must revert by itself')
    link.change(Cfg(80, 2, 1, 15, 200, 1), follow=False)
    t0 = time.monotonic()
    reverted = False
    while time.monotonic() - t0 < 20:
        for t, _ in link.poll(0.05):
            if t.cfg == a_id and t.flags & F_REVERTED:
                reverted = True
        if reverted:
            break
    check(f'station reverted to A after {time.monotonic() - t0:.1f} s (trial limit 8 s)', reverted)

    log('Pi goes silent: the station must give up after 30 s and return to SAFE')
    link.r.listen = False
    link.r.power = False
    time.sleep(33)
    link.r.power = True
    link.cur = link.prev = SAFE
    link.trial_until = None
    link.safe_locked = False
    link._apply()
    t0 = time.monotonic()
    ok = False
    while time.monotonic() - t0 < 15 and not ok:
        for t, _ in link.poll(0.05):
            ok = ok or (t.cfg == 0 and bool(t.flags & F_SAFE))
    check('station found again on SAFE', ok)

    up0 = link.last_tel.uptime if link.last_tel else 0
    check('reboot command echoed', link.reboot())
    ok = link.wait_contact(20) and link.last_tel.uptime < up0 and link.last_tel.reset & 8
    check('station rebooted (software reset) and is back on SAFE', bool(ok))
    print('\nselftest:', 'ALL PASSED' if all(c for _, c in results) else 'FAILURES - do not deploy yet')


def take_radio():
    """The radio is shared with the bridge (rust/): ask it to step aside, then hold the lock until exit."""
    import fcntl
    here = os.path.dirname(os.path.abspath(__file__))
    req = os.path.join(here, 'radio.request')
    open(req, 'w').close()
    lockf = open(os.path.join(here, 'radio.lock'), 'w')
    try:
        t0 = time.monotonic()
        while True:
            try:
                fcntl.flock(lockf, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() - t0 > 10:
                    sys.exit('the radio is busy (another link.py?)')
                time.sleep(0.1)
    finally:
        os.remove(req)
    globals()['_radio_lock'] = lockf                 # released when the process exits


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('command', choices=['monitor', 'set', 'sweep', 'channels', 'soak', 'uplink', 'selftest',
                                        'reboot', 'info', 'confirm', 'ota', 'settime', 'golden', 'hang',
                                        'sleep', 'reports'])
    p.add_argument('file', nargs='?', help='ota: firmware .bin built by station/build.sh')
    p.add_argument('--ch', type=int, default=80)
    p.add_argument('--rate', default='250k', choices=RATE_NAMES)
    p.add_argument('--pa', default='max', choices=PA_NAMES, help='station PA')
    p.add_argument('--pi-pa', default=None, choices=PA_NAMES, help='Pi PA (default: same as station)')
    p.add_argument('--arc', type=int, default=15, help='retries 0-15')
    p.add_argument('--interval', type=int, default=None, help='ms between station packets')
    p.add_argument('--packets', type=int, default=300, help='packets per test point')
    p.add_argument('--rates', default='250k,1M,2M', help='sweep: rates to test')
    p.add_argument('--first', type=int, default=0)
    p.add_argument('--last', type=int, default=ISM_MAX_CH)
    p.add_argument('--step', type=int, default=5)
    p.add_argument('--minutes', type=float, default=30)
    p.add_argument('--pas', default='max,high,low,min', help='uplink: station PA levels')
    p.add_argument('--chs', default=None, help='uplink: comma-separated channels (default --ch)')
    p.add_argument('--count', type=int, default=200, help='uplink: packets per burst')
    p.add_argument('--lna', default='on', help="uplink: station RF_SETUP bit 0, e.g. on,off")
    p.add_argument('--pi-no-lna', action='store_true', help='clear the Pi radio RF_SETUP bit 0 too')
    p.add_argument('--no-lna', action='store_true', help='set/sweep/channels: clear station RF_SETUP bit 0')
    p.add_argument('--offsets', default='0', help='uplink: Pi RX channel offsets, e.g. -2,-1,0,1,2')
    p.add_argument('--stay', action='store_true', help='ota: upload on SAFE instead of switching to the best '
                                                       'link (250k, station HIGH-nolna, Pi MAX)')
    p.add_argument('--deadline', type=float, default=60, help='ota: minutes to keep trying')
    p.add_argument('--trial', type=int, default=0, help='ota: seconds the new firmware has to get confirmed '
                                                        '(default 300; short values for rollback tests)')
    p.add_argument('--test-corrupt', type=int, default=None, help='ota TEST: send chunk N corrupted once')
    p.add_argument('--test-stall', type=int, default=None, help='ota TEST: Pi goes deaf for 25 s at N chunks')
    p.add_argument('--gap', type=int, default=3, help='ota: ms between station requests')
    p.add_argument('--no-confirm', action='store_true', help='ota: leave the new firmware unconfirmed '
                                                             '(tests the automatic rollback)')
    p.add_argument('--every', type=int, default=60, help='sleep: seconds between reports (0 = never sleep)')
    p.add_argument('--idle', type=int, default=60, help='sleep: seconds awake after the last command (10-255)')
    p.add_argument('--force', action='store_true', help='ota: send even if the station runs that build')
    a = p.parse_args()
    if a.interval is None:
        a.interval = {'sweep': 20, 'channels': 20, 'soak': 100, 'uplink': 10}.get(a.command, 1000)
    bad = [c for c in [a.ch, a.last] + [int(x) for x in str(a.chs or a.ch).split(',')] if c > ISM_MAX_CH]
    if bad:
        sys.exit(f'channel {max(bad)} = {2400 + max(bad)} MHz is outside the 2.4 GHz ISM band (max {ISM_MAX_CH})')
    take_radio()
    link = Link()
    link.pi_lna = not a.pi_no_lna
    link._apply()
    if a.pi_no_lna:
        log('Pi radio: RF_SETUP bit 0 OFF')
    try:
        if a.command == 'reboot':
            connect(link)
            log('reboot ' + ('sent' if link.reboot() else 'NOT confirmed'))
            link.wait_contact(20)
        elif a.command in ('monitor', 'set'):
            cmd_monitor(link, a, change_first=a.command == 'set')
        else:
            globals()['cmd_' + a.command](link, a)
    except KeyboardInterrupt:
        print()
    finally:
        link.close()


if __name__ == '__main__':
    main()
