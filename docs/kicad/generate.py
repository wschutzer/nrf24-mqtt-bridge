#!/usr/bin/env python3
"""Generate the KiCad 9 schematics of the Pi HAT and the Blue Pill station.

    python3 docs/kicad/generate.py        # writes the projects, runs ERC, checks every net,
                                          # exports docs/pi-hat-schematic.pdf, docs/station-schematic.pdf

Writes:
  docs/kicad/nrf24-bridge.kicad_sym         project symbols (Blue Pill, modules, charger, Pi header, socket)
  docs/kicad/pi-hat/pi-hat.kicad_{pro,sch}
  docs/kicad/station/station.kicad_{pro,sch}

The schematics open and edit normally in KiCad. This script is how they were made and checked;
if you edit them in KiCad instead, don't rerun it (it overwrites them).
"""
import json
import os
import re
import subprocess
import sys
import uuid as _uuid

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.dirname(HERE)
KLIB = '/usr/share/kicad/symbols'
G = 1.27
DATE = '2026-12-20'
AUTHOR = 'Waldeck Schutzer'
LICENCE = 'Licence: CERN-OHL-S-2.0. Source: github.com/wschutzer/nrf24-mqtt-bridge'


def uid():
    return str(_uuid.uuid4())


def q(s):
    return '"' + s.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n') + '"'


def fx(v):
    return f'{round(v, 4):g}'


FONT = '(effects (font (size 1.27 1.27)))'
HIDE = '(effects (font (size 1.27 1.27)) (hide yes))'


# ---- library symbols ------------------------------------------------------------------------
def block(text, start):
    i = text.index(start)
    d = 0
    for j in range(i, len(text)):
        if text[j] == '(':
            d += 1
        elif text[j] == ')':
            d -= 1
            if d == 0:
                return text[i:j + 1]
    raise ValueError(start)


def lib_symbol(lib, name):
    """A library symbol, flattened (no `extends`) and renamed to lib:name, as text."""
    text = open(f'{KLIB}/{lib}.kicad_sym').read()
    b = block(text, f'\n\t(symbol {q(name)}')
    m = re.search(r'\(extends "([^"]+)"\)', b)
    if m:
        parent = m.group(1)
        pb = block(text, f'\n\t(symbol {q(parent)}')
        for prop in re.findall(r'\(property "([^"]+)"', b):
            child = block(b, f'(property {q(prop)}')
            try:
                pb = pb.replace(block(pb, f'(property {q(prop)}'), child)
            except ValueError:
                pb = pb.replace('(property "Reference"', child + '\n(property "Reference"', 1)
        b = pb.replace(f'(symbol {q(parent)}', f'(symbol {q(name)}', 1).replace(f'"{parent}_', f'"{name}_')
    return b.replace(f'(symbol {q(name)}', f'(symbol {q(lib + ":" + name)}', 1)


def pins_of(symtext):
    """{number: (x, y, angle, name)} in symbol coordinates (y up)."""
    out = {}
    for m in re.finditer(r'\(pin \w+ \w+\s*\(at ([-\d.]+) ([-\d.]+) (\d+)\)[\s\S]*?\(name "([^"]*)"[\s\S]*?'
                         r'\(number "([^"]*)"', symtext):
        x, y, a, name, num = m.groups()
        out[num] = (float(x), float(y), int(a), name)
    return out


def module_symbol(name, left, right, width, desc, ref='U', top=(), bottom=(), tb_pitch=2.54):
    """A box symbol. left/right: [(number, name, type)] top to bottom; None = gap."""
    rows = max(len(left), len(right))
    h = (rows + 1) * 2.54
    w2 = width / 2
    y0 = h / 2
    pins = []
    for side, lst in (('l', left), ('r', right)):
        for i, p in enumerate(lst):
            if p is None:
                continue
            num, pname, typ = p
            y = y0 - 2.54 * (i + 1)
            x, a = (-(w2 + 2.54), 0) if side == 'l' else (w2 + 2.54, 180)
            pins.append(f'(pin {typ} line (at {fx(x)} {fx(y)} {a}) (length 2.54) (name {q(pname)} {FONT}) '
                        f'(number {q(num)} {FONT}))')
    for side, lst in (('t', top), ('b', bottom)):
        n = len(lst)
        for i, (num, pname, typ) in enumerate(lst):
            x = (i - (n - 1) / 2) * tb_pitch
            y, a = (y0 + 2.54, 270) if side == 't' else (-y0 - 2.54, 90)
            pins.append(f'(pin {typ} line (at {fx(x)} {fx(y)} {a}) (length 2.54) (name {q(pname)} {FONT}) '
                        f'(number {q(num)} {FONT}))')
    return (f'(symbol {q(name)} (pin_names (offset 1.016)) (exclude_from_sim no) (in_bom yes) (on_board yes)\n'
            f'  (property "Reference" {q(ref)} (at 0 {fx(y0 + 1.27)} 0) {FONT})\n'
            f'  (property "Value" {q(name)} (at 0 {fx(-y0 - 1.27)} 0) {FONT})\n'
            f'  (property "Footprint" "" (at 0 0 0) {HIDE})\n'
            f'  (property "Datasheet" "" (at 0 0 0) {HIDE})\n'
            f'  (property "Description" {q(desc)} (at 0 0 0) {HIDE})\n'
            f'  (symbol {q(name + "_0_1")} (rectangle (start {fx(-w2)} {fx(y0)}) (end {fx(w2)} {fx(-y0)}) '
            f'(stroke (width 0.254) (type default)) (fill (type background))))\n'
            f'  (symbol {q(name + "_1_1")}\n    ' + '\n    '.join(pins) + ')\n'
            f'  (embedded_fonts no))')


PI_PINS = {1: '3V3', 2: '5V', 3: 'GPIO2/SDA', 4: '5V', 5: 'GPIO3/SCL', 6: 'GND', 7: 'GPIO4', 8: 'GPIO14/TXD',
           9: 'GND', 10: 'GPIO15/RXD', 11: 'GPIO17', 12: 'GPIO18', 13: 'GPIO27', 14: 'GND', 15: 'GPIO22',
           16: 'GPIO23', 17: '3V3', 18: 'GPIO24', 19: 'GPIO10/MOSI', 20: 'GND', 21: 'GPIO9/MISO', 22: 'GPIO25',
           23: 'GPIO11/SCLK', 24: 'GPIO8/CE0', 25: 'GND', 26: 'GPIO7/CE1', 27: 'ID_SD', 28: 'ID_SC', 29: 'GPIO5',
           30: 'GND', 31: 'GPIO6', 32: 'GPIO12', 33: 'GPIO13', 34: 'GND', 35: 'GPIO19', 36: 'GPIO16',
           37: 'GPIO26', 38: 'GPIO20', 39: 'GND', 40: 'GPIO21'}
# Blue Pill headers as printed on the board: left = the row with A0..A7, right = the row with A8..
BP_LEFT = ['VB', 'C13', 'C14', 'C15', 'A0', 'A1', 'A2', 'A3', 'A4', 'A5', 'A6', 'A7', 'B0', 'B1', 'B10', 'B11',
           'R', '3.3', 'G', 'G']
BP_RIGHT = ['B12', 'B13', 'B14', 'B15', 'A8', 'A9', 'A10', 'A11', 'A12', 'A15', 'B3', 'B4', 'B5', 'B6', 'B7',
            'B8', 'B9', '5V', 'G', '3.3']

CUSTOM = {
    'RPi_GPIO_Header': module_symbol(
        'RPi_GPIO_Header',
        [(str(n), PI_PINS[n], 'passive') for n in range(1, 41, 2)],
        [(str(n), PI_PINS[n], 'passive') for n in range(2, 41, 2)], 40.64,
        'Raspberry Pi 40-pin GPIO header (HAT side), pins in physical order', 'J'),
    'nRF24L01_Socket': module_symbol(
        'nRF24L01_Socket', [('1', 'GND', 'passive'), ('3', 'CE', 'passive'), ('5', 'SCK', 'passive'),
                            ('7', 'MISO', 'passive')],
        [('2', 'VCC', 'passive'), ('4', 'CSN', 'passive'), ('6', 'MOSI', 'passive'), ('8', 'IRQ', 'passive')],
        15.24, '2x4 2.54 mm socket for an nRF24L01 module, pins in physical order (pin 1 square)', 'J'),
    'BluePill': module_symbol(
        'BluePill', [(str(i + 1), n, 'passive') for i, n in enumerate(BP_LEFT)],
        [(str(i + 21), n, 'passive') for i, n in enumerate(BP_RIGHT)], 15.24,
        'Blue Pill STM32F103C8 board (pins as printed); on-board XC6204 3.3 V regulator from 5V', 'U'),
    'BME280_Module': module_symbol(
        'BME280_Module', [None, ('3', 'SCL', 'passive'), ('4', 'SDA', 'passive'), None], [], 12.7,
        '4-pin BME280 I2C module with pull-ups (address 0x76)', 'U',
        top=[('1', 'VCC', 'passive')], bottom=[('2', 'GND', 'passive')]),
    'GY-302_BH1750': module_symbol(
        'GY-302_BH1750', [None, ('3', 'SCL', 'passive'), ('4', 'SDA', 'passive'), ('5', 'ADDR', 'passive'), None], [],
        12.7,
        'GY-302 BH1750 light sensor module (0x23 with ADDR low/open, 0x5C high)', 'U',
        top=[('1', 'VCC', 'passive')], bottom=[('2', 'GND', 'passive')]),
    'MPPT_Charger': module_symbol(
        'MPPT_Charger', [('1', 'PV+', 'passive'), None, ('3', 'B+', 'passive'), None],
        [('5', 'LOAD+', 'passive')], 25.4,
        'MPPT solar charger module for one Li-ion cell, with load output', 'U',
        bottom=[('2', 'PV-', 'passive'), ('4', 'B-', 'passive'), ('6', 'LOAD-', 'passive')], tb_pitch=7.62),
}


# ---- schematic builder ------------------------------------------------------------------------
class Sch:
    OUT = {0: (-1, 0), 180: (1, 0), 90: (0, 1), 270: (0, -1)}   # pin angle -> outward direction (sheet)

    def __init__(self, project, title, comments):
        self.project, self.root = project, uid()
        self.title, self.comments = title, comments
        self.libs, self.items, self.pwr = {}, [], 0
        self.used = set()

    def lib(self, lib_id):
        if lib_id not in self.libs:
            lib, name = lib_id.split(':')
            if lib == 'nrf24':
                self.libs[lib_id] = CUSTOM[name].replace(f'(symbol {q(name)}', f'(symbol {q(lib_id)}', 1)
            else:
                self.libs[lib_id] = lib_symbol(lib, name)
        return pins_of(self.libs[lib_id])

    def place(self, lib_id, ref, value, x, y, angle=0, ref_at=None, val_at=None, hide_ref=False):
        pins = self.lib(lib_id)
        u = uid()
        rx, ry = ref_at or (x, y - 2.54)
        vx, vy = val_at or (x, y + 2.54)
        rot = {0: lambda a, b: (a, b), 90: lambda a, b: (-b, a), 180: lambda a, b: (-a, -b),
               270: lambda a, b: (b, -a)}[angle]
        pos = {}
        for num, (px, py, pa, name) in pins.items():
            sx, sy = rot(px, py)                        # rotate in symbol space (y up)
            pos[num] = (round(x + sx, 3), round(y - sy, 3), (pa + angle) % 360, name)
        pin_txt = ' '.join(f'(pin {q(n)} (uuid {q(uid())}))' for n in pins)
        self.items.append(
            f'(symbol (lib_id {q(lib_id)}) (at {fx(x)} {fx(y)} {angle}) (unit 1) (exclude_from_sim no) '
            f'(in_bom yes) (on_board yes) (dnp no) (uuid {q(u)})\n'
            f'  (property "Reference" {q(ref)} (at {fx(rx)} {fx(ry)} 0) '
            f'{HIDE if hide_ref else FONT})\n'
            f'  (property "Value" {q(value)} (at {fx(vx)} {fx(vy)} 0) {FONT})\n'
            f'  (property "Footprint" "" (at {fx(x)} {fx(y)} 0) {HIDE})\n'
            f'  (property "Datasheet" "" (at {fx(x)} {fx(y)} 0) {HIDE})\n'
            f'  (property "Description" "" (at {fx(x)} {fx(y)} 0) {HIDE})\n'
            f'  {pin_txt}\n'
            f'  (instances (project {q(self.project)} (path {q("/" + self.root)} (reference {q(ref)}) (unit 1)))))')
        return Part(self, ref, pos)

    def wire(self, *pts):
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            self.items.append(f'(wire (pts (xy {fx(x1)} {fx(y1)}) (xy {fx(x2)} {fx(y2)})) '
                              f'(stroke (width 0) (type default)) (uuid {q(uid())}))')

    def junction(self, x, y):
        self.items.append(f'(junction (at {fx(x)} {fx(y)}) (diameter 0) (color 0 0 0 0) (uuid {q(uid())}))')

    def label(self, x, y, name, out):
        """Net label at (x, y); `out` = direction away from the connection, text goes that way."""
        ang, just = {(-1, 0): (180, 'right'), (1, 0): (0, 'left'), (0, -1): (90, 'left'),
                     (0, 1): (270, 'right')}[out]
        self.items.append(f'(label {q(name)} (at {fx(x)} {fx(y)} {ang}) (effects (font (size 1.27 1.27)) '
                          f'(justify {just} bottom)) (uuid {q(uid())}))')

    def power(self, name, x, y, out=(0, 1)):
        """power:GND / +3V3 / +5V / PWR_FLAG with its pin at (x, y), pointing `out`."""
        self.pwr += 1
        base = {'GND': (0, 1), 'PWR_FLAG': (0, -1)}.get(name, (0, -1))   # default pointing direction
        ang = {((0, 1), (0, 1)): 0, ((0, 1), (1, 0)): 90, ((0, 1), (0, -1)): 180, ((0, 1), (-1, 0)): 270,
               ((0, -1), (0, -1)): 0, ((0, -1), (-1, 0)): 90, ((0, -1), (0, 1)): 180, ((0, -1), (1, 0)): 270}[
            (base, out)]
        vx, vy = x + 2.54 * out[0] * (2.2 if out[0] else 1), y + out[1] * (5.08 if name == 'GND' else 3.81)
        ref = f'#{"FLG" if name == "PWR_FLAG" else "PWR"}{self.pwr:02d}'
        self.place(f'power:{name}', ref, name, x, y, ang, val_at=(vx, vy), hide_ref=True)

    def noconnect(self, x, y):
        self.items.append(f'(no_connect (at {fx(x)} {fx(y)}) (uuid {q(uid())}))')

    def text(self, x, y, s, size=1.27):
        self.items.append(f'(text {q(s)} (exclude_from_sim no) (at {fx(x)} {fx(y)} 0) '
                          f'(effects (font (size {size} {size})) (justify left top)) (uuid {q(uid())}))')

    def write(self, path):
        cm = ' '.join(f'(comment {i + 1} {q(c)})' for i, c in enumerate(self.comments + [LICENCE]))
        doc = (f'(kicad_sch (version 20250114) (generator "eeschema") (generator_version "9.0")\n'
               f'(uuid {q(self.root)})\n(paper "A4")\n'
               f'(title_block (title {q(self.title)}) (date {q(DATE)}) (rev "1") (company {q(AUTHOR)}) {cm})\n'
               f'(lib_symbols\n' + '\n'.join(self.libs.values()) + ')\n' + '\n'.join(self.items) +
               '\n(sheet_instances (path "/" (page "1")))\n(embedded_fonts no))\n')
        with open(path, 'w') as f:
            f.write(doc)


class Part:
    def __init__(self, sch, ref, pos):
        self.s, self.ref, self.pos = sch, ref, pos

    def at(self, num):
        return self.pos[str(num)][:2]

    def out(self, num):
        return Sch.OUT[self.pos[str(num)][2]]

    def end(self, num, length):
        (x, y), (dx, dy) = self.at(num), self.out(num)
        return round(x + dx * length, 3), round(y + dy * length, 3)

    def net(self, num, name, length=5.08):
        """Stub + net label."""
        e = self.end(num, length)
        self.s.wire(self.at(num), e)
        self.s.label(*e, name, self.out(num))

    def pwr(self, num, name, length=5.08):
        e = self.end(num, length) if length else self.at(num)
        if length:
            self.s.wire(self.at(num), e)
        self.s.power(name, *e, self.out(num))

    def nc(self, *nums):
        for n in nums:
            self.s.noconnect(*self.at(n))


def snap(v):
    return round(round(v / G) * G, 3)


# =========================================================================================
def pi_hat():
    s = Sch('pi-hat', 'Raspberry Pi nRF24L01 HAT', [
        'Radio HAT of the nRF24 -> MQTT bridge. Same-name labels are connected.',
        'Own 3.3 V regulator: the Pi\'s 3.3 V (pins 1, 17) could not power the radio.'])
    # J1 Raspberry Pi header
    j1 = s.place('nrf24:RPi_GPIO_Header', 'J1', 'Raspberry Pi GPIO', snap(80), snap(100),
                 ref_at=(snap(80), snap(70.5)), val_at=(snap(80), snap(129.5)))
    nets = {15: 'CE', 18: 'IRQ', 19: 'MOSI', 21: 'MISO', 23: 'SCK', 24: 'CSN'}
    for n, name in nets.items():
        j1.net(n, name)
    j1.pwr(20, 'GND')
    # pins 2 and 4 (5V) tied together, +5V net
    (x2, y2), (x4, y4) = j1.at(2), j1.at(4)
    xs = x2 + 5.08
    s.wire((x2, y2), (xs, y2), (xs, y4), (x4, y4))
    s.junction(xs, y2)
    s.wire((xs, y2), (xs, y2 - 5.08))
    s.power('+5V', xs, y2 - 5.08, (0, -1))
    j1.nc(*[n for n in range(1, 41) if n not in (2, 4, 20, *nets)])

    # U1 AMS1117-3.3 with the datasheet capacitors
    ux, uy = snap(170), snap(60)
    u1 = s.place('Regulator_Linear:AMS1117-3.3', 'U1', 'AMS1117-3.3', ux, uy,
                 ref_at=(ux, uy - 7.62), val_at=(ux, uy - 5.08))
    vi, vo, gp = u1.at(3), u1.at(2), u1.at(1)
    cin_x, cout_x = snap(vi[0] - 12.7), snap(vo[0] + 12.7)
    s.wire(vi, (cin_x, vi[1]))
    s.wire(vo, (cout_x, vo[1]))
    s.junction(cin_x, vi[1])
    s.junction(cout_x, vo[1])
    s.power('+5V', cin_x, vi[1], (0, -1))
    s.power('+3V3', cout_x, vo[1], (0, -1))
    c1 = s.place('Device:C_Polarized', 'C1', '10µF tantalum', cin_x, snap(vi[1] + 3.81),
                 ref_at=(cin_x - 7.62, vi[1] + 2.54), val_at=(cin_x - 10.16, vi[1] + 7.62))
    c2 = s.place('Device:C_Polarized', 'C2', '22µF tantalum', cout_x, snap(vo[1] + 3.81),
                 ref_at=(cout_x + 2.54, vo[1] + 2.54), val_at=(cout_x + 2.54, vo[1] + 7.62))
    c1.pwr(2, 'GND', 0)
    c2.pwr(2, 'GND', 0)
    s.power('GND', *gp, (0, 1))
    s.text(ux - 25.4, uy + 17.78, 'C1/C2: AMS1117 datasheet application circuit\n'
           '(>= 22 µF tantalum on the output for stability).\n+3V3 is the HAT\'s own rail.')
    # PWR_FLAGs: +5V comes in through the header (its source is not part of this schematic)
    s.power('PWR_FLAG', cin_x - 7.62, vi[1], (0, -1))
    s.wire((cin_x - 7.62, vi[1]), (cin_x, vi[1]))

    # J2 nRF24 socket + C3 right at it
    jx, jy = snap(200), snap(120)
    j2 = s.place('nrf24:nRF24L01_Socket', 'J2', 'nRF24L01 socket', jx, jy,
                 ref_at=(jx, jy - 8.89), val_at=(jx, jy + 8.89))
    for n, name in ((3, 'CE'), (5, 'SCK'), (7, 'MISO')):
        j2.net(n, name)
    for n, name in ((4, 'CSN'), (6, 'MOSI'), (8, 'IRQ')):
        j2.net(n, name)
    # pin 1 GND (left) and pin 2 VCC (right); C3 between them, drawn above the socket
    (g1x, g1y), (v2x, v2y) = j2.at(1), j2.at(2)
    cx3 = jx
    top = snap(jy - 20.32)
    s.wire((g1x, g1y), (g1x - 5.08, g1y), (g1x - 5.08, top + 7.62), (cx3, top + 7.62))
    s.wire((v2x, v2y), (v2x + 5.08, v2y), (v2x + 5.08, top), (cx3, top))
    c3 = s.place('Device:C_Polarized', 'C3', '100µF', cx3, snap(top + 3.81),
                 ref_at=(cx3 + 2.54, top + 2.54), val_at=(cx3 + 2.54, top + 6.35))
    s.wire((v2x + 5.08, top), (v2x + 5.08, top - 2.54))
    s.junction(v2x + 5.08, top)
    s.power('+3V3', v2x + 5.08, top - 2.54, (0, -1))
    s.wire((g1x - 5.08, top + 7.62), (g1x - 10.16, top + 7.62))
    s.junction(g1x - 5.08, top + 7.62)
    s.power('GND', g1x - 10.16, top + 7.62, (-1, 0))
    s.text(jx - 17.78, jy + 12.7, 'C3: electrolytic, soldered right at the\nsocket\'s VCC/GND pins (radio TX bursts).\n'
           'Socket pins in physical order, top view.')
    s.power('PWR_FLAG', snap(60), snap(150), (0, -1))
    s.wire((snap(60), snap(150)), (snap(60), snap(152.4)))
    s.power('GND', snap(60), snap(152.4), (0, 1))
    return s


def station():
    s = Sch('station', 'Sensor station "bme280"', [
        'Blue Pill, BME280, BH1750, nRF24L01+; 18650, MPPT charger, 6 V panel.',
        'Same-name labels are connected. USB 5 V must never meet LOAD+ (open JP1).'])
    # ---- power: panel, cell, charger, load link (joined by net labels) -------------------------
    cx, cy = snap(90), snap(45)
    u1 = s.place('nrf24:MPPT_Charger', 'U1', 'MPPT charger', cx, cy, ref_at=(cx, cy - 8.89),
                 val_at=(cx + 12.7, cy + 8.89))
    u1.net(1, 'PV+')
    u1.net(3, 'BAT+')
    for n in (2, 4, 6):
        u1.pwr(n, 'GND', 2.54)
    lp = u1.at(5)
    jp = s.place('Jumper:Jumper_2_Bridged', 'JP1', 'LOAD link', snap(lp[0] + 7.62), lp[1],
                 ref_at=(snap(lp[0] + 7.62), lp[1] - 6.35), val_at=(snap(lp[0] + 7.62), lp[1] - 3.81))
    s.wire(lp, jp.at(1))
    jp.net(2, 'VLOAD')
    for ref, sym, val, x, top in (('PV1', 'Solar_Cell', '6V 1W panel', snap(20), 'PV+'),
                                  ('BT1', 'Battery_Cell', '18650 protected', snap(43), 'BAT+')):
        y = snap(cy)
        part = s.place(f'Device:{sym}', ref, val, x, y, ref_at=(x + 6.35, y - 1.27), val_at=(x + 6.35, y + 1.27))
        part.net(1, top, 2.54)
        part.pwr(2, 'GND', 2.54)
    s.text(snap(15), snap(62), 'PV-, B- and LOAD- are common inside the charger (check with a meter).\n'
           'JP1 is the LOAD+ wire: open it before plugging USB into the Blue Pill.')

    # ---- dividers ---------------------------------------------------------------------------
    def divider(x, y, top, rt, rb, cval, mid, refs):
        r1 = s.place('Device:R', refs[0], rt, x, y, ref_at=(x - 5.08, y - 1.27), val_at=(x - 5.08, y + 1.27))
        r1.net(1, top, 2.54)
        n = r1.at(2)
        r2 = s.place('Device:R', refs[1], rb, x, snap(n[1] + 3.81), ref_at=(x - 5.08, n[1] + 2.54),
                     val_at=(x - 5.08, n[1] + 5.08))
        bot = r2.at(2)
        cx_ = snap(x + 7.62)
        c = s.place('Device:C', refs[2], cval, cx_, snap(n[1] + 3.81), ref_at=(cx_ + 2.54, n[1] + 2.54),
                    val_at=(cx_ + 2.54, n[1] + 5.08))
        s.wire(n, c.at(1))
        s.wire(bot, c.at(2))
        s.wire(c.at(1), (snap(cx_ + 7.62), n[1]))
        s.label(snap(cx_ + 7.62), n[1], mid, (1, 0))
        for pt in (n, c.at(1), bot):
            s.junction(*pt)
        s.power('GND', *bot, (0, 1))
    divider(snap(25), snap(85), 'PV+', '2M', '1M', '100n*', 'PANEL_SENSE', ('R1', 'R2', 'C1'))
    divider(snap(25), snap(120), 'BAT+', '1M', '1M', '100n*', 'CELL_SENSE', ('R3', 'R4', 'C2'))
    s.text(snap(15), snap(140), 'Panel / 3 (up to 9.9 V), cell / 2 (from B+: reads even with LOAD off).\n'
           '* 100 nF design value; larger capacitors are fitted\n  (the readings settle slowly after power-up).')

    # ---- U2 Blue Pill -------------------------------------------------------------------------
    bx, by = snap(150), snap(95)
    bp_ = s.place('nrf24:BluePill', 'U2', 'Blue Pill STM32F103C8', bx, by, ref_at=(bx, by - 29.21),
                  val_at=(bx, by + 29.21))
    L = {n: str(i + 1) for i, n in enumerate(BP_LEFT) if n != 'G'}
    R = {n: str(i + 21) for i, n in enumerate(BP_RIGHT)}
    for pin, net in (('A0', 'PANEL_SENSE'), ('A1', 'CELL_SENSE'), ('A4', 'CSN'), ('A5', 'SCK'), ('A6', 'MISO'),
                     ('A7', 'MOSI'), ('B0', 'CE'), ('B1', 'IRQ'), ('B10', 'SCL'), ('B11', 'SDA')):
        bp_.net(L[pin], net)
    bp_.net(R['5V'], 'VLOAD')
    bp_.pwr(R['G'], 'GND', 10.16)
    e40 = bp_.end(R['3.3'], 2.54)                       # last pin on the right: down to +3V3
    s.wire(bp_.at(R['3.3']), e40, (e40[0], snap(e40[1] + 5.08)))
    s.power('+3V3', e40[0], snap(e40[1] + 5.08), (0, 1))
    bp_.pwr(L['3.3'], '+3V3', 7.62)
    # the two G pins at the end of the left row, joined, one ground symbol below
    e19, e20 = bp_.end(19, 2.54), bp_.end(20, 2.54)
    s.wire(bp_.at(19), e19, e20)
    s.wire(bp_.at(20), e20)
    s.junction(*e20)
    s.wire(e20, (e20[0], snap(e20[1] + 2.54)))
    s.power('GND', e20[0], snap(e20[1] + 2.54), (0, 1))
    used = {'A0', 'A1', 'A4', 'A5', 'A6', 'A7', 'B0', 'B1', 'B10', 'B11', '3.3'}
    bp_.nc(*[L[n] for n in L if n not in used])
    bp_.nc(*[R[n] for n in BP_RIGHT if n not in ('5V', 'G', '3.3')])
    s.text(snap(bx - 22.86), snap(by + 38.1), 'On board: XC6204 5V -> 3.3 V regulator (power LED removed);\n'
           'BOOT1 jumper = PB2 (1 = stay in the dapboot DFU bootloader);\n'
           'USB: only for flashing, with JP1 open. VB, R and unused I/O: not connected.')

    # ---- U3 nRF24L01+ with C4/C5 at its supply pins ---------------------------------------------
    nx, ny = snap(235), snap(50)
    u3 = s.place('RF:NRF24L01_Breakout', 'U3', 'nRF24L01+ module', nx, ny, ref_at=(nx - 7.62, ny - 15.24),
                 val_at=(nx - 12.7, ny + 22.86))
    for n, name in ((6, 'MOSI'), (7, 'MISO'), (5, 'SCK'), (4, 'CSN'), (3, 'CE'), (8, 'IRQ')):
        u3.net(n, name)
    s.power('GND', *u3.at(1), (0, 1))
    vcc = u3.at(2)
    t = (vcc[0], snap(vcc[1] - 2.54))
    s.wire(vcc, t)
    s.power('+3V3', *t, (0, -1))
    c4x, c5x = snap(vcc[0] + 12.7), snap(vcc[0] + 25.4)
    s.wire(vcc, (c4x, vcc[1]), (c5x, vcc[1]))
    s.junction(c4x, vcc[1])
    c4 = s.place('Device:C_Polarized', 'C4', '10-47µF', c4x, snap(vcc[1] + 3.81), ref_at=(c4x + 2.54, vcc[1] + 2.54),
                 val_at=(c4x + 2.54, vcc[1] + 5.08))
    c5 = s.place('Device:C', 'C5', '100n', c5x, snap(vcc[1] + 3.81), ref_at=(c5x + 2.54, vcc[1] + 2.54),
                 val_at=(c5x + 2.54, vcc[1] + 5.08))
    c4.pwr(2, 'GND', 0)
    c5.pwr(2, 'GND', 0)
    s.junction(*vcc)
    s.text(snap(nx + 10.16), snap(ny + 2.54), 'C4/C5 right at the\nmodule\'s VCC/GND pins.')

    # ---- U4 BME280, U5 BH1750 -------------------------------------------------------------------
    for ref, sym, val, x, y, note in (('U4', 'BME280_Module', 'BME280 module', snap(245), snap(97),
                                       'address 0x76,\nI2C pull-ups on the module'),
                                      ('U5', 'GY-302_BH1750', 'BH1750 module (GY-302)', snap(245), snap(140),
                                       'address 0x23 (ADDR open)')):
        u = s.place(f'nrf24:{sym}', ref, val, x, y, ref_at=(x + 22.86, y - 2.54), val_at=(x + 22.86, y))
        u.pwr(1, '+3V3', 2.54)
        u.pwr(2, 'GND', 2.54)
        u.net(3, 'SCL', 7.62)
        u.net(4, 'SDA', 7.62)
        if ref == 'U5':
            u.nc(5)
        s.text(snap(x + 10.16), snap(y + 2.54), note)

    # PWR_FLAGs: the power nets are driven by modules drawn with passive pins
    for x, net in ((snap(20), 'GND'), (snap(32), '+3V3')):
        y = snap(170)
        s.power('PWR_FLAG', x, y, (0, -1))
        s.wire((x, y), (x, snap(y + 2.54)))
        s.power(net, x, snap(y + 2.54), (0, 1) if net == 'GND' else (1, 0))
    return s


# =========================================================================================
EXPECTED = {
    'pi-hat': {
        'CE': {('J1', '15'), ('J2', '3')}, 'CSN': {('J1', '24'), ('J2', '4')}, 'SCK': {('J1', '23'), ('J2', '5')},
        'MOSI': {('J1', '19'), ('J2', '6')}, 'MISO': {('J1', '21'), ('J2', '7')}, 'IRQ': {('J1', '18'), ('J2', '8')},
        '+5V': {('J1', '2'), ('J1', '4'), ('U1', '3'), ('C1', '1')},
        '+3V3': {('U1', '2'), ('C2', '1'), ('C3', '1'), ('J2', '2')},
        'GND': {('J1', '20'), ('U1', '1'), ('C1', '2'), ('C2', '2'), ('C3', '2'), ('J2', '1')},
    },
    'station': {
        'PV+': {('PV1', '1'), ('U1', '1'), ('R1', '1')}, 'BAT+': {('BT1', '1'), ('U1', '3'), ('R3', '1')},
        'PANEL_SENSE': {('R1', '2'), ('R2', '1'), ('C1', '1'), ('U2', '5')},
        'CELL_SENSE': {('R3', '2'), ('R4', '1'), ('C2', '1'), ('U2', '6')},
        'VLOAD': {('JP1', '2'), ('U2', '38')}, 'LOAD+': {('U1', '5'), ('JP1', '1')},
        'CSN': {('U2', '9'), ('U3', '4')}, 'SCK': {('U2', '10'), ('U3', '5')}, 'MISO': {('U2', '11'), ('U3', '7')},
        'MOSI': {('U2', '12'), ('U3', '6')}, 'CE': {('U2', '13'), ('U3', '3')}, 'IRQ': {('U2', '14'), ('U3', '8')},
        'SCL': {('U2', '15'), ('U4', '3'), ('U5', '3')}, 'SDA': {('U2', '16'), ('U4', '4'), ('U5', '4')},
        '+3V3': {('U2', '18'), ('U2', '40'), ('U3', '2'), ('C4', '1'), ('C5', '1'), ('U4', '1'), ('U5', '1')},
        'GND': {('PV1', '2'), ('U1', '2'), ('BT1', '2'), ('U1', '4'), ('U1', '6'), ('R2', '2'), ('C1', '2'),
                ('R4', '2'), ('C2', '2'), ('U2', '19'), ('U2', '20'), ('U2', '39'), ('U3', '1'), ('C4', '2'),
                ('C5', '2'), ('U4', '2'), ('U5', '2')},
    },
}


def check(name, sch_path):
    net_path = os.path.join(HERE, f'{name}.net.tmp')
    subprocess.run(['kicad-cli', 'sch', 'export', 'netlist', '--format', 'kicadsexpr', '-o', net_path, sch_path],
                   check=True, capture_output=True)
    text = open(net_path).read()
    os.remove(net_path)
    nets = {}
    for chunk in text.split('(net (code ')[1:]:
        net = re.search(r'\(name "([^"]*)"', chunk).group(1).lstrip('/')
        nodes = {n for n in re.findall(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', chunk) if not n[0].startswith('#')}
        nets[net] = nodes
    ok = True
    want = EXPECTED[name]
    for net, nodes in want.items():
        got = next((v for k, v in nets.items() if v & nodes), set())
        if got != nodes:
            ok = False
            print(f'  {name}: net {net}: expected {sorted(nodes)}, got {sorted(got)}')
    multi = [k for k, v in nets.items() if len(v) > 1 and not any(v == w for w in want.values())]
    for k in multi:
        ok = False
        print(f'  {name}: unexpected net {k}: {sorted(nets[k])}')
    erc = os.path.join(HERE, f'{name}.erc.tmp')
    subprocess.run(['kicad-cli', 'sch', 'erc', '--format', 'json', '--severity-error', '--severity-warning',
                    '-o', erc, sch_path], capture_output=True)
    data = json.load(open(erc))
    os.remove(erc)
    issues = [v for sh in data.get('sheets', []) for v in sh.get('violations', [])]
    for v in issues:
        print(f'  {name}: ERC {v["severity"]}: {v["description"]}',
              '|', '; '.join(i.get('description', '') for i in v.get('items', [])))
    print(f'{name}: {len(want)} nets checked {"OK" if ok else "WRONG"}, ERC {len(issues)} issue(s)')
    return ok and not issues


def main():
    with open(os.path.join(HERE, 'nrf24-bridge.kicad_sym'), 'w') as f:
        f.write('(kicad_symbol_lib (version 20241209) (generator "nrf24-bridge generate.py") (generator_version "9.0")\n'
                + '\n'.join(CUSTOM.values()) + ')\n')
    ok = True
    for name, fn in (('pi-hat', pi_hat), ('station', station)):
        d = os.path.join(HERE, name)
        os.makedirs(d, exist_ok=True)
        sch = os.path.join(d, f'{name}.kicad_sch')
        fn().write(sch)
        with open(os.path.join(d, f'{name}.kicad_pro'), 'w') as f:
            json.dump({'meta': {'filename': f'{name}.kicad_pro', 'version': 3}}, f, indent=2)
        with open(os.path.join(d, 'sym-lib-table'), 'w') as f:
            libs = ''.join(f'  (lib (name "{l}")(type "KiCad")(uri "${{KICAD9_SYMBOL_DIR}}/{l}.kicad_sym")(options "")(descr ""))\n'
                           for l in ('Device', 'power', 'RF', 'Regulator_Linear', 'Jumper'))
            f.write('(sym_lib_table (version 7)\n  (lib (name "nrf24")(type "KiCad")'
                    '(uri "${KIPRJMOD}/../nrf24-bridge.kicad_sym")(options "")(descr "nRF24 bridge project symbols"))\n'
                    + libs + ')\n')
        ok &= check(name, sch)
        pdf = os.path.join(DOCS, f'{name}-schematic.pdf')
        subprocess.run(['kicad-cli', 'sch', 'export', 'pdf', '-o', pdf, sch], check=True, capture_output=True)
        print(f'  -> {os.path.relpath(pdf, os.path.dirname(DOCS))}')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
