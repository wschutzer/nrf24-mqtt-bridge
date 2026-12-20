#!/usr/bin/env python3
"""Check that an NRF24L01 answers on SPI0 CE0 (/dev/spidev0.0).

Reads a few registers with known power-on values, then writes RF_CH and
reads it back. Needs no root, only membership in the spi group.
"""
import sys
import spidev

R_REGISTER = 0x00
W_REGISTER = 0x20
NOP = 0xFF

CONFIG, SETUP_AW, RF_CH, RF_SETUP, STATUS = 0x00, 0x03, 0x05, 0x06, 0x07
TX_ADDR = 0x10


def read(spi, reg, n=1):
    resp = spi.xfer2([R_REGISTER | reg] + [NOP] * n)
    return resp[0], resp[1:]  # STATUS byte, data


def write(spi, reg, value):
    spi.xfer2([W_REGISTER | reg, value])


def main():
    spi = spidev.SpiDev()
    try:
        spi.open(0, 0)
    except FileNotFoundError:
        sys.exit("/dev/spidev0.0 missing: SPI is not enabled")
    spi.max_speed_hz = 1_000_000  # slow and safe for jumper wires
    spi.mode = 0

    status, _ = read(spi, STATUS)
    regs = {name: read(spi, addr)[1][0] for name, addr in
            [("CONFIG", CONFIG), ("SETUP_AW", SETUP_AW),
             ("RF_CH", RF_CH), ("RF_SETUP", RF_SETUP)]}
    tx_addr = read(spi, TX_ADDR, 5)[1]

    print(f"STATUS   = 0x{status:02X}  (power-on 0x0E)")
    print(f"CONFIG   = 0x{regs['CONFIG']:02X}  (power-on 0x08)")
    print(f"SETUP_AW = 0x{regs['SETUP_AW']:02X}  (power-on 0x03)")
    print(f"RF_CH    = 0x{regs['RF_CH']:02X}  (power-on 0x02)")
    print(f"RF_SETUP = 0x{regs['RF_SETUP']:02X}  (0x0F nRF24L01, 0x0E/0x07 + variants)")
    print("TX_ADDR  = " + " ".join(f"{b:02X}" for b in tx_addr) + "  (power-on E7 E7 E7 E7 E7)")

    values = [status, *regs.values(), *tx_addr]
    if all(v == 0x00 for v in values):
        sys.exit("\nFAIL: every byte is 0x00 -> MISO stuck low; check MISO, VCC, GND")
    if all(v == 0xFF for v in values):
        sys.exit("\nFAIL: every byte is 0xFF -> nothing driving MISO; check CSN, MISO, VCC")

    # Write/read-back test on RF_CH, then restore it.
    original = regs["RF_CH"]
    ok = True
    for probe in (0x4C, 0x2A):
        write(spi, RF_CH, probe)
        got = read(spi, RF_CH)[1][0]
        print(f"write RF_CH=0x{probe:02X} -> read 0x{got:02X}")
        ok &= got == probe
    write(spi, RF_CH, original)
    spi.close()

    if ok:
        print("\nPASS: radio is present and SPI read/write works")
    else:
        sys.exit("\nFAIL: reads look alive but writes don't stick; check MOSI and SCK")


if __name__ == "__main__":
    main()
