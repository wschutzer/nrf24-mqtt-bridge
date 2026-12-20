#!/usr/bin/env python3
"""2.4 GHz activity scanner using the NRF24L01 carrier/power detector.

For each channel 0-125 (2400-2525 MHz), listen briefly and read register
0x09 (CD on nRF24L01, RPD on nRF24L01+: set when > about -64 dBm).
Repeats for several sweeps and prints a hit count per channel.
Exercises CE (GPIO22) as well as SPI.
"""
import sys
import time
import lgpio
import spidev

CE_GPIO = 22
SWEEPS = int(sys.argv[1]) if len(sys.argv) > 1 else 100
W, R = 0x20, 0x00
CONFIG, EN_AA, RF_CH, RF_SETUP, CD = 0x00, 0x01, 0x05, 0x06, 0x09


def main():
    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 1_000_000
    gpio = lgpio.gpiochip_open(0)
    lgpio.gpio_claim_output(gpio, CE_GPIO, 0)

    def wr(reg, val):
        spi.xfer2([W | reg, val])

    def rd(reg):
        return spi.xfer2([R | reg, 0xFF])[1]

    try:
        wr(EN_AA, 0x00)
        wr(RF_SETUP, 0x07)        # 1 Mbps, max LNA gain
        wr(CONFIG, 0x03)          # PWR_UP | PRIM_RX
        time.sleep(0.005)

        hits = [0] * 126
        for _ in range(SWEEPS):
            for ch in range(126):
                wr(RF_CH, ch)
                lgpio.gpio_write(gpio, CE_GPIO, 1)
                time.sleep(0.0003)  # >130 us settle + >40 us listening
                lgpio.gpio_write(gpio, CE_GPIO, 0)
                hits[ch] += rd(CD) & 1
    finally:
        lgpio.gpio_write(gpio, CE_GPIO, 0)
        wr(CONFIG, 0x08)          # power down, back to reset value
        wr(RF_CH, 0x02)
        lgpio.gpiochip_close(gpio)
        spi.close()

    peak = max(hits) or 1
    print(f"{SWEEPS} sweeps; hits per channel (MHz = 2400 + ch)\n")
    for ch, h in enumerate(hits):
        bar = "#" * round(40 * h / peak)
        print(f"ch {ch:3d} {2400 + ch} MHz {h:4d} {bar}")


if __name__ == "__main__":
    main()
