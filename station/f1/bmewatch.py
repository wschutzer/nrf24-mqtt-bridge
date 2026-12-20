#!/usr/bin/env python3
"""Print BME280 readings from the Blue Pill test firmware (station/f1/bmetest) on the terminal.

    ./bmewatch.py              # stream readings, one line each (Ctrl+C to stop)
    ./bmewatch.py --raw        # also show the raw ADC values
    ./bmewatch.py --dfu        # restart the board into the DFU bootloader, then exit

Survives the board resetting or being unplugged: it waits and reconnects.
"""
import argparse
import re
import sys
import time

import serial

LINE = re.compile(r"#(\d+) addr 0x(\w+) id 0x(\w+).*?T (-?[\d.]+) C\s+H ([\d.]+) %\s+P ([\d.]+) hPa")
RAW = re.compile(r"raw T (\d+) P (\d+) H (\d+)")


def open_port(port):
    shown = False
    while True:
        try:
            return serial.Serial(port, 115200, timeout=1)
        except (serial.SerialException, OSError):
            if not shown:
                print(f"waiting for {port} ...", file=sys.stderr)
                shown = True
            time.sleep(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--raw", action="store_true", help="show raw ADC values too")
    ap.add_argument("--dfu", action="store_true", help="restart the board into DFU and exit")
    a = ap.parse_args()

    if a.dfu:
        s = open_port(a.port)
        s.write(b"B")
        s.flush()
        print("sent 'B': the board should now show up as DAPBoot DFU (dfu-util -l)")
        return

    print(f"{'time':8}  {'#':>5}  {'temp °C':>8}  {'hum %':>7}  {'press hPa':>9}" + ("   raw T / P / H" if a.raw else ""))
    s = open_port(a.port)
    last = None
    while True:
        try:
            text = s.readline().decode(errors="replace").strip()
        except (serial.SerialException, OSError):
            print("-- board disconnected --", file=sys.stderr)
            s.close()
            time.sleep(1)
            s = open_port(a.port)
            continue
        if not text:
            continue
        m = LINE.search(text)
        if m:
            n, _addr, _id, t, h, p = m.groups()
            last = f"{time.strftime('%H:%M:%S')}  {n:>5}  {float(t):8.2f}  {float(h):7.2f}  {float(p):9.2f}"
            if not a.raw:
                print(last, flush=True)
            continue
        r = RAW.search(text)
        if r:
            if a.raw and last:
                print(f"{last}   {r.group(1)} / {r.group(2)} / {r.group(3)}", flush=True)
            continue
        print(f"{time.strftime('%H:%M:%S')}  {text}", flush=True)   # errors, "no sensor", etc.


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
