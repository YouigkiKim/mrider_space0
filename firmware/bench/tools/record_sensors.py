#!/usr/bin/env python3
"""Record the closed_loop_check sensor stream to a file, for sensor_report.py.

  python3 firmware/bench/tools/record_sensors.py <out.txt> <seconds> [--port /dev/ttyACM0]
  python3 firmware/bench/tools/sensor_report.py <out.txt>          # figures + summary.md

Sends `scan` (I2C bus scan, so the file records which addresses answered), then `slog on`, and writes
the raw serial bytes for <seconds>: 100 Hz rows S,t_ms,raw,agc,status,read_ok,magnet_ok,enc,rc_fresh,ch1,ch5.
Sends `slog off` at the end. The serial port is used by ONE program at a time.
"""
import argparse
import glob
import sys
import time

import serial  # pyserial

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("out")
ap.add_argument("seconds", type=float)
ap.add_argument("--port", default=None)
a = ap.parse_args()
port = a.port or (sorted(glob.glob("/dev/ttyACM*")) or [None])[0]
if not port:
    sys.exit("no /dev/ttyACM* -- is the Teensy plugged in?")
s = serial.Serial(port, 115200, timeout=0.1)
time.sleep(0.5)
s.read(65536)
s.write(b"scan\n")
time.sleep(2.0)
s.write(b"slog on\n")
t0 = time.time()
with open(a.out, "wb") as f:
    while time.time() - t0 < a.seconds:
        f.write(s.read(8192))
        f.flush()
s.write(b"slog off\n")
time.sleep(0.3)
s.close()
print("done", a.out)
