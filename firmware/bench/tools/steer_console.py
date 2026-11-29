#!/usr/bin/env python3
"""Serial console for the closed_loop_check bench sketch, with step-test logging and plots.

  python3 firmware/bench/tools/steer_console.py            # interactive: type sketch commands
  python3 firmware/bench/tools/steer_console.py --port /dev/ttyACM0 --out ~/mrider_bench_logs
  python3 firmware/bench/tools/steer_console.py --plot ~/mrider_bench_logs/step_....csv

Inside the console, besides every sketch command (help, zero, left, right, pulse, arm, sp, ...):
  !step <deg>        log on -> step <deg> -> wait for "STEP test done" -> log off -> CSV + PNG
  !sweep <deg> [s]   the same for a sine sweep
  quit               disarm and leave.  Ctrl-C also sends the disarm SPACE before leaving.

The serial port is used by ONE program at a time: close `pio device monitor` first, and close this
console before uploading again.
"""
import argparse
import csv
import datetime as dt
import glob
import os
import sys
import threading
import time

try:
    import serial  # pyserial
except ImportError:
    sys.exit("pyserial is missing: pip install pyserial")


def find_port():
    ports = sorted(glob.glob("/dev/ttyACM*"))
    if not ports:
        sys.exit("no /dev/ttyACM* -- is the Teensy plugged in (and attached, on WSL)?")
    return ports[0]


def plot(csv_path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t, sp, ang, eff = [], [], [], []
    with open(csv_path) as f:
        for row in csv.reader(f):
            if not row or row[0] != "L":
                continue
            t.append(int(row[1]))
            sp.append(float(row[2]))
            ang.append(float(row[3]))
            eff.append(float(row[4]))
    if not t:
        print(f"{csv_path}: no log rows")
        return None
    t0 = t[0]
    ts = [(x - t0) / 1000.0 for x in t]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 1.3]})
    a1.plot(ts, sp, color="#2a78d6", lw=2, label="setpoint")
    a1.plot(ts, ang, color="#eb6834", lw=2, label="measured (AS5600)")
    a1.set_ylabel("road-wheel angle [deg]")
    a1.grid(alpha=0.3)
    a1.legend(loc="upper right")
    a1.set_title(os.path.basename(csv_path) + "   (pass/fail numbers: the sketch's STEP/SWEEP lines)")
    a2.plot(ts, eff, color="#52514e", lw=1.5)
    a2.axhline(0, color="#999", lw=0.8)
    a2.set_ylabel("effort")
    a2.set_xlabel("time [s]")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    png = os.path.splitext(csv_path)[0] + ".png"
    fig.savefig(png, dpi=110)
    print(f"plot: {png}")
    return png


class Console:
    def __init__(self, port, out_dir):
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        self.out_dir = out_dir
        os.makedirs(out_dir, exist_ok=True)
        self.capture = None      # open csv writer while a !step / !sweep runs
        self.capture_path = None
        self.done = threading.Event()
        self.wait_for = None
        self.stop = False
        self.session = open(os.path.join(out_dir, "session_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S") + ".txt"), "w")
        threading.Thread(target=self.reader, daemon=True).start()

    def reader(self):
        buf = b""
        while not self.stop:
            try:
                chunk = self.ser.read(4096)
            except serial.SerialException as e:
                print(f"\n[serial error: {e}] -- Teensy reset or unplugged?")
                self.stop = True
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode(errors="replace").rstrip("\r")
                self.session.write(text + "\n")
                if text.startswith("L,"):
                    if self.capture:
                        self.capture.write(text + "\n")
                    continue  # 200 Hz rows stay out of the terminal
                print(text)
                if self.wait_for and self.wait_for in text:
                    self.done.set()
                if text.startswith("DISARMED"):
                    self.done.set()

    def send(self, line):
        self.ser.write((line + "\n").encode())

    def run_logged(self, kind, args):
        name = f"{kind}_{'_'.join(args) or 'default'}_{dt.datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        self.capture_path = os.path.join(self.out_dir, name)
        self.capture = open(self.capture_path, "w")
        self.done.clear()
        self.wait_for = "STEP test done" if kind == "step" else "SWEEP done"
        self.send("log on")
        time.sleep(0.2)
        self.send(f"{kind} {' '.join(args)}".strip())
        finished = self.done.wait(timeout=60)
        time.sleep(0.3)
        self.send("log off")
        time.sleep(0.2)
        self.capture.close()
        self.capture = None
        self.wait_for = None
        print(f"csv: {self.capture_path}" + ("" if finished else "  (timed out waiting for the end)"))
        plot(self.capture_path)

    def loop(self):
        print("connected. `help` lists the sketch commands; !step 10 runs a logged step test; quit leaves.")
        try:
            while not self.stop:
                line = input()
                s = line.strip()
                if s in ("quit", "exit"):
                    break
                if s.startswith("!step") or s.startswith("!sweep"):
                    parts = s[1:].split()
                    self.run_logged(parts[0], parts[1:])
                    continue
                if line == " ":
                    self.ser.write(b" ")
                    continue
                self.send(s)
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            try:
                self.ser.write(b" ")  # disarm on the way out
                time.sleep(0.2)
            except serial.SerialException:
                pass
            self.stop = True
            self.session.close()
            print("\nsent SPACE (disarm). bye.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    ap.add_argument("--out", default=os.path.expanduser("~/mrider_bench_logs"), help="folder for session logs, CSV and PNG")
    ap.add_argument("--plot", default=None, help="only plot an existing CSV")
    a = ap.parse_args()
    if a.plot:
        plot(a.plot)
        return
    Console(a.port or find_port(), a.out).loop()


if __name__ == "__main__":
    main()
