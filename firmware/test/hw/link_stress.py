#!/usr/bin/env python3
"""Runs test/hw/link_stress.c at each speed in turn and compares them: is I2C bus 4 (the display's
ESP32 and the hall sensor, internal pull-ups only) as reliable at 1 MHz as at 400 kHz?

    make APP=test/hw/link_stress.c upload
    python3 test/hw/link_stress.py [--port /dev/ttyACM0] [--seconds 20] [--speeds 400,1000,400] [--gap 0] [--irq]

Prints the Teensy's line a second, then a table of the runs: writes acknowledged and failed, mailbox
reads intact and failed, TMAG5273 reads right and wrong, the failures per million transactions,
bytes/s, the 'T' write's average and longest time and real bit rate, the longest transaction. --irq
runs it with del2's control cycle as a load (transfers stall mid-packet, as in the firmware). The
other half is the ESP32's count of packets it rejected (its serial log): note it before and after.
Finds the Teensy by its USB VID (16C0). If the USB link drops it waits for the port and goes on:
the run goes on in the Teensy, which prints the last run's summary again to a console that
connects. Needs pyserial. make upload brings del2 back.
"""
import argparse
import re
import sys
import time

import serial
from serial.tools import list_ports

BODY = re.compile(r"(\d+) kHz (\d+\.\d) s: writes (\d+) nack (\d+) other (\d+) \| mailbox (\d+) bad (\d+) short (\d+)"
                  r" \| tmag (\d+) bad (\d+) \| (\d+) B/s \| T (\d+)/(\d+) us eff (\d+) kHz \| max (\d+) us")
FIELDS = ("khz", "s", "w_ok", "w_nack", "w_other", "r_ok", "r_bad", "r_short", "h_ok", "h_bad", "bps", "t_avg",
          "t_max", "eff", "max")


def open_port(port, wait):
    end = time.time() + wait
    while time.time() < end:
        for p in [port] if port else [p.device for p in list_ports.comports() if p.vid == 0x16C0]:
            try:
                return serial.Serial(p, timeout=0.05)
            except (serial.SerialException, OSError):
                pass
        time.sleep(0.3)
    sys.exit("no Teensy (USB VID 16C0)")


class Link:
    def __init__(self, port):
        self.port, self.ser, self.buf = port, open_port(port, 10), b""

    def send(self, text):
        try:
            self.ser.write(text.encode() + b"\n")
        except (serial.SerialException, OSError):
            pass  # lines() reconnects

    def lines(self):
        try:
            self.buf += self.ser.read(4096)
        except (serial.SerialException, OSError):
            print("(USB link dropped; reconnecting)", flush=True)
            self.ser.close()
            self.ser, self.buf = open_port(self.port, 60), b""
            return []
        *done, self.buf = self.buf.split(b"\n")
        return [l.decode(errors="replace").strip() for l in done]


def run(link, khz, seconds, gap, irq):
    """One run at khz: its summary as a dict, or None if none came."""
    number, resend, end = None, 0.0, time.time() + seconds + 30
    while time.time() < end:
        if number is None and time.time() > resend:  # again if the replies were lost to a reconnect
            for text in (f"speed {khz}", f"gap {gap}", f"irq {'on' if irq else 'off'}", f"run {seconds}"):
                link.send(text)
            resend = time.time() + 3
        for line in link.lines():
            m = re.match(r"(?:OK run|ERR run: run|# run) (\d+)", line)
            if m and number is None:
                number = m.group(1)
            if number and line.startswith(f"= run {number} "):
                print(line, flush=True)
                m = BODY.search(line)
                return {k: float(v) if k == "s" else int(v) for k, v in zip(FIELDS, m.groups())} if m else None
            if line.startswith(("ERR", "OK run")) or line[:1].isdigit():  # and the line a second
                print(line, flush=True)
    return None


def failures(r):
    return r["w_nack"] + r["w_other"] + r["r_bad"] + r["r_short"] + r["h_bad"]


def transactions(r):
    return failures(r) + r["w_ok"] + r["r_ok"] + r["h_ok"]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", help="default: the first Teensy found")
    parser.add_argument("--seconds", type=int, default=20, help="per run (default 20)")
    parser.add_argument("--speeds", default="400,1000,400", help="kHz, in order (100, 400, 1000)")
    parser.add_argument("--gap", type=int, default=0, help="us of pause after each round (default 0)")
    parser.add_argument("--irq", action="store_true", help="with del2's control cycle as a load (1 ms of every 2)")
    args = parser.parse_args()
    speeds = [int(s) for s in args.speeds.split(",")]

    link = Link(args.port)
    link.send("stop")
    end = time.time() + 1
    while time.time() < end:
        for line in link.lines():
            if line.startswith("# link_stress"):
                print(line, flush=True)
    results = []
    for khz in speeds:
        print(f"\n---- {khz} kHz, {args.seconds} s ----", flush=True)
        results.append((khz, run(link, khz, args.seconds, args.gap, args.irq)))

    print(f"\n{'speed':>8} {'s':>6} {'writes':>8} {'nack':>5} {'other':>5} {'mailbox':>8} {'bad':>4} {'short':>5} "
          f"{'tmag':>8} {'bad':>4} {'failed':>7} {'ppm':>8} {'B/s':>8} {'T avg/max us':>13} {'eff kHz':>8} {'max us':>7}")
    for khz, r in results:
        if r is None:
            print(f"{khz:>4} kHz  no summary (the Teensy reset, or the link stayed down)")
            continue
        print(f"{r['khz']:>4} kHz {r['s']:6.1f} {r['w_ok']:8} {r['w_nack']:5} {r['w_other']:5} {r['r_ok']:8} "
              f"{r['r_bad']:4} {r['r_short']:5} {r['h_ok']:8} {r['h_bad']:4} {failures(r):7} "
              f"{failures(r) * 1e6 / max(transactions(r), 1):8.1f} {r['bps']:8} {r['t_avg']:>6}/{r['t_max']:<6} "
              f"{r['eff']:8} {r['max']:7}")
    for khz in sorted({k for k, r in results if r}):
        rs = [r for k, r in results if k == khz and r]
        print(f"{khz:>4} kHz: {sum(map(failures, rs))} failed of {sum(map(transactions, rs))} transactions")
    print("Then the ESP32's count of rejected packets (its serial log): it must not grow either.")


if __name__ == "__main__":
    main()
