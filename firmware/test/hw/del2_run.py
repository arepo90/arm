#!/usr/bin/env python3
"""Talk to del2 from a script: send commands at set times, print its messages and a compact status.

    python3 test/hw/del2_run.py [--until REGEX] [--raw FILE] <seconds> ["<t> <command>" ...]

    python3 test/hw/del2_run.py 3                                  # just listen (banner, last homeall)
    python3 test/hw/del2_run.py 4 "0 free" "0.3 save" "2 enable"   # timed commands
    python3 test/hw/del2_run.py --until "homeall: done" 300 "0 homeall"

Prints every '#', OK, ERR, P and CAL line (not the help), and once a second a line per servo: link
(L), hc_mode (m), angle -> target in deg, volts, plus the elbow (hall_pct, following), homing and
check bits. --until stops at the first line matching REGEX; --raw keeps every line received
(S, L, everything) as "<host s> <line>", and every line sent as "<host s> > <line>". Finds the Teensy by its
/dev/serial/by-id name, else /dev/ttyACM0. If the USB link drops (motor current upsets it while the
servos drive), it waits for the port and goes on: del2 keeps running meanwhile. Holds the port while
it runs: close other consoles first.
"""
import glob
import re
import sys
import time

import serial

args = sys.argv[1:]
until = raw_file = None
while args[:1] in (["--until"], ["--raw"]):
    if args[0] == "--until":
        until = re.compile(args[1])
    else:
        raw_file = open(args[1], "w", buffering=1)
    args = args[2:]
dur = float(args[0])
plan = sorted((float(a.split(" ", 1)[0]), a.split(" ", 1)[1]) for a in args[1:])
skip = ("# One", "# enable", "# grab", "# cal [", "# homeall [", "# park", "# pose <", "# word <", "# voice on|",
        "# set <", "# info |", "# del2:")


def open_port(deadline):
    while time.time() < deadline:
        try:
            return serial.Serial((glob.glob("/dev/serial/by-id/*Teensy*") or ["/dev/ttyACM0"])[0], timeout=0.02)
        except (serial.SerialException, OSError):
            time.sleep(0.2)
    sys.exit("no Teensy")


t0 = time.time()
s = open_port(t0 + 10)
buf = b""
i = 0
last = -9.0
done = False
while not done and time.time() - t0 < dur:
    now = time.time() - t0
    try:
        while i < len(plan) and plan[i][0] <= now:
            s.write((plan[i][1] + "\n").encode())
            print(f"{now:6.1f} > {plan[i][1]}", flush=True)
            if raw_file:
                raw_file.write(f"{now:.3f} > {plan[i][1]}\n")
            i += 1
        buf += s.read(65536)
    except (serial.SerialException, OSError):
        print(f"{now:6.1f} (USB link dropped; reconnecting)", flush=True)
        s.close()
        s = open_port(t0 + dur)
        buf = b""
        continue
    *lines, buf = buf.split(b"\n")
    for raw in lines:
        line = raw.decode(errors="replace").rstrip()
        t = time.time() - t0
        if raw_file:
            raw_file.write(f"{t:.3f} {line}\n")
        if line.startswith(("#", "OK", "ERR", "P ", "CAL")) and not line.startswith(skip):
            print(f"{t:6.1f} {line[:240]}", flush=True)
        elif line.startswith("S ") and t - last >= 1.0:
            last = t
            p = line.split()
            kv = dict(x.split("=", 1) for x in p if "=" in x)
            sv = []
            for g in p[4:7]:
                f = g.split(",")
                sv.append(f"M{f[0]} L{f[1]} m{f[2]:>2} {int(f[4]) / 100:6.1f}->{int(f[5]) / 100:6.1f} {int(f[12]) / 10}V")
            print(f"{t:6.1f}   " + " | ".join(sv) + f" | hall {kv.get('hall_pct')} follow {kv.get('hall_follow')}"
                  f" homing {kv.get('homing')} check {kv.get('check')}", flush=True)
        if until and until.search(line):
            done = True
s.close()
