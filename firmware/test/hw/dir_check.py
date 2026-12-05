#!/usr/bin/env python3
"""Which way closes each finger, with the testbed firmware (make testbed-upload): after re-tendoning.

    python3 test/hw/dir_check.py [--port /dev/ttyACM0] [--deg 20] [1 2 3]

For each servo: the servo's own position control holds it, it turns +deg and back, then -deg and
back, and the load (register 60: the servo's own duty) at each end is printed. Closing stretches the
finger springs (load rises); unwinding only slackens the tendon (load ~0). So the direction with the
load is closing: "+" means the counts rise when it closes (del2's dir 1). The fingers close a
little: hand clear. Each servo is left free.
"""
import argparse
import glob
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("--port")
ap.add_argument("--deg", type=float, default=20)
ap.add_argument("ids", nargs="*", type=int, default=[1, 2, 3])
args = ap.parse_args()
s = serial.Serial(args.port or (glob.glob("/dev/serial/by-id/*Teensy*") or ["/dev/ttyACM0"])[0], timeout=0.02)
buf = b""
last = {}


def pump(t):
    global buf
    end = time.time() + t
    while time.time() < end:
        buf += s.read(65536)
        *lines, buf = buf.split(b"\n")
        for raw in lines:
            line = raw.decode(errors="replace").strip()
            if line.startswith("S "):
                for g in line.split()[11:14]:
                    f = g.split(",")
                    last[int(f[0])] = f
            elif line.startswith(("ERR", "# M")):
                print("   ", line)


def cmd(c, t=0.2):
    s.write((c + "\n").encode())
    pump(t)


def sample(i, t=0.4):
    loads = []
    end = time.time() + t
    while time.time() < end:
        pump(0.05)
        loads.append(int(last[i][8]))
    return sum(loads) / len(loads), int(last[i][3]) / 100


pump(1.0)
cmd("set speed 40")
for i in args.ids:
    cmd(f"pos {i}", 0.8)
    load = {}
    for sign in (1, -1):
        cmd(f"by {i} {sign * args.deg:.0f}", 1.3)
        l, pos = sample(i)
        load[sign] = abs(l)
        print(f"M{i} {'+' if sign > 0 else '-'}{args.deg:.0f} deg: at {pos:.1f} deg, load {l:+.0f}")
        cmd(f"by {i} {-sign * args.deg:.0f}", 1.3)
    cmd(f"free {i}", 0.3)
    print(f"M{i} closes toward {'+ (counts rise, dir 1)' if load[1] > load[-1] else '- (counts fall, dir -1)'}")
cmd("set speed 60")
s.close()
