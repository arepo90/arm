"""Repeats a grab with nothing in the hand (tendons off) to see how often each finger reports a
contact at its closed limit, and samples the voice CPU figure with the servos driven. Run it on
each firmware right after flashing; it stops autostart first. Moves the servos.

    python3 ab_grab.py <rounds>
"""
import glob
import re
import sys
import time

import serial

while not glob.glob("/dev/ttyACM*"):
    time.sleep(0.05)
time.sleep(0.3)
s = serial.Serial(sorted(glob.glob("/dev/ttyACM*"))[0], timeout=0.05)


def run(cmd, wait):
    s.write(cmd.encode() + b"\n")
    end, text = time.time() + wait, b""
    while time.time() < end:
        text += s.read(65536)
    return [l for l in text.decode(errors="replace").splitlines() if not l.startswith("S ")]


run("stop", 1)
run("zero", 1)
run("enable", 2)
contacts, cpu = [0, 0, 0], []
for r in range(int(sys.argv[1])):
    lines = run("grab", 9)
    for i in range(3):
        contacts[i] += any(l.startswith(f"# M{i + 1} contact") for l in lines)
    for l in run("info", 1.5) + run("info", 1.5):
        m = re.search(r"CPU ([\d.]+) %", l)
        if m:
            cpu.append(float(m.group(1)))
    run("move 1 0", 0), run("move 2 0", 0), run("move 3 0", 5)
run("free", 1)
print("contact reported (M1, M2, M3) in", sys.argv[1], "grabs:", contacts, "| voice CPU with servos driven:", cpu)
