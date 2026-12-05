"""Talks to the del2 firmware (either build) right after it boots: stops autostart, frees the
servos, then runs the given commands and prints what they answer (status lines left out).

    python3 settings.py "get grip" "set grip 0.26" save ...
"""
import glob
import sys
import time

import serial

while not glob.glob("/dev/ttyACM*"):
    time.sleep(0.05)
time.sleep(0.3)
s = serial.Serial(sorted(glob.glob("/dev/ttyACM*"))[0], timeout=0.05)


def run(cmd, wait=0.8):
    s.write(cmd.encode() + b"\n")
    end, text = time.time() + wait, b""
    while time.time() < end:
        text += s.read(65536)
    return [l for l in text.decode(errors="replace").splitlines() if l and not l.startswith(("S ", "L "))]


banner = run("stop", 1.5)
print("\n".join(l for l in banner if l.startswith(("# del2 v1;", "# last reset"))))
run("free", 1)
for cmd in sys.argv[1:]:
    t = time.time()
    lines = run(cmd, 3 if cmd == "save" else 1)
    print(f"> {cmd}  ({time.time() - t:.1f} s)\n" + "\n".join(lines))
