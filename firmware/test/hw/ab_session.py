"""A scripted session for comparing two firmwares on the hand (the Arduino del2 and this one): records
everything the Teensy prints from right after it boots, with the PC's time, while autostart runs
and then while it runs the commands below. Moves the servos: only with the servo supply on and
nothing in the hand (tendons off, or the hand empty and free to close).

    python3 ab_session.py <log file>     right after flashing the firmware
"""
import glob
import sys
import time

import serial

STEPS = [  # (command, seconds to wait after it)
    ("info", 2), ("zero", 1), ("enable", 2), ("log 25", 1),
    ("move 1 90", 4), ("move 1 0", 4),
    ("move 2 90", 0), ("move 3 90", 4), ("move 2 0", 0), ("move 3 0", 4),
    ("grab", 12), ("hold", 2),
    ("move 1 0", 0), ("move 2 0", 0), ("move 3 0", 6),
    ("log 0", 1), ("info", 2), ("free", 2),
]

out = open(sys.argv[1], "w")
start = time.time()
while not glob.glob("/dev/ttyACM*"):
    time.sleep(0.05)
s = serial.Serial(sorted(glob.glob("/dev/ttyACM*"))[0], timeout=0.05)
buf = b""


def pump(seconds, until=None):
    global buf
    end = time.time() + seconds
    while time.time() < end:
        buf += s.read(65536)
        *lines, buf = buf.split(b"\n")
        for l in lines:
            text = l.decode(errors="replace").rstrip()
            out.write(f"{time.time() - start:8.3f} {text}\n")
            if not text.startswith(("S ", "L ")):
                print(f"{time.time() - start:7.1f} {text}", flush=True)
            if until and until in text:
                return


pump(110, until="# homeall: done")  # autostart: homeall, one finger at a time
pump(2)
for cmd, wait in STEPS:
    out.write(f"{time.time() - start:8.3f} > {cmd}\n")
    print(f"{time.time() - start:7.1f} > {cmd}", flush=True)
    s.write(cmd.encode() + b"\n")
    pump(wait)
out.close()
