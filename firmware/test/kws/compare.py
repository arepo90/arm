"""Streams raw 48 kHz int16 audio to the Teensy running test/hw/kws.c, collects its line per network
run, and compares them with the PC build's (pc.c): bit-identical runs, the largest probability
difference, and whether both detect the same words and wake events.

    python3 compare.py <audio.raw> <pc.txt> <teensy.txt (written)> [--port /dev/ttyACM0]
"""
import argparse
import glob
import struct
import threading
import time

import serial

p = argparse.ArgumentParser()
p.add_argument("raw"), p.add_argument("pc"), p.add_argument("out"), p.add_argument("--port")
a = p.parse_args()

data = open(a.raw, "rb").read()
data = data[: len(data) // 256 * 256]
pc = open(a.pc).read().splitlines()
ser = serial.Serial(a.port or sorted(glob.glob("/dev/ttyACM*"))[0], timeout=0.2, write_timeout=5)
time.sleep(0.5)
ser.read(10000)
got, stop = bytearray(), False


def reader():
    while not stop:
        got.extend(ser.read(65536))


th = threading.Thread(target=reader)
th.start()
start = time.time()
ser.write(b"S")
for i in range(0, len(data), 16384):
    ser.write(data[i : i + 16384])
while time.time() - start < 120 and got.count(b"\n") < len(pc):
    time.sleep(0.2)
stop = True
th.join()
te = got.decode(errors="replace").splitlines()
open(a.out, "w").write("\n".join(te) + "\n")

prob = lambda h: struct.unpack("<f", struct.pack("<I", int(h, 16)))[0]
events = lambda lines: [(l.split()[1], l.split()[2], l.split()[5]) for l in lines if l.split()[2] != "-1" or l.split()[5] != "0"]
same = sum(x == y for x, y in zip(pc, te))
worst = max((abs(prob(x) - prob(y)) for l, m in zip(pc, te) for x, y in zip(l.split()[6:], m.split()[6:])), default=0)
ok = len(te) == len(pc) and events(te) == events(pc)
print(f"{len(te)} network runs in {time.time() - start:.1f} s ({len(pc)} on the PC); {same} bit-identical, "
      f"largest probability difference {worst:.4f}")
print(f"{'ok  ' if ok else 'FAIL'} the same {len(events(pc))} detections and wake events (run, class, event):")
for e in events(te):
    print("     ", *e)
