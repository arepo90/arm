#!/usr/bin/env python3
"""The rig's screen frames as pictures: make -C test/main frames, then

    python3 test/main/frames2png.py [build/test/main/frames_new] [out dir] [frame numbers ...]

Turns the PBM dumps (the panel's raw image, 128 x 250) into PNGs as the panel shows them (rotation
1: 250 x 122), scaled x3. Default: every frame of frames_new into build/test/main/screens/.
"""
import glob
import os
import struct
import sys
import zlib

src = sys.argv[1] if len(sys.argv) > 1 else "build/test/main/frames_new"
out = sys.argv[2] if len(sys.argv) > 2 else "build/test/main/screens"
picks = [int(v) for v in sys.argv[3:]]
os.makedirs(out, exist_ok=True)


def read_pbm(path):
    d = open(path, "rb").read()
    parts = d.split(maxsplit=3)
    w, h, raw = int(parts[1]), int(parts[2]), parts[3]
    rb = (w + 7) // 8
    return [[(raw[y * rb + x // 8] >> (7 - x % 8)) & 1 for x in range(w)] for y in range(h)]


def png(path, rows, k=3):
    h, w = len(rows), len(rows[0])
    img = b"".join(b"\x00" + bytes((0 if v else 255) for v in r for _ in range(k)) for r in rows for _ in range(k))
    ch = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    open(path, "wb").write(b"\x89PNG\r\n\x1a\n" + ch(b"IHDR", struct.pack(">IIBBBBB", w * k, h * k, 8, 0, 0, 0, 0))
                           + ch(b"IDAT", zlib.compress(img)) + ch(b"IEND", b""))


files = sorted(glob.glob(src + "/*.pbm"))
for i in picks or range(len(files)):
    raw = read_pbm(files[i])
    png(f"{out}/f{i:02d}.png", [[raw[x][121 - y] for x in range(250)] for y in range(122)])
print(len(files), "frames;", len(picks or files), "written to", out)
