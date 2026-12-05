"""Compares two ab_session.py logs (the Arduino del2 and this firmware): the messages each printed,
when (from the command that caused them), the cycle timing, and the logged trajectories (L lines,
which the scripts in ../teensy/scripts parse the same way). Writes a plot next to the first log.

    python3 ab_compare.py <arduino.log> <bare.log>
"""
import os
import re
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

NOISE = ("S ", "L ", "# del2:", "# One", "# enable", "# grab", "# cal", "# homeall [", "# park", "# pose <",
         "# word", "# voice on|", "# set ", "# info |", "OK ")


def load(path):
    rows = []
    for line in open(path):
        t, _, text = line.rstrip("\n").strip().partition(" ")
        rows.append((float(t), text))
    return rows


def segments(rows):
    """Messages grouped by the command before them; times from that command."""
    seg, out, t0 = "boot", {}, rows[0][0]
    for t, text in rows:
        if text.startswith("> "):
            seg, t0 = text[2:], t
            out.setdefault(seg, [])
            continue
        if text.startswith(NOISE) or not text:
            continue
        out.setdefault(seg, []).append((round(t - t0, 1), re.sub(r"\d+ us|\d+\.\d+ %|\d+ mA|\d+ C,", "#", text)))
    return out


def logs(rows):
    """L lines after 'log 25': time from the first one, per servo (mode, deg, ramp deg)."""
    out = []
    for t, text in rows:
        if text.startswith("L "):
            f = text.split()
            out.append((int(f[1]) / 1e6, [tuple(int(x) for x in s.split(",")[:3]) for s in f[2:5]]))
    t0 = out[0][0] if out else 0
    return [(t - t0, s) for t, s in out]


a, b = load(sys.argv[1]), load(sys.argv[2])
sa, sb = segments(a), segments(b)
same = 0
for key in sa:
    ma, mb = [m for _, m in sa[key]], [m for _, m in sb.get(key, [])]
    if ma == mb:
        same += 1
        continue
    print(f"--- after {key!r}:")
    for x in sorted(set(ma) | set(mb)):
        print(f"   {'A' if x in ma else ' '}{'B' if x in mb else ' '} {x[:150]}")
print(f"{same} of {len(sa)} steps printed the same messages (A = Arduino, B = bare metal; numbers that vary masked)")

for name, rows in (("arduino", a), ("bare", b)):
    infos = [text for _, text in rows if text.startswith("# del2 v1,") or text.startswith("# voice on")]
    print(f"{name:8}", " | ".join(infos[-2:]))

la, lb = logs(a), logs(b)
fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
worst = 0
for i in range(3):
    for rows, label, style in ((la, "Arduino", "-"), (lb, "bare metal", "--")):
        ax[i].plot([t for t, _ in rows], [s[i][1] / 100 for _, s in rows], style, label=label)
    ax[i].plot([t for t, _ in la], [s[i][2] / 100 for _, s in la], ":", color="gray", label="target (Arduino)")
    ax[i].set_ylabel(f"M{i + 1} deg")
    n = min(len(la), len(lb))
    worst = max([worst] + [abs(la[k][1][i][1] - lb[k][1][i][1]) / 100 for k in range(n)])
ax[0].legend()
ax[2].set_xlabel("s from the first L line")
fig.tight_layout()
png = os.path.join(os.path.dirname(sys.argv[1]), "ab.png")
fig.savefig(png, dpi=90)
print(f"L lines: {len(la)} / {len(lb)}; largest angle difference at the same sample {worst:.1f} deg; plot {png}")
