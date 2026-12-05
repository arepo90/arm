#!/usr/bin/env python3
"""Why did a finger stop? Every elbow contact (hc_mode 9 -> 7) in a del2 log, with the contact rules'
quantities over the 150 ms before it: how far the target was ahead, the torque over the spring
table, how often the finger moved under 30 % of the target's speed (a stall).

    python3 test/hw/del2_run.py --raw data/elbow/<name>.log 90 "1 table" "1.5 log 5" "89.5 log 0"
    python3 test/hw/elbow_contacts.py data/elbow/<name>.log

The log needs L lines (log 5: 100 Hz) and the spring tables (CAL lines, from `table`; prepend them
from another log if they got lost in the connect burst). Contacts in free air that come early in the
stroke with the finger still moving are false; with the finger stopped near closed, the fingers
probably met each other.
"""
import sys
import numpy as np

path = sys.argv[1]
K = 0.94
tables, msgs, rows = {}, [], []
for line in open(path):
    host, _, rest = line.partition(" ")
    if rest.startswith("CAL "):
        p = rest.split()
        i = p.index("close")
        tables[int(p[1])] = (int(p[2]) / 100, [int(v) / 1000 for v in p[i + 1:i + 17]], [int(v) / 1000 for v in p[i + 18:i + 34]])
    elif rest.startswith("P k "):
        K = float(rest.split()[2])
    elif rest.startswith("# M") or rest.startswith("# hall") or rest.startswith("> ") or rest.startswith("# usb"):
        msgs.append((float(host), rest.strip()))
    elif rest.startswith("L "):
        p = rest.split()
        us = int(p[1])
        for sid, g in enumerate(p[2:5], 1):
            f = [float(v) for v in g.split(",")]
            rows.append((float(host), us, sid, int(f[0]), f[1] / 100, f[2] / 100, f[3] / 10, f[4], f[5], f[6] / 1000, f[7] / 1000, f[8], int(f[9])))
rows = np.array(rows)
print(f"{len(rows) // 3} L records, tables for {sorted(tables)}, k {K}")


def baseline_close(sid, deg):
    span, close, _ = tables[sid]
    xq = np.clip(deg / span * 15, 0, 15)
    return np.interp(xq, np.arange(16), close)


for sid in (1, 2, 3):
    r = rows[rows[:, 2] == sid]
    us = r[:, 1]
    t = (us - us[0]) * 1e-6
    t[t < 0] += 2 ** 32 * 1e-6
    mode, th, ref, w, ima, iref, duty, tau = r[:, 3], r[:, 4], r[:, 5], r[:, 6], r[:, 7], r[:, 8], r[:, 9], r[:, 10]
    ref_v = np.gradient(ref, t)
    switches = np.where((mode[:-1] == 9) & (mode[1:] == 7))[0] + 1
    print(f"\nM{sid}: {len(switches)} elbow contacts")
    for j in switches:
        k0 = max(0, j - 15)  # the 150 ms before (log 5 = every 10 ms)
        seg = slice(k0, j)
        ahead = ref[j - 1] - th[j - 1]
        excess = K * ima[seg] / 1000 - baseline_close(sid, th[seg])
        stall = w[seg] < 0.3 * ref_v[seg]
        print(f"  t {t[j]:6.2f} s  at {th[j]:6.1f} deg (target {ref[j - 1]:6.1f}, ramp {ref_v[j - 1]:5.1f} deg/s, finger {w[j - 1]:5.1f} deg/s)  "
              f"ahead {ahead:4.1f} deg; torque over table: last {1000 * excess[-1]:5.0f} mN*m, max {1000 * excess.max():5.0f}, "
              f">80 in {np.sum(excess > 0.08)}/{len(excess)} samples; stall in {stall.sum()}/{len(excess)}; duty {duty[j - 1]:.2f}")
for t0, m in msgs:
    if "contact" in m or "let go" in m or "closed" in m or "hall:" in m:
        print(f"{t0:7.2f} {m[:150]}")
