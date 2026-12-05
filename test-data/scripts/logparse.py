"""Parse del2 session logs (test/hw/del2_run.py --raw): L lines (log n) and S lines (status, 10 Hz).

L: 'L <us>' then per servo: mode,deg*100,ref deg*100,deg/s*10,mA,ref mA,duty*1000,mN*m,reg69 mA,valid
S: 'S <ms> <dropped> <overruns>' then per servo:
   id,link,mode,flags,deg*100,ref deg*100,mA,ref mA,duty*1000,torque mN*m,external mN*m,grip mN*m,V*10,C,alarm
Each line starts with the host time in s. Returns dicts of numpy arrays keyed by servo 1..3.
"""
import re
import numpy as np

L_FIELDS = ["mode", "deg", "ref", "dps", "ma", "ref_ma", "duty", "tau", "reg_ma", "valid"]
L_SCALE = [1, 100, 100, 10, 1, 1, 1000, 1000, 1, 1]
S_FIELDS = ["id", "link", "mode", "flags", "deg", "ref", "ma", "ref_ma", "duty", "tau", "ext", "grip", "volt",
            "temp", "alarm"]
S_SCALE = [1, 1, 1, 1, 100, 100, 1, 1, 1000, 1000, 1000, 1000, 10, 1, 1]


def parse(path):
    L_t, L = [], {1: [], 2: [], 3: []}
    S_t, S = [], {1: [], 2: [], 3: []}
    events = []   # (host time, text)
    for line in open(path, errors="replace"):
        parts = line.split()
        if len(parts) < 2:
            continue
        try:
            host = float(parts[0])
        except ValueError:
            continue
        kind = parts[1]
        if kind == "L" and len(parts) >= 6:
            try:
                rows = [[float(v) / s for v, s in zip(p.split(","), L_SCALE)] for p in parts[3:6]]
            except ValueError:
                continue
            if any(len(r) != len(L_FIELDS) for r in rows):
                continue
            L_t.append(int(parts[2]) / 1e6)
            for i, r in enumerate(rows):
                L[i + 1].append(r)
        elif kind == "S" and len(parts) >= 8:
            try:
                rows = [[float(v) / s for v, s in zip(p.split(","), S_SCALE)] for p in parts[5:8]]
            except ValueError:
                continue
            if any(len(r) != len(S_FIELDS) for r in rows):
                continue
            S_t.append(host)
            for i, r in enumerate(rows):
                S[i + 1].append(r)
        elif kind in ("#", ">"):
            events.append((host, " ".join(parts[1:])))
    out = {"events": events}
    if L_t:
        t = np.array(L_t)
        out["L_t"] = t - t[0]
        out["L_t_abs"] = t
        out["L"] = {k: {f: np.array(v)[:, j] for j, f in enumerate(L_FIELDS)} for k, v in L.items()}
    if S_t:
        out["S_t"] = np.array(S_t)
        out["S"] = {k: {f: np.array(v)[:, j] for j, f in enumerate(S_FIELDS)} for k, v in S.items()}
    return out


def host_offset(d):
    """Host time of the first L record, so events (host time) can be placed on the L time axis."""
    # L records are queued and printed in batches: the earliest host stamp of an L line is close to its time.
    return None
