"""Data figures for the final report, from the logs recorded on the hand and the weight bench.

Run: python3 make_plots.py    (writes PDF + PNG previews into ./out)
Sources (read only):
  ../logs/grip/2026-11-27_*.log                     bottle grips and free-air closes on the hand
  ../logs/torque/2026-10-30_190502/log_001.csv      current-loop steps on the weight bench (2 kg)
  ../logs/settings/settings_2026-11-30_homeall_fresh.txt   spring tables (CAL lines)
  bench fit numbers from ../logs/bench/2026-10-30_180001_bench/analysis/report.md
"""
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from logparse import parse  # noqa: E402

LOGS = os.path.join(HERE, "..", "logs")
GRIP = os.path.join(LOGS, "grip")
OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)

COL = 3.45      # IEEE column width, in
plt.rcParams.update({
    "font.family": "serif", "font.serif": ["Liberation Serif", "Times New Roman", "DejaVu Serif"],
    "mathtext.fontset": "stix", "font.size": 7.5, "axes.labelsize": 7.5, "axes.titlesize": 7.5,
    "legend.fontsize": 6.8, "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.linewidth": 0.6,
    "xtick.major.width": 0.6, "ytick.major.width": 0.6, "xtick.major.size": 2.5, "ytick.major.size": 2.5,
    "lines.linewidth": 0.9, "legend.frameon": False, "axes.spines.top": False, "axes.spines.right": False,
    "savefig.bbox": "tight", "savefig.pad_inches": 0.02, "pdf.fonttype": 42,
})
# One colour per servo (finger group), the same in every figure.
C = {1: "#1b6ca8", 2: "#d1495b", 3: "#3d8b37"}
NAME = {1: "M1 thumb", 2: "M2 index+middle", 3: "M3 ring+little"}
GREY = "#6b7785"


def save(fig, name):
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(OUT, f"{name}.{ext}"), dpi=300)
    plt.close(fig)
    print("wrote", name)


def approach_start(d):
    """L time at which the first approach (mode 6) starts: the 'close' command."""
    return min(d["L_t"][np.argmax(d["L"][k]["mode"] == 6)] for k in (1, 2, 3))


def event_times(d, key):
    """Host times of '#' messages that contain key, mapped onto the L time axis via the command times."""
    return [(t, s) for t, s in d["events"] if key in s]


# ---------------------------------------------------------------- bottle grip (Section 8)
def smooth(x, n):
    """Centred moving average over n samples (edges use the samples available)."""
    k = np.ones(n)
    return np.convolve(x, k, "same") / np.convolve(np.ones_like(x), k, "same")


def fig_bottle():
    d = parse(os.path.join(GRIP, "2026-11-27_t8_bottle_newtables.log"))
    t0 = approach_start(d)
    t = d["L_t"] - t0
    host_close = [h for h, s in d["events"] if s.startswith("> word close")][0]

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(COL, 2.65), sharex=True,
                                 gridspec_kw=dict(height_ratios=[1.3, 1], hspace=0.16))
    for k in (1, 2, 3):
        L = d["L"][k]
        a1.plot(t, L["ref"], color=C[k], lw=0.8, ls=(0, (3, 1.6)))
        a1.plot(t, L["deg"], color=C[k], lw=1.0, label=NAME[k])
        a2.plot(t, smooth(L["ref_ma"], 20) / 1000, color="k", lw=0.6, ls=(0, (3, 1.6)), zorder=3)
        a2.plot(t, smooth(L["ma"], 20) / 1000, color=C[k], lw=0.9)
    for h, s in d["events"]:
        if " contact at " in s and s.startswith("# M"):
            k = int(s[3])
            ang = float(s.split("contact at ")[1].split()[0])
            a1.plot(h - host_close, ang, marker="o", ms=3.4, mfc="white", mec=C[k], mew=0.9, zorder=5)
    labels = iter(['"close"', '"close" again', '"open"'])
    for h, s in d["events"]:
        if s.startswith("> word"):
            x = h - host_close
            for a in (a1, a2):
                a.axvline(x, color=GREY, lw=0.5, ls=":", zorder=0)
            a1.text(x + 0.2, 158, next(labels), fontsize=6.4, color="#333", va="top")
    a1.set_ylabel("pulley angle (deg)")
    a1.set_ylim(-5, 160)
    from matplotlib.lines import Line2D
    h1, l1 = a1.get_legend_handles_labels()
    a1.legend(h1 + [Line2D([], [], color="k", lw=0.8, ls=(0, (3, 1.6))),
                    Line2D([], [], color="k", lw=0, marker="o", ms=3.4, mfc="white", mew=0.9)],
              l1 + ["reference θ$_d$", "contact detected"], loc="lower center", bbox_to_anchor=(0.6, 0.0), ncol=2,
              handlelength=1.6, columnspacing=1.0, borderaxespad=0.2)
    a2.set_ylabel("motor current (A)")
    a2.set_xlabel('time from the first "close" (s)')
    a2.set_xlim(-0.8, 23.5)
    a2.set_ylim(-0.15, 1.25)
    a2.legend([Line2D([], [], color=GREY, lw=0.9), Line2D([], [], color="k", lw=0.6, ls=(0, (3, 1.6)))],
              ["measured $I$", "reference $I^*$"], loc="lower center", ncol=2,
              handlelength=1.8, borderaxespad=0.2, bbox_to_anchor=(0.56, 0.0))
    a1.text(0.0, 1.01, "(a)", transform=a1.transAxes, fontsize=7.5, fontweight="bold", va="bottom", ha="left")
    a2.text(0.0, 1.01, "(b)", transform=a2.transAxes, fontsize=7.5, fontweight="bold", va="bottom", ha="left")
    save(fig, "bottle_grip")


def bottle_table():
    """Contact angles and grip numbers per trial (printed for the report table)."""
    rows = []
    for f in ["2026-11-27_t8_bottle_newtables.log", "2026-11-27_t9_bottle_again.log"]:
        d = parse(os.path.join(GRIP, f))
        t0 = approach_start(d)
        t = d["L_t"] - t0
        r = {"file": f}
        for h, s in d["events"]:
            if " contact at " in s and s.startswith("# M"):
                r[f"c{s[3]}"] = float(s.split("contact at ")[1].split()[0])
        for k in (1, 2, 3):
            L = d["L"][k]
            for tag, (a, b) in (("light", (4.5, 7.5)), ("hard", (10, 19.5))):
                m = (t > a) & (t < b)
                r[f"{tag}{k}_eff"] = float(np.mean(2.0 * np.deg2rad(L["ref"][m] - L["deg"][m])))  # grip_k = 2
                r[f"{tag}{k}_ma"] = float(np.mean(L["ma"][m]))
                r[f"{tag}{k}_ierr"] = float(np.mean(np.abs(L["ma"][m] - L["ref_ma"][m])))
        rows.append(r)
    for r in rows:
        print(r["file"], {k: round(v, 3) for k, v in r.items() if k != "file"})
    return rows


# ---------------------------------------------------------------- weight bench current steps (Section 8)
def fig_bench_steps():
    a = np.genfromtxt(os.path.join(LOGS, "torque/2026-10-30_190502/log_001.csv"), delimiter=",",
                      names=True)
    t = a["t_s"] - a["t_s"][0]
    fig, a1 = plt.subplots(figsize=(COL, 1.55))
    a1.plot(t, smooth(a["m1_ma"], 10) / 1000, color=C[1], lw=0.9, label="measured $I$")
    a1.plot(t, a["m1_ref_ma"] / 1000, color="k", lw=0.8, ls=(0, (3, 1.6)), label="reference $I^*$", zorder=3)
    a1.axhline(0.1667 / 0.941, color=GREY, lw=0.5, ls=":")
    a1.text(36.8, 0.1667 / 0.941 + 0.008, "$mgr/k$ (2 kg)", fontsize=6.2, color=GREY, ha="right", va="bottom")
    a1.set_ylabel("motor current (A)")
    a1.set_xlabel("time (s)")
    a1.set_ylim(0, 0.42)
    a1.set_xlim(0, 37)
    a2 = a1.twinx()
    a2.spines["right"].set_visible(True)
    a2.plot(t, a["m1_deg"], color="#b8682a", lw=0.9, label="pulley angle")
    a2.set_ylabel("pulley angle (deg)", color="#b8682a")
    a2.tick_params(axis="y", colors="#b8682a")
    a2.set_ylim(-5, 130)
    for x, s in ((7.0, "0.12 N·m\nholds"), (13.5, "0.30 N·m\nlifts"), (20.2, "0.17 N·m\nholds"),
                 (26.7, "0.05 N·m\nfriction holds")):
        a1.text(x + 0.3, 0.415, s, fontsize=5.9, va="top", color="#333")
    h1, l1 = a1.get_legend_handles_labels()
    h2, l2 = a2.get_legend_handles_labels()
    a1.legend(h1 + h2, l1 + l2, loc="upper left", bbox_to_anchor=(0.0, 0.84), handlelength=1.6)
    save(fig, "bench_steps")
    for t0, t1 in ((7.3, 13), (13.5, 19.5), (20.3, 26), (26.5, 30)):
        m = (t > t0) & (t < t1)
        print("bench step", t0, "I %.0f mA, I* %.0f mA" % (a["m1_ma"][m].mean(), a["m1_ref_ma"][m].mean()))


# ---------------------------------------------------------------- spring tables vs available torque (Section 4)
def cal_tables():
    tabs = {}
    for line in open(os.path.join(LOGS, "settings/settings_2026-11-30_homeall_fresh.txt")):
        p = line.split()
        if p and p[0] == "CAL":
            k, span = int(p[1]), int(p[2]) / 100
            close = np.array([int(v) for v in p[4:20]]) / 1000
            opn = np.array([int(v) for v in p[21:37]]) / 1000
            tabs[k] = (np.linspace(0, span, 16), close, opn)
    return tabs


def fig_sizing():
    tabs = cal_tables()
    fig, ax = plt.subplots(figsize=(COL, 1.75))
    for k, (x, c, o) in tabs.items():
        ax.plot(x, c, color=C[k], lw=1.0, label=NAME[k])
        ax.plot(x, o, color=C[k], lw=0.7, ls=(0, (3, 1.6)))
    ax.axhline(1.91, color="k", lw=0.6)
    ax.text(3, 1.93, "ST3215 stall torque 1.91 N·m (19.5 kgf·cm)", fontsize=6.2, va="bottom")
    ax.axhline(0.94 * 2.0, color=GREY, lw=0.6, ls="--")
    ax.text(3, 1.85, "firmware current limit 2.0 A → 1.88 N·m", fontsize=6.2, va="top", color=GREY)
    ax.annotate("", xy=(189, 1.88), xytext=(189, 1.28),
                arrowprops=dict(arrowstyle="<->", lw=0.6, color="#333", shrinkA=0, shrinkB=0))
    ax.text(193, 1.58, "≥ 0.6 N·m\nleft for grip", fontsize=6.0, va="center")
    ax.set_xlabel("pulley angle from open (deg)")
    ax.set_ylabel("torque (N·m)")
    ax.set_xlim(0, 245)
    ax.set_ylim(-0.25, 2.15)
    from matplotlib.lines import Line2D
    h, l = ax.get_legend_handles_labels()
    ax.legend(h + [Line2D([], [], color=GREY, lw=0.7, ls=(0, (3, 1.6)))], l + ["opening (dashed)"],
              loc="upper left", bbox_to_anchor=(0.0, 0.83), handlelength=1.6)
    save(fig, "sizing")


# ---------------------------------------------------------------- bench torque constant (Section 5)
def fig_kfit():
    # Slow constant-duty lifts (report.md of the 2026-10-30 bench session): mass, motor current (A).
    m = np.array([0.5, 0.5, 1.0, 1.0, 2.0, 2.0, 2.5, 2.5])
    i = np.array([0.122, 0.114, 0.153, 0.150, 0.236, 0.233, 0.301, 0.289])
    tau = m * 9.81 * 0.0085
    A = np.vstack([i, -np.ones_like(i)]).T
    (k, f), *_ = np.linalg.lstsq(A, tau, rcond=None)
    fig, ax = plt.subplots(figsize=(COL * 0.58, 1.3))
    ax.plot(i, tau, "o", ms=3, mfc="white", mec=C[1], mew=0.9)
    xx = np.linspace(0.08, 0.33, 10)
    ax.plot(xx, k * xx - f, color="k", lw=0.8)
    ax.text(0.10, 0.215, f"$k$ = {k:.2f} N·m/A\nfriction {f:.3f} N·m", fontsize=6.2, va="top")
    ax.set_xlabel("estimated motor current (A)")
    ax.set_ylabel("load torque $mgr$ (N·m)")
    ax.set_xlim(0.08, 0.33)
    save(fig, "kfit")
    print("k fit", k, f)


# ---------------------------------------------------------------- tracking before/after recalibration (Section 7)
def fig_tracking():
    fig, ax = plt.subplots(figsize=(COL, 1.45))
    for f, lab, ls, col in (("2026-11-27_t1_free_close.log", "old spring table", (0, (3, 1.6)), GREY),
                            ("2026-11-27_t7_free_newtables.log", "new table (30°/s calibration)", "-", C[1])):
        d = parse(os.path.join(GRIP, f))
        L = d["L"][1]
        m = L["mode"] == 6
        # first approach only
        idx = np.flatnonzero(m)
        cut = idx[np.argmax(np.diff(idx) > 1)] if np.any(np.diff(idx) > 1) else idx[-1]
        sel = idx[idx <= cut]
        ax.plot(L["ref"][sel], L["deg"][sel] - L["ref"][sel], color=col, ls=ls, lw=0.9, label=lab)
    ax.axhspan(-5, 5, color="#eef2f6", zorder=0, lw=0)
    ax.text(198, -4.4, "±5° band", fontsize=6.0, color=GREY, ha="right", va="bottom")
    ax.axhline(0, color="k", lw=0.4)
    ax.set_xlabel("M1 reference angle (deg)")
    ax.set_ylabel("θ − θ$_d$ (deg)")
    ax.set_xlim(0, 200)
    ax.legend(loc="upper left", handlelength=2.2)
    save(fig, "tracking_fix")


def free_air_stats():
    for f in ("2026-11-27_t1_free_close.log", "2026-11-27_t7_free_newtables.log"):
        d = parse(os.path.join(GRIP, f))
        for k in (1, 2, 3):
            L = d["L"][k]
            m = L["mode"] == 6
            e = L["deg"][m] - L["ref"][m]
            print(f[:30], k, "mean %.1f, p5 %.1f, p95 %.1f, max|e| %.1f" % (e.mean(), *np.percentile(e, [5, 95]),
                                                                            np.abs(e).max()))


if __name__ == "__main__":
    fig_bottle()
    bottle_table()
    fig_bench_steps()
    fig_sizing()
    fig_kfit()
    fig_tracking()
    free_air_stats()
