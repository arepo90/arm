"""Block diagrams for the final report: system architecture (Section 3) and the control loop (Section 6).

Run: python3 make_diagrams.py   (writes PDF + PNG previews into ./out)
Coordinates are in inches; both figures are drawn at the IEEE text width (7.16 in), so fonts print at size.
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)

plt.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Liberation Sans", "Nimbus Sans", "DejaVu Sans"],
                     "mathtext.fontset": "stixsans", "font.size": 6.8, "pdf.fonttype": 42})

INK = "#1f2933"
PWR = "#9b2226"
FB = "#1b6ca8"       # feedback paths
FILL = {"user": "#f4f5f7", "sense": "#dbe9f6", "proc": "#eceff3", "ctrl": "#dcefe3", "plant": "#fbe7d3",
        "mon": "#ece2f3", "pwr": "#f6e0de", "mcu": "#fafbfc", "group": "#fdf5ec", "inner": "#fbefe0",
        "outer": "#e3eefa"}
EDGE = {"user": "#6b7785", "sense": "#3b6e9e", "proc": "#6b7785", "ctrl": "#2f7a4f", "plant": "#b8682a",
        "mon": "#7d4f96", "pwr": PWR, "mcu": "#6b7785", "group": "#b8682a", "inner": "#c0782b",
        "outer": "#3b6e9e"}
LW = 0.8


class Canvas:
    def __init__(self, w, h):
        self.fig = plt.figure(figsize=(w, h), dpi=300)
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, w)
        self.ax.set_ylim(0, h)
        self.ax.axis("off")

    def box(self, x, y, w, h, title, body=None, kind="proc", tsize=7.0, bsize=6.3, weight="bold", lw=LW):
        """Rounded block, (x, y) = lower-left; title and body centred as one block."""
        self.ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.04", linewidth=lw,
                                         edgecolor=EDGE[kind], facecolor=FILL[kind], zorder=1))
        lines_t = title.count("\n") + 1
        lines_b = (body.count("\n") + 1) if body else 0
        ht = lines_t * tsize * 1.18 / 72
        hb = lines_b * bsize * 1.18 / 72
        gap = 0.015 if body else 0
        top = y + h / 2 + (ht + hb + gap) / 2
        self.ax.text(x + w / 2, top, title, ha="center", va="top", fontsize=tsize, fontweight=weight, color=INK,
                     linespacing=1.05, zorder=3)
        if body:
            self.ax.text(x + w / 2, top - ht - gap, body, ha="center", va="top", fontsize=bsize, color=INK,
                         linespacing=1.12, zorder=3)
        return (x, y, w, h)

    def frame(self, x, y, w, h, title, kind, sub=None, ls="-", tsize=7.2, align="center"):
        self.ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.06", linewidth=LW,
                                         edgecolor=EDGE[kind], facecolor=FILL[kind], linestyle=ls, zorder=0))
        tx = x + w / 2 if align == "center" else x + 0.07
        self.ax.text(tx, y + h - 0.05, title, ha=align, va="top", fontsize=tsize, fontweight="bold", color=INK,
                     zorder=3)
        if sub:
            self.ax.text(tx, y + h - 0.05 - tsize * 1.25 / 72, sub, ha=align, va="top", fontsize=6.2, color=INK,
                         zorder=3)

    def path(self, pts, color=INK, dashed=False, arrow=True, lw=LW, head=6.5):
        kw = dict(color=color, linewidth=lw, solid_capstyle="butt", solid_joinstyle="miter", zorder=2)
        if dashed:
            kw.update(dashes=(3.0, 1.8), dash_capstyle="butt")
        xs, ys = map(list, zip(*pts))
        if arrow:
            (xa, ya), (xb, yb) = pts[-2], pts[-1]
            d = ((xb - xa) ** 2 + (yb - ya) ** 2) ** 0.5
            k = min(0.05, d * 0.5) / d
            xm, ym = xb - (xb - xa) * k, yb - (yb - ya) * k
            self.ax.plot(xs[:-1] + [xm], ys[:-1] + [ym], **kw)
            self.ax.add_patch(FancyArrowPatch((xm, ym), (xb, yb), arrowstyle="-|>", mutation_scale=head, linewidth=lw,
                                              color=color, shrinkA=0, shrinkB=0, zorder=2))
        else:
            self.ax.plot(xs, ys, **kw)

    def label(self, x, y, s, ha="center", va="bottom", color=INK, style="italic", size=6.2, weight="normal",
              bg=False):
        t = self.ax.text(x, y, s, ha=ha, va=va, fontsize=size, color=color, style=style, linespacing=1.1, zorder=4,
                         fontweight=weight)
        if bg:
            t.set_bbox(dict(facecolor="white", edgecolor="none", pad=0.6))

    def dot(self, x, y, color=PWR):
        self.ax.add_patch(plt.Circle((x, y), 0.018, facecolor=color, edgecolor="none", zorder=3))

    def sum(self, x, y, r=0.075, signs=()):
        self.ax.add_patch(plt.Circle((x, y), r, facecolor="white", edgecolor=INK, linewidth=LW, zorder=3))
        self.ax.text(x, y - 0.004, "Σ", ha="center", va="center", fontsize=7, color=INK, zorder=4)
        for s, (dx, dy) in signs:
            self.ax.text(x + dx, y + dy, s, ha="center", va="center", fontsize=7, color=INK, zorder=4,
                         fontweight="bold")

    def save(self, name):
        for ext in ("pdf", "png"):
            self.fig.savefig(os.path.join(OUT, f"{name}.{ext}"), dpi=300, facecolor="white")
        plt.close(self.fig)
        print("wrote", name)


# ======================================================================= architecture (Section 3)
def architecture():
    W, H = 7.16, 3.05
    c = Canvas(W, H)

    # ---- inputs (left)
    ix, iw, ih = 0.04, 1.22, 0.40
    c.label(ix + iw / 2, H - 0.06, "User intent (inputs)", va="top", style="normal", weight="bold", size=7.0)
    ins = [("Voice", "I²S MEMS microphone\nSEN0526", 2.38),
           ("Elbow bend", "magnet + 3-D hall sensor\nTMAG5273 (I²C)", 1.88),
           ("Muscle clench", "dry-electrode EMG\nmodule (analog, ADC)", 1.38)]
    for title, body, y in ins:
        c.box(ix, y, iw, ih, title, body, "sense")

    # ---- Teensy (centre)
    tx, ty, tw, th = 1.50, 1.12, 2.62, H - 1.12 - 0.04
    c.frame(tx, ty, tw, th, "Teensy 4.1  (Cortex-M7, 151 MHz, bare-metal C)", "mcu", tsize=7.0)
    px, pw = tx + 0.08, 1.06
    c.box(px, 2.38, pw, 0.40, "Keyword spotting", "log-mel + int8 CNN,\nevery 160 ms", "proc", bsize=6.0)
    c.box(px, 1.88, pw, 0.40, "Elbow closure", "|B| → 0–100 %,\n30 ms low-pass, 100 Hz", "proc", bsize=6.0)
    c.box(px, 1.38, pw, 0.40, "Clench detector", "low-pass + two\nthresholds (hysteresis)", "proc", bsize=6.0)
    for _, _, y in ins:
        c.path([(ix + iw, y + ih / 2), (px, y + ih / 2)])
    lx, lw_ = px + pw + 0.20, 1.20
    c.box(lx, 2.12, lw_, 0.66, "Command logic", "voice > EMG > elbow;\nopen / close / point /\nhold / stop", "ctrl",
          bsize=6.0)
    c.box(lx, 1.20, lw_, 0.74, "Grasp controller ×3", "500 Hz: impedance\n(θ, ω) → current PI\n→ PWM duty; contact\n"
          "detection; safety", "ctrl", bsize=6.0)
    xm = px + pw + 0.10
    for y in (2.58, 2.08):
        c.path([(px + pw, y), (lx, y if y > 2.12 else 2.20)])
    c.path([(px + pw, 1.58), (lx, 1.58)])
    c.path([(lx + lw_ / 2, 2.12), (lx + lw_ / 2, 1.94)])
    c.label(lx + lw_ / 2 + 0.05, 2.03, "targets", ha="left", va="center", size=5.8)

    # ---- servos (right)
    sx, sw = 4.50, 1.20
    c.frame(sx, 1.12, sw, th, "3 × ST3215 servos", "group", sub="7.4 V, 1:345 gear")
    lanes = [2.42, 1.95, 1.48]
    for i, yc in enumerate(lanes):
        c.box(sx + 0.07, yc - 0.19, sw - 0.14, 0.38, f"M{i + 1}", "DC motor + driver,\nencoder, current", "plant",
              tsize=6.8, bsize=5.9)
    # bus: duty out, feedback back
    yb, yf = 1.76, 1.36
    c.path([(lx + lw_, yb), (sx, yb)])
    c.label((lx + lw_ + sx) / 2, yb + 0.02, "PWM duty", size=6.0)
    c.path([(sx, yf), (lx + lw_, yf)], color=FB, dashed=True)
    c.label((lx + lw_ + sx) / 2, yf - 0.02, "θ, I, V", va="top", color=FB, size=6.0)
    c.label((lx + lw_ + sx) / 2, 1.56, "1 Mbps\nhalf-duplex", va="center", size=5.7, color="#52606d")

    # ---- mechanism (far right)
    mx, mw = 5.88, 1.24
    c.frame(mx, 1.12, mw, th, "Tendon hand", "plant", sub="pulley → tendon → finger")
    for i, (yc, name) in enumerate(zip(lanes, ["Thumb", "Index + middle", "Ring + little"])):
        c.box(mx + 0.07, yc - 0.15, mw - 0.14, 0.30, name, None, "plant", tsize=6.6, weight="normal")
        c.path([(sx + sw - 0.07, yc), (mx + 0.07, yc)])

    # ---- display / phone (below the Teensy)
    dx, dy, dw, dh = 1.50, 0.50, 1.50, 0.46
    c.box(dx, dy, dw, dh, "E-ink display + ESP32", "battery, hand state,\nfinger bars (I²C frames)", "mon",
          bsize=6.0)
    c.path([(dx + 0.75, ty), (dx + 0.75, dy + dh)])
    c.label(dx + 0.80, (ty + dy + dh) / 2, "I²C", ha="left", va="center", size=6.0)
    c.box(0.04, dy, 1.22, dh, "Phone app (optional)", "tuning, graphs,\nremote commands", "user", bsize=6.0)
    c.path([(1.26, dy + dh / 2), (dx, dy + dh / 2)])
    c.path([(dx, dy + dh / 2 - 0.08), (1.26, dy + dh / 2 - 0.08)], color=FB, dashed=True)
    c.label(1.38, dy + dh / 2 + 0.02, "BLE", size=6.0)
    c.label(0.65, dy - 0.03, "+ vibration cue from the servos\n(start-up, low battery)", va="top", size=5.8,
            style="italic", color="#52606d")

    # ---- power (bottom right)
    by = 0.30
    c.box(5.88, by - 0.22, 1.24, 0.44, "2S LiPo 7.4 V", "2200 mAh, BMS", "pwr", tsize=6.8, bsize=6.0)
    c.box(5.12, by - 0.11, 0.55, 0.22, "10 A fuse", None, "pwr", tsize=6.3, weight="normal")
    c.path([(5.88, by), (5.67, by)], color=PWR, lw=0.9)
    xr = 4.95
    c.path([(5.12, by), (xr, by)], color=PWR, arrow=False, lw=0.9)
    c.dot(xr, by)
    c.path([(xr, by), (xr, 1.12)], color=PWR, lw=0.9)
    c.label(xr + 0.05, 0.75, "7.4 V servo rail", ha="left", va="center", color=PWR, size=6.0)
    c.box(3.95, by - 0.13, 0.70, 0.26, "PTC 1.5 A", None, "pwr", tsize=6.3, weight="normal")
    c.path([(xr, by), (4.65, by)], color=PWR, lw=0.9)
    c.box(3.20, 0.36, 0.60, 0.22, "buck 5 V", None, "pwr", tsize=6.2, weight="normal")
    c.box(3.20, 0.06, 0.60, 0.22, "buck 3.3 V", None, "pwr", tsize=6.2, weight="normal")
    c.path([(3.95, by), (3.87, by)], color=PWR, arrow=False, lw=0.9)
    c.path([(3.87, 0.17), (3.87, 0.47)], color=PWR, arrow=False, lw=0.9)
    c.dot(3.87, by)
    c.path([(3.87, 0.47), (3.80, 0.47)], color=PWR, lw=0.9)
    c.path([(3.87, 0.17), (3.80, 0.17)], color=PWR, lw=0.9)
    c.path([(3.50, 0.58), (3.50, 1.12)], color=PWR, lw=0.9)
    c.label(3.55, 0.85, "5 V → VIN", ha="left", va="center", color=PWR, size=6.0)
    c.path([(3.20, 0.17), (3.10, 0.17)], color=PWR, arrow=False, lw=0.9)
    c.label(3.07, 0.17, "3.3 V sensors", ha="right", va="center", color=PWR, size=6.0)

    # ---- legend
    lx0, ly0 = 5.15, 0.97
    for i, (name, kw) in enumerate([("signal", {}), ("feedback", dict(color=FB, dashed=True)),
                                    ("power", dict(color=PWR, lw=0.9))]):
        x = lx0 + i * 0.66
        c.path([(x, ly0), (x + 0.22, ly0)], **kw)
        c.label(x + 0.26, ly0, name, ha="left", va="center", style="normal", size=6.0)
    c.save("architecture")


# ======================================================================= control loop (Section 6)
def control(ff=True):
    """ff=False: the inner loop drawn as a plain PI (presentation version, control_loop_pi)."""
    W, H = 7.16, 1.66
    c = Canvas(W, H)
    yc = 1.02                        # main signal line
    bh = 0.56

    # outer and inner loop shading
    c.frame(0.90, 0.04, 2.62, 1.58, "Outer loop: position / impedance", "outer", align="left", tsize=6.8)
    c.frame(3.62, 0.04, 1.86, 1.58, "Inner loop: motor current", "inner", align="left", tsize=6.8)

    c.box(0.02, yc - 0.30, 0.74, 0.60, "Grasp logic", "ramp to target;\ncontact → θ$_d$ =\nθ$_c$ + grip/K$_g$",
          "ctrl", tsize=6.6, bsize=5.8)
    c.path([(0.76, yc), (1.08, yc)])
    c.label(0.90, yc + 0.03, "θ$_d$, ω$_d$", size=6.2, style="normal")
    c.sum(1.16, yc, signs=[("+", (-0.13, -0.09)), ("−", (0.09, -0.13))])
    c.box(1.36, yc - bh / 2, 1.42, bh, "Impedance law", "τ* = K(θ$_d$−θ) + B(ω$_d$−ω)\n+ τ$_{spring}$(θ)  [+ ∫ when holding]",
          "outer", tsize=6.8, bsize=6.0)
    c.path([(1.24, yc), (1.36, yc)], arrow=False)
    c.box(2.95, yc - 0.20, 0.45, 0.40, "÷ k", "clamp", "outer", tsize=6.8, bsize=5.6)
    c.path([(2.78, yc), (2.95, yc)])
    c.label(2.865, yc + 0.03, "τ*", size=6.2, style="normal")
    c.path([(3.40, yc), (3.78, yc)])
    c.label(3.58, yc + 0.03, "I*", size=6.2, style="normal")
    c.sum(3.86, yc, signs=[("+", (-0.13, -0.09)), ("−", (0.09, -0.13))])
    if ff:
        c.box(4.04, yc - bh / 2, 1.34, bh, "PI + motor model", "u = (R I* + K$_e$ω)/V\n+ K$_p$e + K$_i$∫e", "inner",
              tsize=6.8, bsize=6.0)
    else:
        c.box(4.04, yc - bh / 2, 1.34, bh, "PI controller", "u = K$_p$e + K$_i$∫e", "inner", tsize=6.8, bsize=6.0)
    c.path([(3.94, yc), (4.04, yc)], arrow=False)
    c.path([(5.38, yc), (5.66, yc)])
    c.label(5.52, yc + 0.03, "u", size=6.2, style="normal")
    c.box(5.66, yc - bh / 2, 0.70, bh, "ST3215", "DC motor,\n1:345 gear", "plant", tsize=6.8, bsize=5.8)
    c.path([(6.36, yc), (6.50, yc)])
    c.box(6.50, yc - bh / 2, 0.64, bh, "Tendon +\nfinger", "springs,\nobject", "plant", tsize=6.4, bsize=5.8)

    # feedback: current (inner), angle and speed (outer)
    yi, yo = 0.36, 0.16
    c.path([(6.0, yc - bh / 2), (6.0, yi), (3.86, yi), (3.86, yc - 0.075)], color=FB, dashed=True)
    if ff:
        c.label(3.93, yi + 0.03, "I = supply current ÷ duty\n(motor model below 6 % duty)", ha="left", size=5.9,
                color=FB)
    else:
        c.label(3.93, yi + 0.03, "current feedback (I)", ha="left", size=6.2, color=FB)
    c.path([(6.82, yc - bh / 2), (6.82, yo), (1.16, yo), (1.16, yc - 0.075)], color=FB, dashed=True)
    if ff:
        c.label(2.22, yo + 0.02, "θ: 12-bit encoder (0.09°);  ω: Δθ over 16 ms, low-passed", size=5.9, color=FB)
    else:
        c.label(1.24, yo + 0.02, "position feedback (θ, ω)", ha="left", size=6.2, color=FB)
    c.save("control_loop" if ff else "control_loop_pi")


# ======================================================================= reference mission (Section 2)
def mission():
    W = 3.45
    rows = [("Command", "user", "The user bends the elbow, clenches, or says\n\u201ccomputer, close\u201d: each finger gets a target."),
            ("Approach", "ctrl", "Targets ramp closed at 35\u00b0/s: the outer loop\ntracks the ramp, the inner loop sets the current."),
            ("Contact", "ctrl", "A stall, or the finger lagging 5.7\u00b0 more than\nin free air: the contact angle $\\theta_c$ is kept."),
            ("Grip", "ctrl", "Target set past the contact, $\\theta_d=\\theta_c+\\tau_g/K_g$: light\n0.15 N\u00b7m; a second \u201cclose\u201d: firm, 0.8 N\u00b7m."),
            ("Lift and hold", "user", "The user lifts the arm; the loops hold the grip.\nIf the finger creeps in, the grip rises."),
            ("Release", "user", "\u201cOpen\u201d, a clench, or a straight elbow: targets\nramp open at 60\u00b0/s; the springs open the hand.")]
    rh, gap = 0.40, 0.11
    H = len(rows) * rh + (len(rows) - 1) * gap + 0.04
    c = Canvas(W, H)
    for i, (name, kind, text) in enumerate(rows):
        y = H - 0.02 - (i + 1) * rh - i * gap
        c.box(0.02, y, 0.86, rh, f"{i + 1}. {name}", kind=kind, tsize=6.9)
        c.box(0.98, y, W - 1.0, rh, text, kind="mcu", tsize=6.3, weight="normal")
        c.path([(0.88, y + rh / 2), (0.98, y + rh / 2)], arrow=False)
        if i:
            c.path([(0.45, y + rh + gap), (0.45, y + rh)], head=5)
    c.save("mission")


if __name__ == "__main__":
    architecture()
    control()
    control(ff=False)
    mission()
