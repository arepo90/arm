#!/usr/bin/env python3
"""Terminal UI for the testbed firmware (testbed/testbed.c): every reading, and moving a servo by hand.

    python3 testbed/testbed.py [--port PATH] [--record] [--sim]

The protocol, the views and the keys are in testbed/README.md. Finds the Teensy by USB VID 16C0
(else /dev/ttyACM0) and reopens the port when it goes away (flashing); --sim starts testbed/sim.py
and talks to it instead. Recordings (r, --record) go to data/testbed/<date_time>.log. Needs pyserial.
"""
import argparse
import collections
import curses
import datetime
import locale
import math
import os
import queue
import subprocess
import sys
import threading
import time
from pathlib import Path

import serial
from serial.tools import list_ports

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "data" / "testbed"
PJRC_VID = 0x16C0
FPS = 16
HISTORY_S = 125  # plot history kept, s

S_HEAD = "ms cyc_avg cyc_max overruns dropped chip_c10 loops emg_avg emg_min emg_max".split()
SERVO = ("id online ctl pos target ref vel duty load ma volts temp status moving torque mode goal goal_speed "
         "torque_limit hc_mode i_ref i_meas tau wave reads fails native").split()
LOG = "ctl pos target ref duty ma i_meas".split()
H_FIELDS = "ms found x y z temp_c10 reads errors version".split()
A_FIELDS = "ms rms_l rms_r peak noise dropped voice_on awake cpu infer_us".split()
V_FIELDS = "ms snr detected score event".split()
D_FIELDS = "ms answering error content frame ok failed packets pkt_max since busy".split()

CTL = ["free", "pos", "duty", "imp"]
HC_MODES = ["off", "hold", "open", "home", "torque", "cal", "approach", "grip", "release", "track", "find"]
WAVES = ["off", "sine", "square", "triangle"]
EVENTS = ["", "wake", "command", "ignored", "timeout"]
LABELS = ["silence", "unknown", "zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine",
          "computer", "open", "close", "hold", "release", "point", "rest", "stop"]
CONTENT = ["off", "live", "pattern"]
WIRE_ERRORS = {0: "ok", 2: "NACK address", 3: "NACK data", 4: "bus stuck"}
STATUS_BITS = [(1, "V"), (2, "S"), (4, "T"), (8, "C"), (32, "O")]
SEL = ["1", "2", "3", "all"]
STEPS = [0.5, 1, 5, 10, 45, 90]
WINDOWS = [10, 30, 120]
VIEWS = ["Main", "Voice", "Plot", "Registers", "Display", "Settings"]
MAIN, VOICE, PLOT, REGISTERS, DISPLAY, SETTINGS = range(6)

BAUDS = ["1M", "500k", "250k", "128k", "115200", "76800", "57600", "38400"]
REG_MODES = ["position", "speed", "pwm", "step"]


def w16(b, i):
    return b[i] | b[i + 1] << 8


def sign_magnitude(v, bit):
    return -(v & ((1 << bit) - 1)) if v >> bit & 1 else v


# Registers 0..39 as the R line gives them: (address and name, value as text)
REGS = [
    ("0  firmware version", lambda b: f"{b[0]}.{b[1]}"),
    ("3  model", lambda b: str(w16(b, 3))),
    ("5  id", lambda b: str(b[5])),
    ("6  baud", lambda b: BAUDS[b[6]] if b[6] < len(BAUDS) else str(b[6])),
    ("7  return delay", lambda b: f"{b[7] * 2} µs"),
    ("8  response level", lambda b: str(b[8])),
    ("9  min angle", lambda b: str(w16(b, 9))),
    ("11 max angle", lambda b: str(w16(b, 11))),
    ("13 temperature limit", lambda b: f"{b[13]} C"),
    ("14 max voltage", lambda b: f"{b[14] / 10:.1f} V"),
    ("15 min voltage", lambda b: f"{b[15] / 10:.1f} V"),
    ("16 max torque", lambda b: f"{w16(b, 16) / 10:.1f} %"),
    ("18 phase", lambda b: f"0x{b[18]:02X}"),
    ("19 unload conditions", lambda b: f"0x{b[19]:02X}"),
    ("20 LED alarm", lambda b: f"0x{b[20]:02X}"),
    ("21 P", lambda b: str(b[21])),
    ("22 D", lambda b: str(b[22])),
    ("23 I", lambda b: str(b[23])),
    ("24 min force", lambda b: str(w16(b, 24))),
    ("26 dead zone cw", lambda b: str(b[26])),
    ("27 dead zone ccw", lambda b: str(b[27])),
    ("28 protection current", lambda b: f"{w16(b, 28)} = {w16(b, 28) * 6.5:.0f} mA"),
    ("30 resolution", lambda b: str(b[30])),
    ("31 offset", lambda b: str(sign_magnitude(w16(b, 31), 11))),
    ("33 mode", lambda b: REG_MODES[b[33]] if b[33] < len(REG_MODES) else str(b[33])),
    ("34 protective torque", lambda b: f"{b[34]} %"),
    ("35 protection time", lambda b: f"{b[35] * 10} ms"),
    ("36 overload torque", lambda b: f"{b[36]} %"),
    ("37 speed P", lambda b: str(b[37])),
    ("38 overcurrent time", lambda b: f"{b[38] * 10} ms"),
    ("39 speed I", lambda b: str(b[39])),
]

HELP = [
    "F1 main  F2 voice  F3 plot  F4 servo registers  F5 display  F6 settings",
    "Tab / Shift-Tab  next / previous view",
    "",
    "←/→ or 1 2 3 a   select the servo (or all)",
    "↑/↓, PgUp/PgDn   target ± step, ± 10 steps (pos or imp)",
    "s                step: 0.5 1 5 10 45 90°",
    "g or Enter       command line with 'go <servo> '",
    ":                empty command line",
    "f  p  i          free / pos / imp, the selected servo",
    "d  w  z          'duty <servo> ', 'wave <servo> sine 30 2', zero",
    "space            stop everything (stop)",
    "x                free everything (free)",
    "r                recording on / off",
    "c                clear the messages",
    "[  ]  t          plot window 10 s / 30 s / 2 min",
    "b                reset the hall's min/max |B|",
    "q                quit (asks)",
    "",
    "Command line: ←/→ Home End edit, ↑/↓ history, Enter sends, Esc cancels.",
    "Local: :q quit, :rec recording, :reset hall min/max ('help' asks the Teensy)",
    "Status bits: V voltage S sensor T temperature C current O overload, x hex",
    "any key closes this",
]
HINT = "F1-F6 views  ←→ servo  ↑↓ target  s step  g go  : cmd  f p i d w z  space stop  x free  r rec  ? help  q quit"
HINT_SHORT = "F1-F6 ←→ servo ↑↓ target s step g go : cmd space stop x free r rec ? help q quit"

A = {}  # attributes by role, set by setup_colors()


def setup_colors():
    A.update(bad=curses.A_REVERSE | curses.A_BOLD, good=curses.A_BOLD, warn=curses.A_BOLD, dim=curses.A_DIM,
             title=curses.A_BOLD | curses.A_UNDERLINE, bar=curses.A_REVERSE, sel=curses.A_REVERSE,
             c1=curses.A_BOLD, c2=0, c3=curses.A_DIM, c4=curses.A_BOLD, c5=0)
    if not curses.has_colors():
        return
    try:
        curses.start_color()
        try:
            curses.use_default_colors()
            bg = -1
        except curses.error:
            bg = curses.COLOR_BLACK
        for n, c in enumerate((curses.COLOR_RED, curses.COLOR_GREEN, curses.COLOR_YELLOW, curses.COLOR_CYAN,
                               curses.COLOR_MAGENTA), 1):
            curses.init_pair(n, c, bg)
    except curses.error:
        return
    P = curses.color_pair
    A.update(bad=P(1) | curses.A_BOLD, good=P(2), warn=P(3) | curses.A_BOLD, title=P(4) | curses.A_BOLD,
             c1=P(2) | curses.A_BOLD, c2=P(3), c3=P(4), c4=P(5), c5=P(4))


def put(win, y, x, text, attr=0, width=None):
    """addnstr clipped to the window (and to width); never raises."""
    rows, cols = win.getmaxyx()
    n = cols - x if width is None else min(width, cols - x)
    if 0 <= y < rows and x >= 0 and n > 0:
        try:
            win.addnstr(y, x, text, n, attr)
        except curses.error:
            pass  # the bottom-right cell


def find_teensy():
    ports = [p.device for p in list_ports.comports() if p.vid == PJRC_VID]
    return ports[0] if ports else "/dev/ttyACM0"


# ---- Parsing --------------------------------------------------------------------------------------

def fields(p, names):
    """The line's words after the first, as ints named `names`; ValueError if too few."""
    if len(p) <= len(names):
        raise ValueError("short line")
    return dict(zip(names, map(int, p[1:len(names) + 1])))


def group(text, names):
    v = [int(x) for x in text.split(",")]
    if len(v) < len(names):
        raise ValueError("short group")
    return dict(zip(names, v))


def parse(line):
    """A received line -> (kind, data). ValueError / IndexError when malformed; kind None when unknown."""
    if line.startswith("#"):
        return "#", line
    p = line.split()
    kind = p[0]
    if kind == "S":
        d = fields(p, S_HEAD)
        d["servos"] = [group(g, SERVO) for g in p[11:14]]
        if len(d["servos"]) < 3:
            raise ValueError("short S")
    elif kind == "L":
        d = dict(us=int(p[1]), servos=[group(g, LOG) for g in p[2:5]])
        if len(d["servos"]) < 3:
            raise ValueError("short L")
    elif kind == "H":
        d = fields(p, H_FIELDS)
    elif kind == "A":
        d = fields(p, A_FIELDS)
    elif kind == "D":
        d = fields(p, D_FIELDS)
    elif kind == "V":
        d = fields(p, V_FIELDS)
        d["p"] = [int(x) for x in p[6:26]]
        if len(d["p"]) < 20:
            raise ValueError("short V")
    elif kind == "F":
        d = dict(frame=int(p[1]), index=-1 if p[2] == "end" else int(p[2]))  # -1: the end line
        if d["index"] >= 0:
            d["data"] = bytes.fromhex(p[3])
            if len(d["data"]) != 80 or not 0 <= d["index"] < 50:
                raise ValueError("bad F")
    elif kind == "R":
        d = dict(id=int(p[1]), regs=bytes.fromhex(p[2]))
        if len(d["regs"]) != 40:
            raise ValueError("bad R")
    elif kind == "P":
        d = dict(name=p[1], value=p[2], unit=" ".join(p[3:]))
    elif kind in ("OK", "ERR"):
        d = line
    else:
        return None, None
    return kind, d


def status_text(bits):
    names = "".join(c for bit, c in STATUS_BITS if bits & bit)
    rest = bits & ~sum(bit for bit, _ in STATUS_BITS)
    return (names + (f"x{rest:02X}" if rest else "")) or "0"


def name(table, i, none="-"):
    return table[i] if 0 <= i < len(table) else none if i < 0 else str(i)


def uptime(ms):
    s = ms // 1000
    return f"{s // 3600}:{s // 60 % 60:02}:{s % 60:02}"


def meter(db10, width):
    """A level bar for dBFS × 10, from -90 to 0 dB."""
    n = max(0, min(width, round((db10 / 10 + 90) / 90 * width)))
    return "█" * n + "·" * (width - n)


def hbar(frac, width):
    eighths = max(0, min(width * 8, round(frac * width * 8)))
    return ("█" * (eighths // 8) + " ▏▎▍▌▋▊▉"[eighths % 8]).rstrip().ljust(width)


def fmt(v):
    return f"{v:.2f}".rstrip("0").rstrip(".")


# ---- Braille charts -------------------------------------------------------------------------------

BRAILLE = ((0x01, 0x08), (0x02, 0x10), (0x04, 0x20), (0x40, 0x80))  # [dot row][dot column]
DOTS = ((0x01, 0x02, 0x04, 0x40), (0x08, 0x10, 0x20, 0x80))  # [dot column][dot row]
RUNS = [[[sum(DOTS[c][a:b + 1]) for b in range(4)] for a in range(4)] for c in range(2)]  # [column][from row][to row]
CELL = [chr(0x2800 + b) if b else " " for b in range(256)]


def chart(top, left, h, w, t0, t1, pts, series):
    """Braille line chart, h × w cells at (top, left), of pts [(t, v1, v2, ...)] in time order: series =
    [(k, lo, hi, attr)] draws v_k against t, later series on top. Returns [(y, x, text, attr)] to put."""
    nx, ny = 2 * w, 4 * h
    bits, attrs = [0] * (w * h), [0] * (w * h)  # cell (row r, column c) at r * w + c
    kx = (nx - 1) / max(t1 - t0, 1e-6)
    gap = max(2, int(kx))  # no line across a second without data
    xs = [int((p[0] - t0) * kx) for p in pts]
    starts = [j for j in range(len(xs)) if j == 0 or xs[j] != xs[j - 1]]  # the first point of each dot column
    for k, lo, hi, attr in series:
        ky = (ny - 1) / ((hi - lo) or 1)
        vals = [p[k] for p in pts]
        px = py = None
        for a, b in zip(starts, starts[1:] + [len(vals)]):
            x, seg = xs[a], vals[a:b]
            first, last = ny - 1 - round((seg[0] - lo) * ky), ny - 1 - round((seg[-1] - lo) * ky)
            ymin, ymax = ny - 1 - round((max(seg) - lo) * ky), ny - 1 - round((min(seg) - lo) * ky)
            spans = []  # (dot column, y from, y to)
            if px is not None and x - px <= gap:  # join to the previous column
                y0 = py
                for xk in range(px + 1, x):
                    yk = py + round((first - py) * (xk - px) / (x - px))
                    spans.append((xk, min(y0, yk), max(y0, yk)))
                    y0 = yk
                ymin, ymax = min(ymin, y0), max(ymax, y0)
            spans.append((x, ymin, ymax))
            for sx, ya, yb in spans:
                if 0 <= sx < nx:
                    ya, yb = min(max(ya, 0), ny - 1), min(max(yb, 0), ny - 1)
                    runs, i, end = RUNS[sx & 1], (ya >> 2) * w + (sx >> 1), (yb >> 2) * w + (sx >> 1)
                    first = ya & 3
                    while i < end:  # the cells above the last one: dots from `first` to their bottom
                        bits[i] |= runs[first][3]
                        attrs[i] = attr
                        i, first = i + w, 0
                    bits[i] |= runs[first][yb & 3]
                    attrs[i] = attr
            px, py = x, last
    out = []
    for r in range(h):
        x, row = 0, r * w
        while x < w:  # runs of one attribute (a blank cell goes with any)
            a, e = attrs[row + x], x
            while e < w and (attrs[row + e] == a or not bits[row + e]):
                e += 1
            out.append((top + r, left + x, "".join([CELL[b] for b in bits[row + x:row + e]]), a))
            x = e
    return out


def time_axis(y, x, w, span):
    return [(y, x, f"-{span} s", A["dim"]), (y, x + w // 2 - 2, f"-{span / 2:g} s", A["dim"]),
            (y, x + w - 1, "0", A["dim"])]


def autoscale(values, minimum):
    lo, hi = min(values), max(values)
    if hi - lo < minimum:
        c = (hi + lo) / 2
        return c - minimum / 2, c + minimum / 2
    pad = (hi - lo) * 0.05
    return lo - pad, hi + pad


# ---- The serial link ------------------------------------------------------------------------------

class Link:
    """The port: a reader thread puts (host time, line) in `lines`, True / False on connect / loss; reopens."""

    def __init__(self, port, sim=None):
        self.port = port  # a fixed path, or None: look for the Teensy each time
        self.sim = sim  # sim.py's process: once it exits its pty is gone (and the number may be reused)
        self.name = port or "?"
        self.ser = None
        self.retry = True  # False once a pty is lost: its number goes to the next terminal opened
        self.lines = queue.Queue()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            if self.sim and self.sim.poll() is not None:
                self.name = f"{self.port} (sim.py exited)"
                return
            if not self.retry:
                self.name = f"{self.port} (gone)"
                return
            self.name = self.port or find_teensy()
            try:
                ser = serial.Serial(self.name, 115200, timeout=0.05)
            except (serial.SerialException, OSError, ValueError):
                time.sleep(0.5)
                continue
            self.ser = ser
            self.lines.put((time.time(), True))
            buf = b""
            try:
                while True:
                    buf += ser.read(ser.in_waiting or 1)
                    if b"\n" not in buf:
                        buf = buf[-4096:]  # noise without line ends
                        continue
                    *lines, buf = buf.split(b"\n")
                    now = time.time()
                    for raw in lines:
                        line = raw.decode(errors="replace").strip()
                        if line:
                            self.lines.put((now, line))
                    time.sleep(0.005)  # then read what came meanwhile at once: far fewer wakeups in a flood
            except Exception:  # SerialException, OSError, or pyserial tripping on a vanished port
                pass
            self.ser = None
            try:
                ser.close()
            except Exception:
                pass
            self.retry = not self.name.startswith("/dev/pts/")
            self.lines.put((time.time(), False))
            time.sleep(0.5)

    def send(self, line):
        ser = self.ser
        if ser is None:
            return False
        try:
            ser.write((line + "\n").encode())
            return True
        except Exception:
            return False


# ---- The UI ---------------------------------------------------------------------------------------

class App:
    def __init__(self, link):
        self.link = link
        self.view = MAIN
        self.sel, self.plot_id, self.step, self.window = 0, 1, 2, 0
        self.mode = "normal"  # or "command", "quit"
        self.typed, self.cursor, self.history, self.back = "", 0, [], 0
        self.help = False
        self.done = False
        self.messages = collections.deque(maxlen=500)  # (clock, text, attr role)
        self.S = self.H = self.A = self.V = self.D = None
        self.s_time = self.l_time = self.v_time = 0.0  # host monotonic times of the last S, L, V lines
        self.hist = [collections.deque() for _ in range(3)]  # (t s, pos, target, ref, duty %, mA)
        self.regs, self.params = {}, {}
        self.fparts, self.fnum = {}, None
        self.frame = self.frame_no = None
        self.frame_time = 0.0
        self.frame_cache = (None, [])
        self.plot_cache = (None, [])
        self.events = collections.deque(maxlen=20)  # (clock, what, label, score)
        self.heard = None  # (label, score ‰, host monotonic)
        self.bmin = self.bmax = None
        self.bad = 0
        self.del2 = False
        self.sent_target = {}  # id -> (deg, host monotonic)
        self.ovr_time = self.drop_time = -1e9
        self.quiet = 0  # automatic `frame` requests whose OK isn't shown
        self.show_p = False  # P lines answering a get / set typed: shown as messages
        self.rec = self.rec_path = None
        self.error = ""

    # -- messages, sending, recording

    def note(self, text, role=None):
        self.messages.append((datetime.datetime.now().strftime("%H:%M:%S"), text, role))

    def send(self, line, quiet=False):
        sent = self.link.send(line)
        if not quiet:
            self.note("> " + line, "dim")
            if not sent:
                self.note("not connected", "warn")
        if not sent:
            return False
        if self.rec:
            self.rec.write(f"{time.time():.3f} > {line}\n")
        p = line.split()
        if p[0] in ("get", "set"):
            self.show_p = True  # its P lines go to the messages too, until its OK / ERR
        if p[0] in ("free", "pos", "imp", "duty", "stop", "zero", "wave", "by"):
            self.sent_target.clear()  # the target moved: nudge from the S line's again
        if len(p) == 3 and p[0] == "go":  # remember commanded targets for nudging
            try:
                ids = [1, 2, 3] if p[1] == "all" else [int(p[1])]
                for i in ids:
                    self.sent_target[i] = (float(p[2]), time.monotonic())
            except ValueError:
                pass
        return True

    def toggle_record(self):
        if self.rec:
            self.rec.close()
            self.rec = None
            self.note(f"saved {self.rec_path}", "warn")
            return
        try:
            DATA.mkdir(parents=True, exist_ok=True)
            self.rec_path = DATA / (datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S") + ".log")
            self.rec = open(self.rec_path, "a", buffering=1)
            self.note(f"recording to {self.rec_path}", "warn")
        except OSError as e:
            self.note(f"can't record: {e}", "bad")

    def request_frame(self):
        if self.send("frame", quiet=True):
            self.quiet += 1

    # -- received lines

    def handle(self, t, line):
        if line is True:
            self.show_p = False
            self.note(f"connected to {self.link.name}", "good")
            self.send("info")
            return
        if line is False:
            self.note(f"lost {self.link.name}" + ("" if self.link.retry else " (a pty: not reopened)"), "bad")
            return
        if self.rec:
            self.rec.write(f"{t:.3f} {line}\n")
        try:
            kind, d = parse(line)
            if kind is None:
                self.bad += 1
            else:
                self.use(kind, d)
        except (ValueError, IndexError, KeyError, TypeError):
            self.bad += 1

    def use(self, kind, d):
        now = time.monotonic()
        if kind == "S":
            old = self.S
            if old and d["overruns"] > old["overruns"]:
                self.ovr_time = now
            if old and d["dropped"] > old["dropped"]:
                self.drop_time = now
            self.S, self.s_time = d, now
            if now - self.l_time > 1:  # no L lines: the history from S lines
                for i, s in enumerate(d["servos"]):
                    self.add_history(i, d["ms"] / 1000, s)
        elif kind == "L":
            self.l_time = now
            t = d["us"] / 1e6
            if self.S:  # micros() wraps every 4295 s: put it next to the S lines' time
                wrap = 2 ** 32 / 1e6
                t += round((self.S["ms"] / 1000 - t) / wrap) * wrap
            for i, s in enumerate(d["servos"]):
                self.add_history(i, t, s)
        elif kind == "H":
            self.H = d
            if d["found"]:
                b = math.sqrt(d["x"] ** 2 + d["y"] ** 2 + d["z"] ** 2)
                self.bmin = b if self.bmin is None else min(self.bmin, b)
                self.bmax = b if self.bmax is None else max(self.bmax, b)
        elif kind == "A":
            self.A = d
        elif kind == "V":
            self.V, self.v_time = d, now
            if d["detected"] >= 0:
                self.heard = (name(LABELS, d["detected"]), d["score"], now)
            if d["event"] or d["detected"] >= 0:
                what = name(EVENTS, d["event"]) if d["event"] else "heard"
                label = name(LABELS, d["detected"]) if d["detected"] >= 0 else ""
                self.events.append((datetime.datetime.now().strftime("%H:%M:%S"), what, label, d["score"]))
        elif kind == "D":
            if self.view == DISPLAY and self.D and d["ok"] > self.D["ok"]:
                self.request_frame()
            self.D = d
        elif kind == "F":
            if d["frame"] != self.fnum:
                self.fparts, self.fnum = {}, d["frame"]
            if d["index"] >= 0:
                self.fparts[d["index"]] = d["data"]
            elif len(self.fparts) == 50:
                self.frame = b"".join(self.fparts[i] for i in range(50))
                self.frame_no, self.frame_time = d["frame"], now
                self.fparts = {}
            else:
                self.note(f"frame {d['frame']} dump incomplete ({len(self.fparts)}/50 lines)", "warn")
                self.fparts = {}
        elif kind == "R":
            self.regs[d["id"]] = d["regs"]
        elif kind == "P":
            self.params[d["name"]] = (d["value"], d["unit"])
            if self.show_p:
                self.note(f"{d['name']} = {d['value']} {d['unit']}")
        elif kind == "#":
            if d.startswith("# del2 v"):
                self.del2 = True
                self.note(d)
                self.note("this is del2: flash the testbed with make testbed-upload", "bad")
                return
            if d.startswith("# testbed v"):
                self.del2 = False
            self.note(d)
        elif kind == "OK":
            self.show_p = False
            if self.quiet and d.startswith("OK frame"):
                self.quiet -= 1
            else:
                self.note(d, "good")
        elif kind == "ERR":
            self.show_p = False
            if d.startswith("ERR frame"):
                self.quiet = max(0, self.quiet - 1)
            self.note(d, "bad")

    def add_history(self, i, t, s):
        h = self.hist[i]
        if h and t < h[-1][0] + 0.02:  # at most 50 samples/s
            if t < h[-1][0] - 2:  # time went back: the Teensy was reset
                h.clear()
            else:
                return
        h.append((t, s["pos"] / 100, s["target"] / 100, s["ref"] / 100, s["duty"] / 10, s["ma"]))
        while h[0][0] < t - HISTORY_S:
            h.popleft()

    # -- keys

    def key(self, k):
        if k == curses.KEY_RESIZE:
            curses.update_lines_cols()
            return
        if self.help:
            self.help = False
        elif self.mode == "quit":
            self.done = k in ("y", "Y")
            self.mode = "normal"
        elif self.mode == "command":
            self.key_command(k)
        else:
            self.key_normal(k)

    def set_view(self, v):
        self.view = v % len(VIEWS)
        if self.view == DISPLAY:
            self.request_frame()

    def open_command(self, text):
        self.mode, self.typed, self.cursor, self.back = "command", text, len(text), 0

    def key_normal(self, k):
        sel = SEL[self.sel]
        if isinstance(k, int) and curses.KEY_F1 <= k <= curses.KEY_F6:
            self.set_view(k - curses.KEY_F1)
        elif k == "\t":
            self.set_view(self.view + 1)
        elif k == curses.KEY_BTAB:
            self.set_view(self.view - 1)
        elif k in (curses.KEY_LEFT, curses.KEY_RIGHT, "1", "2", "3", "a"):
            if k in ("1", "2", "3", "a"):
                self.sel = "123a".index(k)
            else:
                self.sel = (self.sel + (1 if k == curses.KEY_RIGHT else -1)) % 4
            if self.sel < 3:
                self.plot_id = self.sel + 1
        elif k in (curses.KEY_UP, curses.KEY_DOWN, curses.KEY_PPAGE, curses.KEY_NPAGE):
            n = {curses.KEY_UP: 1, curses.KEY_DOWN: -1, curses.KEY_PPAGE: 10, curses.KEY_NPAGE: -10}[k]
            self.nudge(n * STEPS[self.step])
        elif k == "s":
            self.step = (self.step + 1) % len(STEPS)
        elif k in ("g", "\n", "\r", curses.KEY_ENTER):
            self.open_command(f"go {sel} ")
        elif k == ":":
            self.open_command("")
        elif k in ("f", "p", "i", "z"):
            self.hand(f"{dict(f='free', p='pos', i='imp', z='zero')[k]} {sel}")
        elif k == "d":
            self.open_command(f"duty {sel} ")
        elif k == "w":
            self.open_command(f"wave {sel} sine 30 2")
        elif k == " ":
            self.send("stop")
        elif k == "x":
            self.send("free")
        elif k == "r":
            self.toggle_record()
        elif k == "c":
            self.messages.clear()
        elif k in ("h", "?"):
            self.help = True
        elif k == "q":
            self.mode = "quit"
        elif k in ("[", "]", "t"):
            self.window = (self.window + (-1 if k == "[" else 1)) % len(WINDOWS)
        elif k == "b":
            self.bmin = self.bmax = None

    def nudge(self, delta):
        """Target ± delta for the selected servo(s), from the last target sent if under 0.5 s ago (S lags)."""
        if not self.S:
            self.note("no S line yet: target unknown", "warn")
            return
        servos = self.S["servos"]
        if self.sel < 3:
            ids = [self.sel + 1]
        else:
            ids = [s["id"] for s in servos if s["ctl"] in (1, 3)]
            if not ids:
                self.note("no servo in pos or imp (p, i)", "warn")
                return
        now, targets = time.monotonic(), {}
        for i in ids:
            last = self.sent_target.get(i)
            if last and now - last[1] < 0.5:
                base = last[0]
            else:
                base = next((s["target"] / 100 for s in servos if s["id"] == i), None)
            if base is not None:
                targets[i] = round(base + delta, 2)
        if self.sel == 3 and len(targets) == 3 and len(set(targets.values())) == 1:
            self.hand(f"go all {fmt(targets[1])}")
        else:
            for i, v in targets.items():
                self.hand(f"go {i} {fmt(v)}")

    def hand(self, line):
        """A hand command from a single key: not to del2, whose commands mean other things (zero = home).
        Typed commands still go; space (stop) and x (free) are safe on both and always go."""
        if self.del2:
            self.note(f"not sent to del2: {line} (type it with : if you mean it)", "warn")
            return
        self.send(line)

    def key_command(self, k):
        t, c = self.typed, self.cursor
        if k in ("\n", "\r", curses.KEY_ENTER):
            line = t.strip()
            self.mode = "normal"
            if not line:
                return
            if not self.history or self.history[-1] != line:
                self.history.append(line)
            if line.startswith(":"):
                self.local(line)
            else:
                self.send(line)
        elif k == "\x1b":
            self.mode = "normal"
        elif k in (curses.KEY_BACKSPACE, "\x7f", "\b"):
            if c:
                self.typed, self.cursor = t[:c - 1] + t[c:], c - 1
        elif k == curses.KEY_DC:
            self.typed = t[:c] + t[c + 1:]
        elif k == curses.KEY_LEFT:
            self.cursor = max(0, c - 1)
        elif k == curses.KEY_RIGHT:
            self.cursor = min(len(t), c + 1)
        elif k in (curses.KEY_HOME, "\x01"):
            self.cursor = 0
        elif k in (curses.KEY_END, "\x05"):
            self.cursor = len(t)
        elif k == "\x15":  # ctrl-u
            self.typed, self.cursor = "", 0
        elif k in (curses.KEY_UP, curses.KEY_DOWN) and self.history:
            self.back = min(self.back + 1, len(self.history)) if k == curses.KEY_UP else max(self.back - 1, 0)
            self.typed = self.history[-self.back] if self.back else ""
            self.cursor = len(self.typed)
        elif isinstance(k, str) and k.isprintable():
            self.typed, self.cursor = t[:c] + k + t[c:], c + 1

    def local(self, line):
        if line in (":q", ":quit"):
            self.done = True
        elif line == ":rec":
            self.toggle_record()
        elif line == ":reset":
            self.bmin = self.bmax = None
            self.note("hall min/max reset")
        else:
            self.note(f"unknown local command {line} (:q :rec :reset)", "warn")

    # -- drawing

    def draw(self, win):
        win.erase()
        rows, cols = win.getmaxyx()
        self.error = ""
        try:
            self.draw_status(win, cols)
            [self.draw_main, self.draw_voice, self.draw_plot, self.draw_registers, self.draw_display,
             self.draw_settings][self.view](win, rows, cols)
            if self.help:
                self.draw_help(win, rows, cols)
        except Exception as e:  # a drawing bug must not take the terminal down
            self.error = f"draw: {e!r}"
        if self.error:
            put(win, rows - 2, 0, self.error[:cols], A["bad"])
        cursor = 0
        if self.help:
            pass  # the box may take the whole screen
        elif self.mode == "command":
            text = "> " + self.typed
            start = max(0, self.cursor + 3 - cols)  # scrolled to keep the cursor in view
            put(win, rows - 1, 0, text[start:])
            cursor = 1
        elif self.mode == "quit":
            put(win, rows - 1, 0, "quit? y/n", A["warn"])
        else:
            put(win, rows - 1, 0, HINT if cols >= len(HINT) else HINT_SHORT, A["dim"])
        try:
            curses.curs_set(cursor)
            if cursor:
                win.move(rows - 1, min(cols - 1, self.cursor + 2 - start))
        except curses.error:
            pass
        win.refresh()

    def draw_status(self, win, cols):
        rev, bad = curses.A_REVERSE, A["bad"] | curses.A_REVERSE
        now = time.monotonic()
        put(win, 0, 0, " " * cols, rev)
        segs = [(f"F{self.view + 1} {VIEWS[self.view]}", rev | curses.A_BOLD)]  # the vital first: a narrow screen cuts
        if self.link.ser:
            segs.append((self.link.name, rev))
        else:
            segs.append((f"{self.link.name}: disconnected{' — retrying' if self.link.retry else ''}", bad))
        S = self.S
        if S and self.link.ser and now - self.s_time > 2:
            segs.append(("no data", bad))
        if self.del2:
            segs.append(("del2 firmware: make testbed-upload", bad))
        if self.rec:
            segs.append(("● REC", bad))
        segs.append((f"sel {SEL[self.sel]}  step {fmt(STEPS[self.step])}°", rev | curses.A_BOLD))
        if S:
            segs += [(f"up {uptime(S['ms'])}", rev), (f"cyc {S['cyc_avg']}/{S['cyc_max']} µs", rev),
                     (f"ovr {S['overruns']}", bad if now - self.ovr_time < 5 else rev),
                     (f"drop {S['dropped']}", bad if now - self.drop_time < 5 else rev),
                     (f"chip {S['chip_c10'] / 10:.1f} C", rev), (f"{S['loops']} loops/s", rev)]
        if self.bad:
            segs.append((f"bad lines {self.bad}", rev))
        x = 0
        for text, attr in segs:
            put(win, 0, x, text, attr)
            x += len(text) + 2

    def servo_rows(self, s):
        """The two table rows of a servo: [(text, attr)] for COLS_A and COLS_B."""
        bad, warn = A["bad"], A["warn"]
        on, ctl = s["online"], s["ctl"]
        selected = self.sel == 3 or self.sel + 1 == s["id"]
        a = [(f"M{s['id']}", A["sel"] if selected else curses.A_BOLD),
             (name(CTL, ctl) if on else "OFF", 0 if on else bad),
             (f"{s['pos'] / 100:.2f}", curses.A_BOLD), (f"{s['target'] / 100:.2f}", 0), (f"{s['ref'] / 100:.2f}", 0),
             (f"{s['vel'] / 10:.1f}", 0), (f"{s['duty'] / 10:.1f}", 0), (f"{s['load'] / 10:.1f}", 0),
             (str(s["ma"]), 0), (f"{s['volts'] / 10:.1f}", bad if on and s["volts"] < 60 else 0),
             (str(s["temp"]), warn if s["temp"] >= 60 else 0),
             (status_text(s["status"]), bad if s["status"] else 0), (str(s["moving"]), 0)]
        b = [("", 0), ("?" if s["torque"] < 0 else str(s["torque"]), bad if s["torque"] == 0 and ctl != 0 else 0),
             ("?" if s["mode"] < 0 else str(s["mode"]), 0), (str(s["goal"]), 0), (name(HC_MODES, s["hc_mode"]), 0),
             (str(s["i_ref"]), 0), (str(s["i_meas"]), 0), (f"{s['tau'] / 1000:.3f}", 0),
             (name(WAVES, s["wave"])[:3], warn if s["wave"] else 0), (f"{s['reads']}/{s['fails']}", 0),
             (str(s["goal_speed"]), 0), (str(s["torque_limit"]), 0), (str(s["native"]), 0)]
        return a, b

    def draw_main(self, win, rows, cols):
        dim = A["dim"]
        cols_a = [("", 2), ("ctl", 4), ("pos °", 8), ("target", 8), ("ref", 8), ("°/s", 6), ("duty %", 6),
                  ("load %", 6), ("mA", 5), ("V", 4), ("C", 3), ("status", 6), ("mv", 2)]
        cols_b = [("", 1), ("torq", 4), ("mode", 4), ("goal", 6), ("hc_mode", 7), ("i_ref", 5), ("i_meas", 6),
                  ("tau Nm", 6), ("wave", 4), ("rd ok/fail", 10), ("gspd", 5), ("tlim", 4), ("native", 6)]

        def row(y, spec, cells, base=0):
            x = 0
            for (_, w), (text, attr) in zip(spec, cells):
                put(win, y, x, text.rjust(w), attr | base)
                x += max(w, len(text)) + 1  # a wider value pushes the rest right rather than lose digits

        row(1, cols_a, [(h, A["title"]) for h, _ in cols_a])
        row(2, cols_b, [(h, dim) for h, _ in cols_b])
        y = 3
        stale = not self.link.ser or time.monotonic() - self.s_time > 2
        for s in (self.S["servos"] if self.S else []):
            a, b = self.servo_rows(s)
            base = curses.A_DIM if stale or not s["online"] else 0
            row(y, cols_a, a, base)
            row(y + 1, cols_b, b, base)
            y += 2
        if not self.S:
            put(win, y, 0, "waiting for S lines...", dim)
        y = 9
        if rows - y >= 12:  # panels; on a short terminal only the messages
            pw = max(19, cols // 4)
            for n, lines in enumerate((self.hall_lines(), self.voice_lines(), self.display_lines(), self.emg_lines())):
                for j, (text, attr) in enumerate(lines):
                    put(win, y + j, n * pw, text, attr, pw - 1)
            y += 8
        for j, (clock, text, role) in enumerate(list(self.messages)[-max(0, rows - 1 - y):] if rows - 1 > y else []):
            put(win, y + j, 0, f"{clock} {text}", A.get(role, 0))

    def hall_lines(self):
        h = self.H
        if not h:
            return [("HALL", A["title"]), ("no H line yet", A["dim"])]
        ver = {1: "±40/80 mT", 2: "±133/266 mT"}.get(h["version"], "version ?")
        b = math.sqrt(h["x"] ** 2 + h["y"] ** 2 + h["z"] ** 2)
        lo = "-" if self.bmin is None else f"{self.bmin:.0f}"
        hi = "-" if self.bmax is None else f"{self.bmax:.0f}"
        return [(f"HALL {ver}", A["title"]) if h["found"] else ("HALL not found", A["bad"]),
                (f"X {h['x']:7d} µT", 0), (f"Y {h['y']:7d} µT", 0), (f"Z {h['z']:7d} µT", 0),
                (f"|B| {b:5.0f} µT", curses.A_BOLD), (f"min {lo} max {hi}", 0),
                (f"{h['temp_c10'] / 10:.1f} C r{h['reads']} e{h['errors']}", 0)]

    def voice_lines(self):
        a, v = self.A, self.V
        if not a:
            return [("VOICE", A["title"]), ("no A line yet", A["dim"])]
        awake = f"awake {a['awake'] * 0.16:.1f}s" if a["awake"] else "asleep"
        lines = [(f"VOICE {'on' if a['voice_on'] else 'off'} {awake}", A["title"] if a["voice_on"] else A["warn"]),
                 (f"L {meter(a['rms_l'], 8)} {a['rms_l'] / 10:.0f} dB", 0),
                 (f"R {meter(a['rms_r'], 8)} {a['rms_r'] / 10:.0f} dB", 0),
                 (f"pk {a['peak'] / 10:.0f} noise {a['noise'] / 10:.0f}", 0),
                 (f"cpu {a['cpu'] / 10:.1f}% {a['infer_us']} µs drop {a['dropped']}", 0)]
        if v:
            top = sorted(range(20), key=lambda k: -v["p"][k])[:2]
            lines.append((" ".join(f"{LABELS[k]} {v['p'][k] // 10}%" for k in top), 0))
        if self.heard:
            label, score, at = self.heard
            lines.append((f"heard {label} {score}‰ {time.monotonic() - at:.0f} s ago", A["good"]))
        return lines

    def display_lines(self):
        d = self.D
        if not d:
            return [("DISPLAY", A["title"]), ("no D line yet", A["dim"])]
        title = {1: ("DISPLAY answering", A["title"]), 0: ("DISPLAY NOT ANSWERING", A["bad"])}.get(
            d["answering"], ("DISPLAY nothing sent", A["title"]))
        since = "never" if d["since"] < 0 else f"{d['since'] / 1000:.1f} s ago"
        return [title, (f"err {d['error']} {WIRE_ERRORS.get(d['error'], '?')}", A["bad"] if d["error"] else 0),
                (f"{name(CONTENT, d['content'])} frame {d['frame']}{' BUSY' if d['busy'] else ''}", 0),
                (f"ok {d['ok']} failed {d['failed']}", A["warn"] if d["failed"] else 0),
                (f"packets {d['packets']}", 0), (f"max packet {d['pkt_max']} µs", 0), (f"last {since}", 0)]

    def emg_lines(self):
        S = self.S
        if not S:
            return [("EMG", A["title"])]
        if S["emg_avg"] < 0:
            return [("EMG", A["title"]), ("no samples", A["dim"])]
        return [("EMG", A["title"]), (f"avg {S['emg_avg']}", curses.A_BOLD), (hbar(S["emg_avg"] / 4095, 16), 0),
                (f"min {S['emg_min']}", 0), (f"max {S['emg_max']}", 0)]

    def draw_voice(self, win, rows, cols):
        v, a = self.V, self.A
        lw = max(40, cols // 2) if cols >= 80 else cols
        if v:
            age = time.monotonic() - self.v_time
            put(win, 1, 0, f"{name(LABELS, v['detected'], 'none')} {v['score']}‰ {name(EVENTS, v['event'], '')}  "
                           f"snr {v['snr'] / 10:.1f} dB  {age:.1f} s ago", A["title"], lw)
        else:
            put(win, 1, 0, "no V line yet (voice on?)", A["dim"])
        p = v["p"] if v else [0] * 20
        top = max(range(20), key=lambda k: p[k])
        barw = max(1, lw - 9 - 7)
        for k in range(20):
            attr = A["good"] if v and k == v["detected"] else curses.A_BOLD if v and k == top else 0
            put(win, 2 + k, 0, f"{LABELS[k]:>8} {hbar(p[k] / 1000, barw)} {p[k]:4d}‰", attr, lw)
        x, w = (lw + 2, cols - lw - 2) if cols >= 80 else (0, cols)
        y = 1 if cols >= 80 else 23
        if a:
            awake = f"awake {a['awake']} ({a['awake'] * 0.16:.1f} s)" if a["awake"] else "asleep"
            mw = max(4, min(30, w - 14))
            for text, attr in [(f"voice {'on' if a['voice_on'] else 'off'}, {awake}", A["title"]),
                               (f"L {meter(a['rms_l'], mw)} {a['rms_l'] / 10:6.1f} dB", 0),
                               (f"R {meter(a['rms_r'], mw)} {a['rms_r'] / 10:6.1f} dB", 0),
                               (f"peak {a['peak'] / 10:.1f} dB, noise floor {a['noise'] / 10:.1f} dB", 0),
                               (f"cpu {a['cpu'] / 10:.1f} %, network {a['infer_us']} µs", 0),
                               (f"audio blocks dropped {a['dropped']}", 0)]:
                put(win, y, x, text, attr, w)
                y += 1
        y += 1
        put(win, y, x, "detections and wake events", A["title"], w)
        events = list(self.events)[-max(0, rows - y - 2):]
        for j, (clock, what, label, score) in enumerate(events):
            attr = A["good"] if what == "command" else A["warn"] if what == "wake" else 0
            put(win, y + 1 + j, x, f"{clock} {what:8} {label:9} {score:4d}‰", attr, w)

    def draw_plot(self, win, rows, cols):
        i, span = self.plot_id - 1, WINDOWS[self.window]
        put(win, 1, 0, f"M{i + 1}{' (all selected: 1 2 3 picks)' if self.sel == 3 else ''}   last "
                       f"{span} s   [ ] t window", A["title"])
        x = 0
        for text, role in (("━ pos °", "c1"), ("━ target °", "c2"), ("━ ref °", "c3"),
                           ("━ duty % (left)", "c4"), ("━ current mA (right)", "c5")):
            put(win, 2, x, text, A[role])
            x += len(text) + 3
        h = self.hist[i]
        lw, rw = 9, 7
        w = cols - lw - rw
        avail = rows - 4 - 2  # title, legend, bottom line; a time axis under each chart
        h1 = avail * 2 // 3
        h2 = avail - h1
        if not h:
            put(win, 4, 0, "no data yet", A["dim"])
            return
        if w < 10 or h2 < 2:
            put(win, 4, 0, "terminal too small for the plot", A["warn"])
            return
        t1 = h[-1][0]
        key = (i, span, rows, cols, int(t1 / max(span / (2 * w), 0.1)))  # again once a dot further, 10 / s at most
        if self.plot_cache[0] != key:
            self.plot_cache = (key, self.plot_ops(h, t1, span, lw, w, h1, h2))
        for op in self.plot_cache[1]:
            put(win, *op)

    def plot_ops(self, h, t1, span, lw, w, h1, h2):
        """The two charts with their scales: [(y, x, text, attr)]."""
        t0 = t1 - span
        pts = []
        for s in reversed(h):
            if s[0] < t0:
                break
            pts.append(s)
        pts.reverse()
        lo, hi = autoscale([v for s in pts for v in s[1:4]], 1.0)
        top = 3
        ops = chart(top, lw, h1, w, t0, t1, pts, [(3, lo, hi, A["c3"]), (2, lo, hi, A["c2"]), (1, lo, hi, A["c1"])])
        ops += [(top + j, 0, f"{v:8.1f}", 0) for j, v in ((0, hi), (h1 // 2, (lo + hi) / 2), (h1 - 1, lo))]
        ops += time_axis(top + h1, lw, w, span)
        top += h1 + 1
        dlo, dhi = autoscale([s[4] for s in pts] + [0], 2.0)
        clo, chi = autoscale([s[5] for s in pts] + [0], 20.0)
        ops += chart(top, lw, h2 - 1, w, t0, t1, pts, [(5, clo, chi, A["c5"]), (4, dlo, dhi, A["c4"])])
        for j, dv, cv in ((0, dhi, chi), (h2 - 2, dlo, clo)):
            ops += [(top + j, 0, f"{dv:7.1f}%", A["c4"]), (top + j, lw + w + 1, f"{cv:.0f}", A["c5"])]
        return ops + time_axis(top + h2 - 1, lw, w, span)

    def flow(self, win, top, height, cols, header, lines, width):
        """lines [(text, attr)] in blocks of `height` rows side by side, each under `header`."""
        per, x, shown = max(1, height - 1), 0, 0
        for start in range(0, len(lines), per):
            if x and x + width > cols:
                break
            shown += len(lines[start:start + per])
            put(win, top, x, header, A["title"], width)
            for j, (text, attr) in enumerate(lines[start:start + per]):
                put(win, top + 1 + j, x, text, attr, width)
            x += width + 3
        return shown

    def draw_registers(self, win, rows, cols):
        if not self.regs:
            put(win, 1, 0, "no R lines yet (info asks for them)", A["dim"])
            return
        ids = sorted(self.regs)
        header = f"{'register':22}" + "".join(f"{'M%d' % i:>14}" for i in ids)
        lines = [(f"{label:22}" + "".join(f"{fn(self.regs[i]):>14}" for i in ids), 0) for label, fn in REGS]
        raw = [(f"M{i} " + self.regs[i].hex(" ").upper(), A["dim"]) for i in ids]
        if rows - 3 - len(raw) <= len(REGS):  # the raw bytes only if there is room
            raw = []
        shown = self.flow(win, 1, rows - 3 - len(raw), cols, header, lines, len(header))
        if shown < len(lines):
            put(win, rows - 2, 0, f"{len(lines) - shown} more registers: a larger terminal shows them", A["warn"])
        for j, (text, attr) in enumerate(raw):
            put(win, rows - 1 - len(raw) + j, 0, text, attr)

    def draw_display(self, win, rows, cols):
        if self.frame is None:
            put(win, 1, 0, "no frame yet (asked with 'frame')", A["dim"])
            return
        h, w = rows - 5, cols - 2  # title, border, bottom line
        if h < 2 or w < 4:
            return
        s = max(1.0, 250 / (2 * w), 122 / (4 * h))  # pixels per dot
        cw, ch = min(w, math.ceil(250 / s / 2)), min(h, math.ceil(122 / s / 4))
        key = (self.frame_no, self.frame_time, cw, ch)
        if self.frame_cache[0] != key:
            f, lines = self.frame, []
            for r in range(ch):
                line = []
                for c in range(cw):
                    bits = 0
                    for dy in range(4):
                        for dx in range(2):
                            x, y = int((2 * c + dx) * s), int((4 * r + dy) * s)
                            # screen (x, y) is raw row x, bit 121 - y (rotation 1)
                            if x < 250 and y < 122 and f[x * 16 + (121 - y) // 8] & 0x80 >> ((121 - y) & 7):
                                bits |= BRAILLE[dy][dx]
                    line.append(chr(0x2800 + bits) if bits else " ")
                lines.append("".join(line))
            self.frame_cache = (key, lines)
        put(win, 1, 0, f"frame {self.frame_no} as seen (250 × 122{f', 1:{s:.1f}' if s > 1 else ''}), received "
                       f"{time.monotonic() - self.frame_time:.0f} s ago; black = dots", A["title"])
        put(win, 2, 0, "┌" + "─" * cw + "┐", A["dim"])
        for j, line in enumerate(self.frame_cache[1]):
            put(win, 3 + j, 0, "│", A["dim"])
            put(win, 3 + j, 1, line)
            put(win, 3 + j, 1 + cw, "│", A["dim"])
        put(win, 3 + ch, 0, "└" + "─" * cw + "┘", A["dim"])

    def draw_settings(self, win, rows, cols):
        if not self.params:
            put(win, 1, 0, "no P lines yet (get asks for them)", A["dim"])
            return
        lines = [(f"{n:15} {v:>8} {u}", 0) for n, (v, u) in self.params.items()]
        self.flow(win, 1, rows - 3, cols, f"{'name':15} {'value':>8} unit", lines, 38)
        put(win, rows - 2, 0, "change with: set <name> <value>  (: opens the command line; get reads them all)",
            A["dim"])

    def draw_help(self, win, rows, cols):
        w = min(cols, max(len(t) for t in HELP) + 4)
        h = min(rows, len(HELP) + 2)
        y0, x0 = max(0, (rows - h) // 2), max(0, (cols - w) // 2)
        put(win, y0, x0, "┌" + "─" * (w - 2) + "┐", A["title"])
        for j, text in enumerate(HELP[:h - 2]):
            put(win, y0 + 1 + j, x0, "│ " + text.ljust(w - 4) + " │")
        put(win, y0 + h - 1, x0, "└" + "─" * (w - 2) + "┘", A["title"])

    def run(self, win):
        setup_colors()
        win.nodelay(True)
        win.keypad(True)
        next_draw = 0.0
        while not self.done:
            dirty = False
            try:
                for _ in range(5000):  # bounded, so a flood can't freeze the screen
                    self.handle(*self.link.lines.get_nowait())
            except queue.Empty:
                pass
            while True:
                try:
                    k = win.get_wch()
                except curses.error:
                    break
                self.key(k)
                dirty = True
            now = time.monotonic()
            if dirty or now >= next_draw:
                self.draw(win)
                next_draw = now + 1 / FPS
            time.sleep(0.01)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial port (default: the first Teensy found, else /dev/ttyACM0)")
    parser.add_argument("--record", action="store_true", help="record from the start")
    parser.add_argument("--sim", action="store_true", help="start testbed/sim.py and talk to it")
    args = parser.parse_args()
    sim = None
    port = args.port
    if args.sim:
        sim = subprocess.Popen([sys.executable, str(HERE / "sim.py")], stdin=subprocess.PIPE,
                               stdout=subprocess.PIPE)
        first = sim.stdout.readline().decode(errors="replace")
        port = next((w for w in first.split() if w.startswith("/")), first.strip())
        if not port:
            sim.kill()
            sys.exit("sim.py didn't print its port")
        threading.Thread(target=lambda: [None for _ in sim.stdout], daemon=True).start()  # keep its pipe flowing
    locale.setlocale(locale.LC_ALL, "")
    os.environ.setdefault("ESCDELAY", "25")
    app = App(Link(port, sim))
    if args.record:
        app.toggle_record()
    try:
        curses.wrapper(app.run)
    except KeyboardInterrupt:
        pass
    finally:
        if app.rec:
            app.rec.close()
            print(f"recorded {app.rec_path}")
        if sim:
            sim.kill()
            sim.wait()


if __name__ == "__main__":
    main()
