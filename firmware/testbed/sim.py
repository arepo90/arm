#!/usr/bin/env python3
# A simulated testbed Teensy: speaks testbed/README.md's protocol on a pseudo-terminal, for developing
# and showing the TUI without the hardware. `python3 testbed/sim.py [--seed N]` prints the pty's path
# as its first line, then runs until SIGINT/SIGTERM or until its stdin closes. SIM_M3_VOLTS sets
# servo 3's supply (default 8.2 V; below 6.0 it refuses pos, imp and duty).
import argparse
import math
import os
import pty
import random
import select
import signal
import sys
import termios
import time
import tty

RATE = 500                # control cycles per second
DT = 1 / RATE
DEG = 360 / 4096          # degrees per count
FREE_SPEED = 338 / DEG    # counts/s at 100 % duty
FREE, POS, DUTY, IMP = 0, 1, 2, 3
CTL_NAMES = ["free", "pos", "duty", "imp"]
WAVES = ["off", "sine", "square", "triangle"]
LABELS = ["silence", "unknown", "zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine",
          "computer", "open", "close", "hold", "release", "point", "rest", "stop"]
WAKE, STOP_WORD = 12, 19
OUT_ROOM = 4096           # bytes of output held while the reader is slow (the USB buffers)

# name: [value, unit, lo, hi], in the P lines' order (ranges as del2's; speed and accel are also pos
# mode's registers, clamped to theirs).
SETTINGS = {
    "speed": [60, "deg/s", 1, 250],
    "accel": [344, "deg/s^2", 10, 5000],
    "k": [0.94, "N*m/A", 0.05, 5],
    "r": [1.87, "ohm", 0.2, 20],
    "ke": [1.25, "V*s/rad", 0.05, 10],
    "i_kp": [0.1, "duty/A", 0, 2],
    "i_ki": [10, "duty/(A*s)", 0, 200],
    "i_max": [1.3, "A", 0.1, 2.4],
    "i_hard": [1.4, "A", 0.1, 2.5],
    "i_min_duty": [6, "%", 1, 50],
    "i_lag": [2, "ms", 0, 50],
    "vel_tau": [8, "ms", 0, 100],
    "duty_max": [95, "%", 5, 100],
    "imp_k": [1.5, "N*m/rad", 0, 20],
    "imp_b": [0.25, "N*m*s/rad", 0, 5],
    "imp_ki": [3, "N*m/(rad*s)", 0, 50],
    "imp_i_max": [0.5, "N*m", 0, 1.5],
    "imp_deadband": [1, "deg", 0, 10],
    "tension": [-1.2, "N*m", -2.5, 0.3],
    "runaway_speed": [200, "deg/s", 30, 1000],
    "runaway_time": [50, "ms", 5, 1000],
    "duty_limit": [50, "%", 1, 100],
    "stream": [20, "Hz", 1, 100],
    "voice_threshold": [0.7, "", 0.3, 0.95],
}
WHOLE = ("duty_limit", "stream")
COMMANDS = ("free", "pos", "imp", "duty", "go", "by", "stop", "zero", "wave", "set", "get", "log", "voice", "disp",
            "frame", "reg", "hall", "info", "help")

HELP = [
    "# testbed: monitor everything, move a servo only when told (testbed/README.md).",
    "# One command per line; [s] = 1, 2, 3 or all (none = all); <s> is required.",
    "# free [s] | pos [s] (its own position control, hold here) | imp [s] (del2's law, hold here)",
    "# duty <s> <percent> | go <s> <deg> | by <s> <deg> | stop [s] | zero [s] (here is 0)",
    "# wave <s> <sine|square|triangle> <amp deg> <period s> | wave <s> off",
    "# set <name> <value> | get [name] | log <n> (L line every n cycles, 0 off)",
    "# voice on|off | disp live|pattern|off | disp now | disp full | frame (F lines) | hall",
    "# reg <s> <first> [count] | info | help",
]

# 5 x 7 font: 5 columns per glyph, bit 0 at the top.
FONT = dict(zip("0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ .->^#:|=%+/?", [bytes.fromhex(h) for h in (
    "3E5149453E 00427F4000 4261514946 2141454B31 1814127F10 2745454539 3C4A494930 0171090503 3649494936 064949291E "
    "7E1111117E 7F49494936 3E41414122 7F4141221C 7F49494941 7F09090901 3E4149497A 7F0808087F 00417F4100 2040413F01 "
    "7F08142241 7F40404040 7F020C027F 7F0408107F 3E4141413E 7F09090906 3E4151215E 7F09192946 4649494931 01017F0101 "
    "3F4040403F 1F2040201F 3F4038403F 6314081463 0708700807 6151494543 0000000000 0060600000 0808080808 0041221408 "
    "0402010204 147F147F14 0036360000 00007F0000 1414141414 2313086462 08083E0808 2010080402 0201510906").split()]))


class Servo:
    def __init__(self, sid, volts):
        self.id = sid
        self.x = random.uniform(1200, 2900)  # its position, counts (its own multi-turn count)
        self.v = 0.0                         # counts/s
        self.zero = 0.0                      # counts: pos = (x - zero) * DEG
        self.ctl = FREE
        self.mode = 0                        # register 33
        self.torque = 0                      # register 40
        self.goal = round(self.x)            # register 42
        self.speed_reg, self.accel_reg = pos_registers()  # 46, 41
        self.goal_due = False
        self.since_goal = 0
        self.target = self.pos()             # deg
        self.ref, self.ref_v = self.target, 0.0  # imp: the ramp, deg and deg/s
        self.duty = 0.0                      # duty mode's command, -1..1, + toward +
        self.applied = 0.0                   # what drives the motor, -1..1, + toward +
        self.i_ref = self.i_meas = self.tau = 0.0
        self.wave = 0
        self.center = self.amp = self.phase = 0.0
        self.period = 1.0
        self.supply = volts
        self.volts = round(volts * 10)       # register 62
        self.temp = random.uniform(27, 29)
        self.current = 0                     # register 69
        self.reads = self.fails = 0
        # Registers 0..39: firmware 3.10, model 777, ID, 1 Mbps, delay 0, level 1, limits 0/0, 70 C,
        # 14.0/4.0 V, max torque 1000, phase 0x10, unload 0x2C, LED 0x2F, P D I, min force, dead zones,
        # protection current 230, resolution 1, offset 0, mode 0, 20, 200, 80, speed P, 10, speed I.
        self.eeprom = bytearray([3, 10, 0, 9, 3, sid, 0, 0, 1, 0, 0, 0, 0, 70, 140, 40, 0xE8, 3, 0x10, 0x2C,
                                 0x2F, 32, 32, 0, 16, 0, 1, 1, 230, 0, 1, 0, 0, 0, 20, 200, 80, 10, 10, 10])

    def pos(self):
        return (self.x - self.zero) * DEG


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def setting(name):
    return SETTINGS[name][0]


def pos_registers():
    return (clamp(round(setting("speed") / DEG), 1, 32767), clamp(round(setting("accel") / DEG / 100), 1, 254))


# Moves x toward goal at most at vmax, accelerating and braking at acc (a trapezoid).
def slew(x, v, goal, vmax, acc):
    err = goal - x
    want = math.copysign(min(vmax, math.sqrt(2 * acc * abs(err))), err)
    v += clamp(want - v, -acc * DT, acc * DT)
    x += v * DT
    if (goal - x) * err <= 0:  # arrived (or passed it at the end of the braking)
        return goal, 0.0
    return x, v


def shape(wave, phase):
    if wave == 1:
        return math.sin(2 * math.pi * phase)
    if wave == 2:
        return 1.0 if phase < 0.5 else -1.0
    return 1 - 4 * abs(phase - 0.25) if phase < 0.75 else 4 * phase - 4  # triangle, from 0 rising


# ---- Output (never blocks: lines that don't fit are dropped and counted) ----------------------
master = -1
host = False          # a program has the port open
banner_at = None      # when the connect banner is due (a moment after the open, as the TUI flushes)
out = bytearray()
dropped = 0


def say(line):
    global dropped
    if not host or banner_at is not None:
        return
    data = (line + "\n").encode()
    if len(out) + len(data) > OUT_ROOM:
        dropped += 1
        return
    out.extend(data)


def flush():
    if not out:
        return
    try:
        del out[:os.write(master, out)]
    except OSError:  # full (EAGAIN) or the reader just left (EIO)
        pass


# ---- State -------------------------------------------------------------------------------------
servos = []
t0 = 0.0
cycle = 0
overruns = 0
log_every = 0
emg = [0, 0, 4095, 0]  # sum, count, min, max over the S period
voice_on = True
runs, awake, next_wake, command_at = 0, 0, 0, 0
echo = (-1, 0.0)       # the word of the last run, fading in the next one
heard = None
burst_until = 0.0
content = 1            # 0 off, 1 live, 2 pattern
frame = ok_frames = failed_frames = packets = pkt_max = 0
answering, link_error = -1, 0
frame_due = True
frame_start, shown_at, busy_until = -1e9, -1, 0.0
image = None           # the last frame sent (4000 bytes)
dump = None            # frame dump in progress: [frame, image, next index]
hall_found_at = 0.0


# ---- Control cycle (500 Hz) --------------------------------------------------------------------
def step(s):
    if s.ctl == POS:
        s.since_goal += 1
        if s.goal_due and s.since_goal >= 5:
            write_goal(s)
        s.x, s.v = slew(s.x, s.v, s.goal, s.speed_reg, s.accel_reg * 100)
        s.applied = clamp(s.v / FREE_SPEED + clamp((s.goal - s.x) * 0.003, -0.1, 0.1), -1, 1)
    elif s.ctl == IMP:
        s.ref, s.ref_v = slew(s.ref, s.ref_v, s.target, setting("speed"), setting("accel"))
        p, vel = s.pos(), s.v * DEG
        acc = 144 * (s.ref - p) + 24 * (s.ref_v - vel)  # deg/s^2: critically damped follow, 12 rad/s
        s.v += acc / DEG * DT
        s.x += s.v * DT
        # The law's torque: the impedance on the error, plus what the motion takes (inertia 0.011 kg*m^2,
        # friction 0.063 N*m).
        err = s.ref - p if abs(s.ref - p) > setting("imp_deadband") else 0
        tau = setting("imp_k") * math.radians(err) + setting("imp_b") * math.radians(s.ref_v - vel)
        tau += 0.011 * math.radians(acc) + (math.copysign(0.063, vel) if abs(vel) > 1 else 0)
        s.tau = clamp(tau, setting("tension"), setting("k") * setting("i_max"))
        s.i_ref = s.tau / setting("k")
        s.i_meas = s.i_ref + random.gauss(0, 0.02)
        duty = (s.i_ref * setting("r") + setting("ke") * math.radians(vel)) / max(s.volts / 10, 1)
        s.applied = clamp(duty, -setting("duty_max") / 100, setting("duty_max") / 100)
    elif s.ctl == DUTY:
        s.applied = s.duty
        want = s.duty * FREE_SPEED if abs(s.duty) > 0.03 else 0  # below 3 % friction wins
        s.v += (want - s.v) * DT / 0.05
        s.x += s.v * DT
    else:
        s.applied = 0.0
        s.v = s.v * (1 - DT / 0.1) if abs(s.v) > 1 else 0.0  # coasts to a stop
        s.x += s.v * DT


def write_goal(s):
    goal = round(s.x) + round(s.target / DEG - (s.x - s.zero))
    if abs(goal) <= 30000:
        s.goal = goal
        s.speed_reg, s.accel_reg = pos_registers()
    s.goal_due, s.since_goal = False, 0


def control():
    global cycle
    cycle += 1
    amps = sum(s.current for s in servos) * 0.0065
    for s in servos:
        if random.random() < 1e-4:
            s.fails += 1
        else:
            s.reads += 1
        if s.wave:
            s.phase = (s.phase + DT / s.period) % 1
            s.target = s.center + s.amp * shape(s.wave, s.phase)
            s.goal_due = s.ctl == POS
        step(s)
        s.current = max(0, round(abs(s.applied) * 1.2 / 0.0065 + random.gauss(0, 1)))
        s.volts = round((s.supply - 0.25 * amps + random.gauss(0, 0.02)) * 10)
        s.temp += (27.5 + 12 * s.current * 0.0065 - s.temp) * DT / 200
    a = clamp(round(random.gauss(2048, 25)), 0, 4095)  # EMG input, not connected
    emg[0] += a
    emg[1] += 1
    emg[2], emg[3] = min(emg[2], a), max(emg[3], a)
    if log_every and cycle % log_every == 0:
        say("L %d %s" % (cycle * 2000, " ".join(log_group(s) for s in servos)))


def log_group(s):
    duty = 0 if s.ctl in (FREE, POS) else round(s.applied * 1000)
    i_meas = round(s.i_meas * 1000) if s.ctl == IMP else 0
    return "%d,%d,%d,%d,%d,%d,%d" % (s.ctl, round(s.pos() * 100), round(s.target * 100), round(ref(s) * 100),
                                     duty, round(s.current * 6.5), i_meas)


def ref(s):
    return s.ref if s.ctl == IMP else s.target if s.ctl == POS else s.pos()


# ---- Telemetry ---------------------------------------------------------------------------------
def servo_group(s):
    imp = s.ctl == IMP
    vel = round(s.v)  # register 58, counts/s
    f = [s.id, 1, s.ctl, round(s.pos() * 100), round(s.target * 100), round(ref(s) * 100), round(vel * DEG * 10),
         0 if s.ctl in (FREE, POS) else round(s.applied * 1000), round(-s.applied * 1000) if s.torque else 0,
         round(s.current * 6.5), s.volts, round(s.temp), 0, int(abs(vel) > 10), s.torque, s.mode, s.goal,
         s.speed_reg, 1000, 1 if imp else -1, round(s.i_ref * 1000) if imp else 0,
         round(s.i_meas * 1000) if imp else 0, round(s.tau * 1000) if imp else 0, s.wave, s.reads, s.fails,
         round(s.x)]
    return ",".join(str(v) for v in f)


def telemetry(now):
    ms = round(now * 1000)
    e = (emg[0] // emg[1], emg[2], emg[3]) if emg[1] else (-1, -1, -1)
    emg[:] = [0, 0, 4095, 0]
    chip = round(450 + 20 * math.sin(now / 90) + random.gauss(0, 2))
    say("S %d %d %d %d %d %d %d %d %d %d %s" % (ms, round(random.gauss(82, 3)), random.randint(105, 140), overruns,
        dropped, chip, random.randint(238000, 246000), *e, " ".join(servo_group(s) for s in servos)))
    found = now >= hall_found_at
    b = 7 + 5 * math.sin(now * 2 * math.pi / 23)  # mT, slowly turning
    th, ph = now * 2 * math.pi / 17, 0.6 * math.sin(now / 11)
    xyz = [b * math.cos(ph) * math.cos(th), b * math.cos(ph) * math.sin(th), b * math.sin(ph)]
    say("H %d %d %d %d %d %d %d 0 1" % (ms, found, *(round(v * 1000 + random.gauss(0, 20)) for v in xyz),
        round(270 + 5 * math.sin(now / 60) + random.gauss(0, 1)), round(now * 100)))
    loud = 200 if now < burst_until else 0
    l, r = -450 + loud + random.gauss(0, 15), -455 + loud + random.gauss(0, 15)
    say("A %d %d %d %d %d 0 %d %d %d %d" % (ms, l, r, max(l, r) + 110 + random.gauss(0, 10),
        -520 + 10 * math.sin(now / 30), voice_on, awake, round(162 + random.gauss(0, 4)) if voice_on else 0,
        round(10500 + random.gauss(0, 150))))
    since = ms - shown_at if shown_at >= 0 else -1
    say("D %d %d %d %d %d %d %d %d %d %d %d" % (ms, answering, link_error, content, frame, ok_frames, failed_frames,
        packets, pkt_max, since, now < busy_until))


# ---- Voice (a network run every 160 ms) --------------------------------------------------------
def probabilities(k, p):
    w = [random.random() * 0.02 for _ in LABELS]
    w[0] += random.uniform(0.3, 0.8)
    w[1] += random.uniform(0.05, 0.3)
    if k >= 0:
        rest = sum(w) - w[k]
        w = [x * (1 - p) / rest for x in w]
        w[k] = p
    t = sum(w)
    pm = [round(x * 1000 / t) for x in w]
    pm[pm.index(max(pm))] += 1000 - sum(pm)
    return pm


def voice_run(now):
    global runs, awake, next_wake, command_at, echo, heard, burst_until
    runs += 1
    k = -1
    if runs == next_wake:
        k = WAKE
        next_wake = runs + random.randint(40, 110)  # every 6..18 s
    elif runs == command_at:
        k = random.choice(range(2, 20) if random.random() < 0.3 else range(13, 20))
    elif random.random() < 0.003:
        k = random.choice([w for w in range(2, 20) if w != WAKE])  # a stray word
    p, snr = (random.uniform(0.66, 0.97), random.uniform(14, 30)) if k >= 0 else (0.0, random.uniform(0, 8))
    pm = probabilities(*((k, p) if k >= 0 else echo))
    echo = (k, p * 0.6) if k >= 0 else (-1, 0.0)
    if k >= 0:
        burst_until = now + 0.5
        if p < setting("voice_threshold"):
            k = -1
    event = 0
    if k == WAKE:
        event, awake = 1, 19
        command_at = runs + random.randint(4, 14) if random.random() < 0.8 else 0
        say("# voice: computer p=%.2f snr=%.0f -> listening for 3 s" % (p, snr))
    elif k >= 0 and (awake or k == STOP_WORD):
        event, awake, heard = 2, 0, LABELS[k]
        say("# voice: %s p=%.2f snr=%.0f" % (LABELS[k], p, snr))
    elif k >= 0:
        event = 3
        say('# voice: %s p=%.2f snr=%.0f -> ignored (say "computer" first)' % (LABELS[k], p, snr))
    elif awake:
        awake -= 1
        if not awake:
            event = 4
            say("# voice: no command; asleep")
    score = round(p * 1000) if k >= 0 else max(pm[2:])
    say("V %d %d %d %d %d %s" % (round(now * 1000), round(snr * 10), k, score, event, " ".join(map(str, pm))))


# ---- Display: what the testbed draws (250 x 122 as seen, rotation 1) ---------------------------
def pixel(img, x, y, on=True):
    if 0 <= x < 250 and 0 <= y < 122:
        i, m = x * 16 + (121 - y) // 8, 0x80 >> ((121 - y) & 7)
        img[i] = img[i] | m if on else img[i] & ~m


def box(img, x, y, w, h, on=True):
    for i in range(x, x + w):
        for j in range(y, y + h):
            pixel(img, i, j, on)


def text(img, x, y, s, scale=1, on=True):
    for c in s.upper():
        for i, col in enumerate(FONT.get(c, FONT["?"])):
            for j in range(7):
                if col >> j & 1:
                    box(img, x + i * scale, y + j * scale, scale, scale, on)
        x += 6 * scale


def draw_live(now):
    img = bytearray(4000)
    box(img, 0, 0, 250, 13)
    text(img, 3, 3, "BRAZO TESTBED SIM", 1, False)
    t = int(now)
    up = "%d:%02d:%02d" % (t // 3600, t // 60 % 60, t % 60)
    text(img, 247 - 6 * len(up), 3, up, 1, False)
    for i, s in enumerate(servos):
        y = 17 + i * 31
        text(img, 3, y, "M%d %s" % (s.id, CTL_NAMES[s.ctl]))
        text(img, 3, y + 12, "%d.%dV" % (s.volts // 10, s.volts % 10))
        text(img, 60, y + 4, "%.1f" % s.pos(), 2)
        text(img, 170, y + 8, "> %.1f" % s.target)
    box(img, 0, 110, 250, 1)
    b = 7 + 5 * math.sin(now * 2 * math.pi / 23)
    text(img, 3, 113, "|B| %.1f MT   HEARD %s" % (b, heard or "-"))
    return img


def draw_pattern(n):
    img = bytearray(4000)
    box(img, 0, 0, 250, 1)
    box(img, 0, 121, 250, 1)
    box(img, 0, 0, 1, 122)
    box(img, 249, 0, 1, 122)
    for x, y, label, lx in ((2, 2, "TL", 22), (232, 2, "TR", 216), (2, 104, "BL", 22), (232, 104, "BR", 216)):
        box(img, x, y, 16, 16)
        text(img, lx, y + 5, label)
    for i in range(8):
        for j in range(8):
            if (i + j) % 2 == 0:
                box(img, 105 + 5 * i, 42 + 5 * j, 5, 5)
    s = "TESTBED PATTERN #%d" % n
    text(img, 125 - 3 * len(s), 92, s)
    text(img, 113, 4, "UP ^")
    return img


def display(now):
    global frame, ok_frames, failed_frames, packets, pkt_max, answering, link_error
    global frame_due, frame_start, shown_at, busy_until, image
    if busy_until and now >= busy_until:  # the frame's 51 packets went out
        busy_until = 0.0
        packets += 51
        pkt_max = max(pkt_max, random.randint(2700, 3100))
        if random.random() < 0.02:
            failed_frames += 1
            answering, link_error = 0, 2
        else:
            ok_frames += 1
            answering, link_error = 1, 0
            shown_at = round(now * 1000)
    if busy_until or content == 0 or not (frame_due or (content == 1 and now - frame_start >= 2)):
        return
    frame += 1
    frame_due = False  # (full refreshes: the first, after disp full, every 60th; nothing to see here)
    image = draw_pattern(frame) if content == 2 else draw_live(now)
    frame_start, busy_until = now, now + 51 * 0.004


# ---- Commands ----------------------------------------------------------------------------------
def pick(tok):
    if tok is None or tok == "all":
        return servos
    return [s for s in servos if tok == str(s.id)] or None


def number(tok):
    try:
        v = float(tok)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


# Applies f(s, arg) to each servo; f returns None or why it refused. OK if at least one accepted.
def each(cmd, sel, f, arg=None):
    ok = 0
    for s in sel:
        why = f(s, arg)
        if why:
            say("# M%d: %s" % (s.id, why))
        else:
            ok += 1
    say("OK %s" % cmd if ok else "ERR %s: no servo accepted it" % cmd)


def no_power(s):
    if s.volts < 60:
        return "no servo power (%d.%d V)" % (s.volts // 10, s.volts % 10)


def op_free(s, arg):
    s.ctl, s.mode, s.torque, s.duty, s.wave = FREE, 0, 0, 0.0, 0
    s.i_ref = s.i_meas = s.tau = 0.0


def op_pos(s, arg):
    why = no_power(s)
    if why:
        return why
    s.ctl, s.mode, s.torque, s.duty, s.wave = POS, 0, 1, 0.0, 0
    s.goal, s.target = round(s.x), s.pos()
    s.speed_reg, s.accel_reg = pos_registers()
    s.goal_due, s.since_goal = False, 0
    s.i_ref = s.i_meas = s.tau = 0.0


def activate(s, ctl):
    why = no_power(s)
    if why:
        return why
    s.ctl, s.mode, s.torque, s.duty, s.wave = ctl, 2, 1, 0.0, 0
    s.target = s.ref = s.pos()
    s.ref_v = 0.0


def op_imp(s, arg):
    return activate(s, IMP)


def op_duty(s, d):
    if s.ctl != DUTY:
        why = activate(s, DUTY)
        if why:
            return why
    s.duty = d


def set_target(s, deg):
    if s.ctl == POS:
        goal = round(s.x) + round(deg / DEG - (s.x - s.zero))
        if abs(goal) > 30000:
            return "goal %d outside +-30000 counts" % goal
        s.goal_due = True
    s.target = deg


def op_go(s, deg):
    if s.ctl in (FREE, DUTY):
        return "%s: pos or imp first" % CTL_NAMES[s.ctl]
    why = set_target(s, deg)
    if not why:
        s.wave = 0
    return why


def op_by(s, deg):
    return op_go(s, s.target + deg)


def op_stop(s, arg):
    s.wave = 0
    if s.ctl == POS:
        set_target(s, s.pos())
    elif s.ctl == IMP:
        s.target, s.ref_v = s.ref, 0.0
    elif s.ctl == DUTY:
        return op_pos(s, None)


def op_zero(s, arg):
    p = s.pos()
    s.zero = s.x
    s.target -= p
    s.ref -= p
    s.center -= p


def op_wave(s, w):
    if s.ctl in (FREE, DUTY):
        return "%s: pos or imp first" % CTL_NAMES[s.ctl]
    if w is None:
        if s.wave:
            s.wave = 0
            set_target(s, s.center)
        return
    s.wave, s.amp, s.period = w
    s.center, s.phase = s.target, 0.0


def registers(s):
    r = s.eeprom + bytearray(88)
    native = round(s.x)
    load = round(-s.applied * 1000) if s.torque else 0
    duty = round(-s.applied * 1000) if s.mode == 2 else 0
    r[33], r[40], r[41], r[55] = s.mode, s.torque, s.accel_reg, 1
    for at, v, bit in ((42, s.goal, 15), (44, duty, 10), (46, s.speed_reg, 15), (48, 1000, 15),
                       (56, native, 15), (58, round(s.v), 15), (60, load, 10), (69, s.current, 15)):
        v = -v | 1 << bit if v < 0 else v
        r[at], r[at + 1] = v & 0xFF, v >> 8 & 0xFF
    r[62], r[63], r[66] = s.volts, round(s.temp), int(abs(s.v) > 10)
    return r


def banner(now):
    say("# testbed v1 (simulated), %d Hz, stream %g Hz, overruns %d, dropped lines %d" %
        (RATE, setting("stream"), overruns, dropped))
    for line in HELP:
        say(line)
    for s in servos:
        say("R %d %s" % (s.id, bytes(registers(s)[:40]).hex().upper()))
    for name in SETTINGS:
        print_setting(name)
    for s in servos:
        say("# M%d online (%d.%d V, %d C), %s" % (s.id, s.volts // 10, s.volts % 10, round(s.temp), CTL_NAMES[s.ctl]))
    say("# hall: TMAG5273 (x1) found at 0x35" if now >= hall_found_at else "# hall: looking for the TMAG5273")
    say("# voice %s: tc_m int8 (simulated), threshold %.2f" % ("on" if voice_on else "off", setting("voice_threshold")))
    say("# display: %s at 0x42, content %s" % ("answering" if answering == 1 else "no answer",
                                                ["off", "live", "pattern"][content]))


def print_setting(name):
    v, unit = SETTINGS[name][:2]
    say("P %s %g %s" % (name, v, unit))


def command(line, now):
    global log_every, voice_on, content, frame_due, dump, hall_found_at
    w = line.lower().split()[:6]
    if not w:
        return
    cmd, a = w[0], w[1:] + [None] * 4
    sel = pick(a[0])
    if cmd in ("free", "pos", "imp", "stop", "zero") and sel and len(w) <= 2:
        each(cmd, sel, {"free": op_free, "pos": op_pos, "imp": op_imp, "stop": op_stop, "zero": op_zero}[cmd])
    elif cmd == "duty":
        d = number(a[1])
        if a[0] is None or not sel or d is None:
            return say("ERR duty: duty <s> <percent>")
        if abs(d) > 100:
            return say("ERR duty: %g %% is outside -100..100" % d)
        lim = setting("duty_limit")
        each(cmd, sel, op_duty, clamp(d, -lim, lim) / 100)
    elif cmd in ("go", "by"):
        deg = number(a[1])
        if a[0] is None or not sel or deg is None:
            return say("ERR %s: %s <s> <deg>" % (cmd, cmd))
        each(cmd, sel, op_go if cmd == "go" else op_by, deg)
    elif cmd == "wave":
        if a[0] is None or not sel or a[1] not in WAVES:
            return say("ERR wave: wave <s> <sine|square|triangle> <amp deg> <period s> | wave <s> off")
        if a[1] == "off":
            return each(cmd, sel, op_wave)
        amp, period = number(a[2]), number(a[3])
        if amp is None or period is None or not 0 <= amp <= 720 or not 0.2 <= period <= 60:
            return say("ERR wave: amp 0..720 deg, period 0.2..60 s")
        each(cmd, sel, op_wave, (WAVES.index(a[1]), amp, period))
    elif cmd == "set":
        v = number(a[1])
        if a[0] is None or v is None:
            return say("ERR set: set <name> <value>")
        if a[0] not in SETTINGS:
            return say("ERR set: unknown name (get lists them)")
        unit, lo, hi = SETTINGS[a[0]][1:]
        whole = a[0] in WHOLE
        if not lo <= v <= hi or (whole and v != int(v)):
            return say("ERR set: %s %g %s is outside %g..%g%s" % (a[0], v, unit, lo, hi, " (whole)" if whole else ""))
        SETTINGS[a[0]][0] = int(v) if whole else v
        for s in servos:
            s.goal_due |= s.ctl == POS and a[0] in ("speed", "accel")  # new registers with the next goal
        print_setting(a[0])
        say("OK set")
    elif cmd == "get":
        if a[0] is not None and a[0] not in SETTINGS:
            return say("ERR get: unknown name")
        for name in [a[0]] if a[0] else SETTINGS:
            print_setting(name)
        say("OK get")
    elif cmd == "log":
        n = number(a[0])
        if n is None or n < 0 or n != int(n):
            return say("ERR log: log <n> (0 off)")
        log_every = int(n)
        say("OK log %d" % log_every)
    elif cmd == "voice" and a[0] in ("on", "off"):
        voice_on = a[0] == "on"
        say("OK voice %s" % a[0])
    elif cmd == "disp" and a[0] in ("live", "pattern", "off", "now", "full"):
        if a[0] in ("live", "pattern", "off"):
            content = ["off", "live", "pattern"].index(a[0])
        if a[0] == "now" and content == 0:
            return say("ERR disp: content is off (disp live or disp pattern)")
        frame_due |= a[0] in ("live", "pattern", "now")
        say("OK disp %s" % a[0])
    elif cmd == "frame":
        if image is None:
            return say("ERR frame: no frame shown yet")
        dump = [frame, bytes(image), 0]
        say("OK frame %d" % frame)
    elif cmd == "reg":
        first, count = number(a[1]), number(a[2]) if a[2] else 1
        if a[0] in (None, "all") or not sel or first is None or count is None or first != int(first) or \
                count != int(count) or not 0 <= first <= 255 or not 1 <= count <= 64:
            return say("ERR reg: reg <s> <first> [count 1..64] (one servo)")
        first, count = int(first), int(count)
        r = registers(sel[0]) + bytearray(256)
        say("# M%d reg %d+%d: %s" % (sel[0].id, first, count, " ".join("%02X" % b for b in r[first:first + count])))
        say("OK reg")
    elif cmd == "hall":
        hall_found_at = now + 0.05
        say("# hall: TMAG5273 (x1) found at 0x35")
        say("OK hall")
    elif cmd == "info":
        banner(now)
        say("OK info")
    elif cmd in ("help", "?"):
        for line in HELP:
            say(line)
        say("OK help")
    elif cmd in COMMANDS:
        say("ERR %s: bad arguments (help)" % cmd)
    else:
        say("ERR %s: unknown command (help)" % cmd)


# ---- Main loop ---------------------------------------------------------------------------------
def main():
    global master, host, banner_at, out, t0, cycle, overruns, next_wake, dump
    ap = argparse.ArgumentParser(description="A simulated testbed Teensy on a pseudo-terminal.")
    ap.add_argument("--seed", type=int, help="random seed (repeatable runs)")
    random.seed(ap.parse_args().seed)
    servos.extend([Servo(1, 8.2), Servo(2, 8.2), Servo(3, float(os.environ.get("SIM_M3_VOLTS", "8.2")))])
    next_wake = random.randint(20, 60)

    master, slave = pty.openpty()
    tty.setraw(slave)  # no echo, no CR/LF translation; it stays so for every later open
    path = os.ttyname(slave)
    os.close(slave)
    os.set_blocking(master, False)
    print(path, flush=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    poller = select.poll()
    poller.register(master, select.POLLIN)
    stdin = sys.stdin.fileno()

    t0 = time.monotonic()
    line = bytearray()
    next_stream = next_voice = 0.0
    while True:
        now = time.monotonic() - t0
        due = int(now * RATE)
        if due - cycle > RATE:  # more than a second behind (suspended): skip it
            overruns += due - cycle - RATE
            cycle = due - RATE
        while cycle < due:
            control()

        # The port: POLLHUP while no program has the slave open.
        ev = poller.poll(0)
        hup = bool(ev and ev[0][1] & select.POLLHUP)
        if hup == host:
            host = not hup
            if not host:  # nothing stale for the next program (on the open, it may have written already)
                termios.tcflush(master, termios.TCIOFLUSH)
            out.clear()
            line.clear()
            dump = None
            banner_at = now + 0.05 if host else None
        if banner_at is not None and now >= banner_at:
            banner_at = None
            banner(now)
        if host and banner_at is None and ev and ev[0][1] & select.POLLIN:  # (commands wait for the banner)
            try:
                data = os.read(master, 4096)
            except OSError:
                data = b""
            for c in data:
                if c in b"\r\n":
                    if len(line) > 159:
                        say("ERR line: too long (159 characters at most)")
                    elif line:
                        command(line.decode(errors="replace"), now)
                    line.clear()
                elif len(line) < 1000:
                    line.append(c)

        if now >= next_stream:
            next_stream = max(next_stream + 1 / setting("stream"), now)
            telemetry(now)
        if now >= next_voice:
            next_voice = max(next_voice + 0.16, now)
            if voice_on:
                voice_run(now)
        display(now)
        while dump and len(out) < OUT_ROOM // 2:  # the frame dump, as the USB buffers drain
            n, img, i = dump
            if i == 50:
                say("F %d end" % n)
                dump = None
            else:
                say("F %d %d %s" % (n, i, img[i * 80:i * 80 + 80].hex().upper()))
                dump[2] += 1
        flush()

        r, _, _ = select.select([stdin, master] if host else [stdin], [], [], 0.002)  # wakes on a hangup too
        if stdin not in r:
            continue
        if not os.read(stdin, 4096):
            return  # stdin closed: the program that started us is gone


if __name__ == "__main__":
    main()
