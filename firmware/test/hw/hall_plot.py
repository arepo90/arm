#!/usr/bin/env python3
"""Live plot of the elbow's field from del2 (src/main.c): X, Y, Z and |B| in mT over the last 30 s.

    python3 test/hw/hall_plot.py [--port /dev/ttyACM0] [--record data/hall/<name>.csv]

Polls del2's `hall xyz` 50 times a second (the sensor's last reading) and `hall` twice a second
(the calibration and the closure), and draws the three axes and |B| on one graph with the
calibration (hall_open, hall_closed) as dashed lines. Keys in the window: o = `hall open` (arm
straight), c = `hall closed` (arm fully bent), r = reset the min/max of |B|. Needs `hall on`. Holds
the serial port while open: close it before other tools or uploads. Reconnects if the USB link drops.
--record writes every reading as CSV: t s, x, y, z, |B|, filtered |B| (mT).
"""
import argparse
import collections
import glob
import re
import threading
import time

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import serial

WINDOW_S = 30
XYZ = re.compile(r"OK hall xyz (-?[0-9.]+) (-?[0-9.]+) (-?[0-9.]+) ([0-9.]+) ([0-9.]+)")
HALL = re.compile(r"open ([0-9.]+), closed ([0-9.]+), closure (-?[0-9]+) %")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--record")
    args = ap.parse_args()
    port = args.port
    rec = open(args.record, "w", buffering=1) if args.record else None
    if rec:
        rec.write("t,x,y,z,b,b_filtered\n")
    lock = threading.Lock()
    data = collections.deque()  # (t, x, y, z, |B|)
    state = {"open": 0.0, "closed": 0.0, "closure": -100, "lo": None, "hi": None, "note": "", "port": None}
    t0 = time.time()

    def connect():
        while True:
            try:
                return serial.Serial(port or (glob.glob("/dev/serial/by-id/*Teensy*") or ["/dev/ttyACM0"])[0],
                                     timeout=0.02)
            except (serial.SerialException, OSError):
                time.sleep(0.3)

    def reader():
        s = connect()
        state["port"] = s
        buf = b""
        next_xyz = next_hall = 0.0
        while True:
            t = time.time() - t0
            try:
                if t >= next_xyz:
                    s.write(b"hall xyz\n")
                    next_xyz = t + 0.02
                if t >= next_hall:
                    s.write(b"hall\n")
                    next_hall = t + 0.5
                buf += s.read(65536)
            except (serial.SerialException, OSError):
                with lock:
                    state["note"] = "USB link dropped; reconnecting"
                s.close()
                s = connect()
                state["port"] = s
                buf = b""
                continue
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode(errors="replace")
                with lock:
                    m = XYZ.search(line)
                    if m:
                        x, y, z, mag, filtered = (float(m.group(i)) for i in range(1, 6))
                        data.append((t, x, y, z, mag))
                        if rec:
                            rec.write(f"{t:.3f},{x},{y},{z},{mag},{filtered}\n")
                        while data and data[0][0] < t - WINDOW_S:
                            data.popleft()
                        state["lo"] = mag if state["lo"] is None else min(state["lo"], mag)
                        state["hi"] = mag if state["hi"] is None else max(state["hi"], mag)
                        continue
                    m = HALL.search(line)
                    if m:
                        state.update(open=float(m.group(1)), closed=float(m.group(2)), closure=int(m.group(3)))
                    elif line.startswith(("ERR", "# hall: open", "# hall: closed")):
                        state["note"] = line[:100]

    threading.Thread(target=reader, daemon=True).start()

    fig, ax = plt.subplots(figsize=(11, 5.5))
    fig.canvas.manager.set_window_title("elbow field")
    lines = {k: ax.plot([], [], lw=lw, label=k, color=c)[0]
             for k, lw, c in (("X", 1.2, "tab:blue"), ("Y", 1.2, "tab:orange"), ("Z", 1.2, "tab:green"),
                              ("|B|", 2.5, "black"))}
    cal = {k: ax.axhline(0, ls="--", lw=1, color=c, visible=False) for k, c in (("open", "tab:gray"), ("closed", "tab:red"))}
    ax.axhline(0, lw=0.5, color="gray")
    text = ax.text(0.01, 0.97, "", transform=ax.transAxes, va="top", family="monospace")
    ax.legend(loc="upper right")
    ax.set_xlabel("s")
    ax.set_ylabel("mT")
    ax.set_title("o: arm straight (hall open)   c: fully bent (hall closed)   r: reset min/max")

    def key(ev):
        s = state["port"]
        if ev.key in ("o", "c") and s:
            try:
                s.write(b"hall open\n" if ev.key == "o" else b"hall closed\n")
            except (serial.SerialException, OSError):
                pass
        elif ev.key == "r":
            with lock:
                state["lo"] = state["hi"] = None

    fig.canvas.mpl_connect("key_press_event", key)

    def draw(_):
        with lock:
            pts = list(data)
            st = dict(state)
        if not pts:
            text.set_text(st["note"] or "waiting for readings (hall on?)")
            return list(lines.values()) + [text]
        t = [p[0] - pts[-1][0] for p in pts]
        for i, k in enumerate(("X", "Y", "Z", "|B|")):
            lines[k].set_data(t, [p[i + 1] for p in pts])
        top = max(max(max(abs(v) for v in p[1:]) for p in pts), st["open"], st["closed"]) * 1.15 + 0.2
        ax.set_xlim(-WINDOW_S, 0)
        ax.set_ylim(-top, top)
        for k in ("open", "closed"):
            cal[k].set_ydata([st[k]] * 2)
            cal[k].set_visible(st[k] > 0)
        x, y, z, mag = pts[-1][1:]
        closure = f"{st['closure']} %" if st["closure"] >= 0 else "not calibrated"
        text.set_text(f"X {x:7.2f}  Y {y:7.2f}  Z {z:7.2f}  |B| {mag:6.2f} mT\n"
                      f"|B| min {st['lo']:.2f}  max {st['hi']:.2f}  swing {st['hi'] - st['lo']:.2f}\n"
                      f"open {st['open']:.2f}  closed {st['closed']:.2f}  closure {closure}\n{st['note']}")
        return list(lines.values()) + [text]

    anim = animation.FuncAnimation(fig, draw, interval=100, cache_frame_data=False)  # noqa: F841 (kept alive)
    plt.show()


if __name__ == "__main__":
    main()
