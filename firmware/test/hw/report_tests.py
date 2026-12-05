#!/usr/bin/env python3
"""Guided hand tests for the final report: bottle mission, spoken words, talk (false triggers), EMG clenches.

    python3 test/hw/report_tests.py bottle [--n 10] [--input usb|voice|elbow] [--hold 10]
    python3 test/hw/report_tests.py voice [--n 6]      # open close point hold stop, n times each, shuffled
    python3 test/hw/report_tests.py talk [--s 60]      # talk normally: count words the hand takes as commands
    python3 test/hw/report_tests.py emg [--n 20] [--rest 30]

Run it in a terminal next to the hand: it tells you what to do and waits for Enter where it needs you.
Every line from del2 goes to data/report/<date>_<test>_<time>.log (as del2_run.py --raw writes it), and one
JSON line per trial to data/report/<date>_<test>_<time>.jsonl. Sends only commands (status, log, word,
emg on); saves no setting. Holds the port: close other consoles first.
"""
import argparse
import glob
import json
import os
import queue
import random
import re
import sys
import threading
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument("test", choices=["bottle", "voice", "talk", "emg"])
ap.add_argument("--n", type=int)
ap.add_argument("--input", default="usb", choices=["usb", "voice", "elbow"])
ap.add_argument("--hold", type=float, default=10)
ap.add_argument("--s", type=float, default=60)
ap.add_argument("--rest", type=float, default=30)
args = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
out_dir = os.path.join(here, "..", "..", "data", "report")
os.makedirs(out_dir, exist_ok=True)
stem = os.path.join(out_dir, time.strftime("%Y-%m-%d_") + args.test + ("_" + args.input if args.test == "bottle"
                                                                      else "") + time.strftime("_%H%M"))
raw = open(stem + ".log", "w", buffering=1)
results = open(stem + ".jsonl", "w", buffering=1)
t0 = time.time()
msgs = queue.Queue()  # (host s, '#' line)
volts = [0.0]         # last servo supply voltage seen (S lines)
port = [None]
show = re.compile(r"# (M\d (contact|open|closed|reached|crept|let go|release)|voice|emg|battery|usb|hall: (paused|foll))"
                  r"|^ERR")


def open_port():
    while True:
        try:
            return serial.Serial((glob.glob("/dev/serial/by-id/*Teensy*") or ["/dev/ttyACM0"])[0], timeout=0.05)
        except (serial.SerialException, OSError):
            time.sleep(0.2)


def reader():
    buf = b""
    while True:
        try:
            buf += port[0].read(65536)
        except (serial.SerialException, OSError):
            print("  (USB link dropped; reconnecting)", flush=True)
            port[0].close()
            port[0] = open_port()
            buf = b""
            continue
        *lines, buf = buf.split(b"\n")
        for b in lines:
            line = b.decode(errors="replace").rstrip()
            t = time.time() - t0
            raw.write(f"{t:.3f} {line}\n")
            if line.startswith("S "):
                v = [int(p.split(",")[12]) / 10 for p in line.split()[4:7] if p.count(",") == 14]
                if v:
                    volts[0] = max(v)
            elif line.startswith(("#", "ERR")):
                msgs.put((t, line))
                if show.search(line):
                    print(f"  {line[:150]}", flush=True)


def send(cmd):
    raw.write(f"{time.time() - t0:.3f} > {cmd}\n")
    port[0].write((cmd + "\n").encode())


def drain():
    while not msgs.empty():
        msgs.get()


def collect(seconds, stop=None):
    """'#' lines for `seconds`, or until stop(lines) is true."""
    end, got = time.time() + seconds, []
    while time.time() < end:
        try:
            got.append(msgs.get(timeout=0.05)[1])
        except queue.Empty:
            pass
        if stop and stop(got):
            break
    return got


def ask(prompt, choices=None):
    while True:
        a = input(f"\n>>> {prompt} ").strip().lower()
        if not choices or a in choices:
            return a
        print(f"    answer one of: {' '.join(choices)}")


def record(**kw):
    kw["t"] = round(time.time() - t0, 1)
    kw["volts"] = volts[0]
    results.write(json.dumps(kw) + "\n")


def contacts(lines):
    out = {}
    for ln in lines:
        m = re.match(r"# M(\d) (contact at ([\d.]+)|reached its closed limit)", ln)
        if m:
            out["M" + m.group(1)] = float(m.group(3)) if m.group(3) else "no contact"
    return out


port[0] = open_port()
threading.Thread(target=reader, daemon=True).start()
time.sleep(0.5)
send("status")
for line in collect(1.5):
    if re.match(r"# (M\d active|voice|emg|last reset|del2 v1|battery)", line):
        print("  " + line[:150])
print(f"\nLogging to {stem}.log  (battery {volts[0]:.1f} V)")

if args.test == "bottle":
    n = args.n or 10
    send("log 10")  # L lines at 50 Hz: angle, current, supply current for the plots and the energy estimate
    how = {"usb": ("Press Enter: the script sends 'close'", "Press Enter: the script sends 'open'"),
           "voice": ("Press Enter, then say \"computer ... close\" (repeat it if nothing happens)",
                     "Press Enter, then say \"computer ... open\""),
           "elbow": ("Press Enter, then bend the elbow fully", "Press Enter, then straighten the elbow fully")}[args.input]
    done = 0
    for k in range(1, n + 1):
        print(f"\n===== Trial {k} of {n} ({args.input}) =====")
        ask("Put the full 500 mL bottle in the hand, upright against the palm. " + how[0] + ".")
        drain()
        t_cmd = time.time()
        if args.input == "usb":
            send("word close")
        got = collect(20, lambda ls: len(contacts(ls)) == 3)
        c = contacts(got)
        t_close = round(time.time() - t_cmd, 2)
        print(f"  contacts: {c or 'none'} after {t_close} s")
        tries = int(ask("How many times did you say it?", [str(i) for i in range(1, 10)])) if args.input == "voice" else 1
        # Firm grip before lifting, as in the logged runs of 2026-11-27: a second close (the elbow: fully bent).
        ask({"usb": "Press Enter: the script sends 'close' again (firm grip).",
             "voice": "Press Enter, then say \"computer ... close\" again (firm grip).",
             "elbow": "Bend the elbow fully if it isn't (firm grip), then press Enter."}[args.input])
        drain()
        if args.input == "usb":
            send("word close")
        got += collect(3, lambda ls: any("gripping harder" in x for x in ls)) + collect(1.5)
        ask(f"Lift the hand with the bottle about 10 cm and keep it still. Press Enter when it is up ({args.hold:.0f} s hold).")
        for s in range(int(args.hold), 0, -1):
            print(f"  hold ... {s}", end="\r", flush=True)
            got += collect(1)
        print("  hold ... done ")
        events = [ln for ln in got if re.search(r"closed \d+ deg past|crept|let go", ln)]
        held = ask("Did the bottle stay in the hand for the whole hold? y = held still, s = held but slipped, "
                   "n = dropped", ["y", "s", "n"])
        ask("Put the bottle down on the table. " + how[1] + ".")
        drain()
        if args.input == "usb":
            send("word open")
        opened = collect(12, lambda ls: sum(bool(re.match(r"# M\d (open|release done|let go)", x)) for x in ls) >= 3)
        released = ask("Did the hand let go of the bottle cleanly? y/n", ["y", "n"])
        note = input(">>> Note (optional, Enter to skip): ").strip()
        ok = c and len(c) == 3 and held in "ys" and released == "y"
        done += bool(ok)
        record(trial=k, input=args.input, contacts=c, time_to_contacts=t_close, voice_tries=tries, held=held,
               released=released, grip_events=events, open_lines=[x for x in opened if x.startswith("# M")], note=note,
               success=bool(ok))
        print(f"  trial {k}: {'SUCCESS' if ok else 'FAILED'}  ({done} of {k} so far)")
    send("log 0")
    print(f"\nBottle mission: {done} of {n} successful.")

elif args.test == "voice":
    n = args.n or 6
    words = ["open", "close", "point", "hold", "stop"] * n
    random.shuffle(words)
    ask(f"{len(words)} words, one every ~6 s. Keep the hand empty. Stand where you normally would, speak normally. "
        "Press Enter to start.")
    score = {"ok": 0, "wrong": 0, "missed": 0}
    for k, w in enumerate(words, 1):
        say = w if w in ("hold", "stop") else f"computer ... {w}"
        print(f"\n[{k}/{len(words)}] get ready ...", flush=True)
        time.sleep(1.5)
        drain()
        print(f"   SAY NOW:  \"{say}\"", flush=True)
        got = [ln for ln in collect(4.5) if ln.startswith("# voice:")]
        heard = [m.group(1) for m in (re.match(r"# voice: (\w+) p=", ln) for ln in got)
                 if m and m.group(1) != "computer" and "ignored" not in m.string]  # words that acted
        wake = any(ln.startswith("# voice: computer") for ln in got)
        res = "ok" if heard[:1] == [w] else ("wrong" if heard else "missed")
        score[res] += 1
        print(f"   -> {res.upper()}  (heard: {', '.join(heard) or '-'}; wake word {'yes' if wake else 'no'})")
        record(trial=k, word=w, result=res, heard=heard, wake=wake, lines=got)
        time.sleep(1.0)
    print(f"\nVoice: {score['ok']} of {len(words)} correct, {score['wrong']} wrong word, {score['missed']} missed.")

elif args.test == "talk":
    ask(f"For {args.s:.0f} s, talk normally near the hand (read a page aloud, chat), without the command words. "
        "Keep the hand empty. Press Enter to start.")
    drain()
    got = [ln for ln in collect(args.s) if ln.startswith("# voice:")]
    acted = [ln for ln in got if re.match(r"# voice: (open|close|point|hold|stop) p=", ln) and "ignored" not in ln]
    wakes = [ln for ln in got if ln.startswith("# voice: computer")]
    record(seconds=args.s, acted=acted, wake=wakes, lines=got)
    print(f"\nTalk {args.s:.0f} s: {len(acted)} false commands, {len(wakes)} false wake words.")

elif args.test == "emg":
    n = args.n or 20
    send("emg on")  # RAM only; the saved setting is unchanged
    ask("Electrodes on the upper arm, hand empty. Each clench toggles the hand (closes an open hand, opens a closed "
        "one). Press Enter to start.")
    hits = misses = 0
    for k in range(1, n + 1):
        print(f"\n[{k}/{n}] relax ...", flush=True)
        drain()
        rest = [ln for ln in collect(random.uniform(3, 5)) if ln.startswith("# emg: clench")]
        print("   CLENCH NOW", flush=True)
        got = [ln for ln in collect(2.0) if ln.startswith("# emg: clench")]
        print("   relax", flush=True)
        hit = bool(got)
        hits += hit
        misses += not hit
        print(f"   -> {'DETECTED' if hit else 'MISSED'}" + (f"  ({len(rest)} false before it)" if rest else ""))
        record(trial=k, detected=hit, lines=got, false_before=rest)
    ask(f"Now {args.rest:.0f} s at rest: arm relaxed, no clench. Press Enter to start.")
    drain()
    rest = [ln for ln in collect(args.rest) if ln.startswith("# emg: clench")]
    record(phase="rest", seconds=args.rest, false=rest)
    ask(f"Now {args.rest:.0f} s moving: bend and straighten the elbow, turn the wrist, but don't clench. Enter to start.")
    drain()
    moving = [ln for ln in collect(args.rest) if ln.startswith("# emg: clench")]
    record(phase="moving", seconds=args.rest, false=moving)
    print(f"\nEMG: {hits} of {n} clenches detected; false: {len(rest)} at rest, {len(moving)} while moving "
          f"({args.rest:.0f} s each).")

send("status")
collect(1.0)
record(end=True)
print(f"Battery now {volts[0]:.1f} V. Log: {stem}.log")
