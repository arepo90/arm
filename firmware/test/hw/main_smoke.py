#!/usr/bin/env python3
"""Hardware smoke test of the del2 firmware (src/main.c), from the PC, without moving the hand:
the USB banner, commands that only read or report, the S and L lines (parsed with
../teensy/scripts/del2.py and torque.py, as the PC tools do), the control timing (500 Hz, cycle max,
no overruns) and, with --wdtest, the watchdog reset.

    make upload; python3 test/hw/main_smoke.py [--port /dev/ttyACM0] [--wdtest]

Run it against the Arduino build too (pio run -e del2 -t upload in ../teensy): apart from times,
currents and the like, the two must print the same. Needs pyserial."""
import argparse
import re
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "teensy" / "scripts"))
import serial  # noqa: E402
import del2  # noqa: E402
import torque  # noqa: E402

failures = 0


def check(ok, what):
    global failures
    print(("ok    " if ok else "FAIL  ") + what)
    failures += not ok


def read_for(ser, seconds):
    lines, end, buf = [], time.monotonic() + seconds, b""
    while time.monotonic() < end:
        buf += ser.read(4096)
        *done, buf = buf.split(b"\n")
        lines += [l.decode(errors="replace") for l in done]
    return lines


def command(ser, text, seconds=0.5):
    ser.write(text.encode() + b"\n")
    lines = read_for(ser, seconds)
    word = text.split()[0]
    check(any(l.startswith("OK " + word) for l in lines), f"{text!r} -> OK {word}")
    return lines


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", help="default: the first Teensy found")
    parser.add_argument("--wdtest", action="store_true", help="free all servos, then hang: the watchdog must reset")
    args = parser.parse_args()
    port = args.port or torque.find_teensy()
    with serial.Serial(port, timeout=0.05) as ser:
        banner = read_for(ser, 1.5)
        check(any(l.startswith("# del2 v1; settings ") for l in banner), "banner on connect")
        info = [l for l in banner if l.startswith("# del2 v1, ")]
        check(bool(info) and " 500 Hz" in info[0] and "watchdog on" in info[0], "info: 500 Hz, watchdog on")
        print("\n".join(l for l in banner if not l.startswith(("S ", "# del2:", "# One", "# enable"))))
        for text in ("info", "get k", "get", "poses", "table", "emg", "hall", "voice on", "status"):
            command(ser, text)
        status = [del2.parse_status(l) for l in read_for(ser, 3) if l.startswith("S ")]
        check(25 <= len(status) <= 31, f"S lines every 100 ms ({len(status)} in 3 s)")
        check(all(len(s["servos"]) == 3 and "check" in s["inputs"] for s in status), "S lines parse (del2.py)")
        lines = command(ser, "log 50", 2.0)
        logs = [torque.parse_log(l) for l in lines if l.startswith("L ")]
        check(15 <= len(logs) <= 21, f"L lines at 10 Hz with log 50 ({len(logs)} in 2 s)")
        command(ser, "log 0")
        command(ser, "info")  # resets cycle max
        read_for(ser, 10)
        before = status[-1]["overruns"] if status and "overruns" in status[-1] else None
        lines = command(ser, "info")
        m = [re.search(r"cycle max (\d+) us, overruns (\d+)", l) for l in lines]
        m = [x for x in m if x]
        took = m[0].group(1) if m else "?"
        check(bool(m) and int(took) < 1800, f"cycle max {took} us over 10 s (~1.1 ms of bus)")
        if before is not None and m:
            check(int(m[0].group(2)) == before, f"no overruns in 10 s ({before} -> {m[0].group(2)})")
        if args.wdtest:
            command(ser, "free")
            ser.write(b"wdtest\n")
            check(any("hanging now" in l for l in read_for(ser, 0.5)), "wdtest hangs")
    if args.wdtest:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10:
            try:
                with serial.Serial(port, timeout=0.05) as ser:
                    back = read_for(ser, 1.5)
                    check(any(l.startswith("# del2 v1; settings ") for l in back),
                          f"back after the watchdog reset, {time.monotonic() - t0:.1f} s")
                    break
            except (serial.SerialException, OSError):
                time.sleep(0.2)
        else:
            check(False, "back after the watchdog reset")
    print("all ok" if not failures else f"{failures} FAILED")
    sys.exit(bool(failures))


if __name__ == "__main__":
    main()
