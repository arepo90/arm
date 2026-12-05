"""PC client for the voice firmware (src/voice/main.cpp, env voice).

  python3 voice.py listen                      # print what the Teensy hears (Ctrl-C quits)
  python3 voice.py record out.wav --seconds 10 [--detect]
      The 16 kHz audio the network sees, as a WAV. --detect also runs lib/kws (PC build) on it live and
      prints its detections. The Teensy keeps detecting and blinking meanwhile.
  python3 voice.py replay [--wav f.wav] [--rate 48] [--words 4]
      Sends audio to the Teensy, which runs it through lib/kws like microphone audio, and compares its
      network outputs with lib/kws compiled for the PC. Default audio: test-set words over the room
      noise recording (test_stream.py). Also reports the on-target inference time.
"""
import argparse
import struct
import subprocess
import sys
import threading
import time

import numpy as np
import serial
from scipy.io import wavfile
from scipy.signal import resample_poly
from serial.tools import list_ports

import kws_dsp as K

PJRC_VID = 0x16C0


def open_teensy(port=None):
    if port is None:
        ports = [p.device for p in list_ports.comports() if p.vid == PJRC_VID]
        if not ports:
            sys.exit("no Teensy found; pass --port")
        port = ports[0]
    ser = serial.Serial(port, timeout=2)
    time.sleep(0.2)
    ser.write(b"s")  # stop a stream left running
    time.sleep(0.2)
    ser.reset_input_buffer()
    return ser


def read_until(ser, marker):
    buf = b""
    while marker not in buf:
        chunk = ser.read(max(1, ser.in_waiting))  # returns as soon as anything arrived
        if not chunk:
            raise RuntimeError(f"no {marker!r} from the Teensy; is the voice firmware running?")
        buf = (buf + chunk)[-4096:]
    return buf.split(marker, 1)[1]


def listen(ser):
    ser.write(b"i")
    try:
        while True:
            line = ser.readline().decode(errors="replace").rstrip()
            if line:
                print(line, flush=True)
    except KeyboardInterrupt:
        pass


def record(ser, seconds, on_audio=None):
    """on_audio(bytes) is called with the audio as it arrives."""
    ser.write(b"r")
    data = read_until(ser, b"STREAM\n")
    need = int(seconds * K.SR) * 2
    if on_audio:
        on_audio(data[:need])
    while len(data) < need:
        chunk = ser.read(min(need - len(data), 3200))
        data += chunk
        if on_audio:
            on_audio(chunk)
    ser.write(b"s")
    return np.frombuffer(data[:need], np.int16)


class LiveDetector:
    """lib/kws compiled for the PC, fed the recording as it arrives; prints its detections."""

    def __init__(self):
        from test_host import BIN, build
        build()
        self.proc = subprocess.Popen([str(BIN), "stream"], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.reader = threading.Thread(target=self._print, daemon=True)
        self.reader.start()

    def _print(self):
        for line in self.proc.stdout:
            f = line.decode().split()
            gate = f"  -> {f[6]}" if K.V["wake"] else ""  # what the wake word gate made of it
            print(f"{float(f[0]):7.1f} s  heard {f[3]:>5}  p={f[4]}  snr={f[5]} dB{gate}", flush=True)

    def __call__(self, chunk):
        self.proc.stdin.write(chunk)
        self.proc.stdin.flush()

    def close(self):
        self.proc.stdin.close()
        self.reader.join()


def replay_teensy(ser, x, rate):
    """-> (probabilities [runs, classes], cycles per run, CPU clock in Hz)"""
    ser.write(b"p" + (b"1" if rate == 16 else b"4") + struct.pack("<I", len(x)))
    rest = read_until(ser, f"REPLAY {len(x)}\n".encode())
    # send from a thread: the replies must be read while the audio is still going out
    writer = threading.Thread(target=ser.write, args=(x.astype("<i2").tobytes(),), daemon=True)
    writer.start()
    rec = 1 + 4 + 4 * len(K.LABELS)
    buf, probs, cycles = rest, [], []
    while True:
        while len(buf) < 5:
            chunk = ser.read(max(rec, 4096))
            if not chunk:
                raise RuntimeError("replay: the Teensy stopped answering")
            buf += chunk
        if buf[:1] == b"E":
            return np.array(probs, np.float32), np.array(cycles), struct.unpack("<I", buf[1:5])[0]
        assert buf[:1] == b"I", f"replay: unexpected {buf[:16]!r}"
        while len(buf) < rec:
            buf += ser.read(rec - len(buf))
        cycles.append(struct.unpack("<I", buf[1:5])[0])
        probs.append(np.frombuffer(buf[5:rec], "<f4"))
        buf = buf[rec:]


def replay_host(x, rate):
    from test_host import BIN, build
    build()
    out = subprocess.run([str(BIN), f"probs{rate}k"], input=x.astype(np.int16).tobytes(),
                         capture_output=True, check=True).stdout
    return np.frombuffer(out, np.float32).reshape(-1, len(K.LABELS))


def replay(ser, args):
    if args.wav:
        sr, x = wavfile.read(args.wav)
        assert sr == K.SR and x.dtype == np.int16, "need a 16 kHz int16 WAV"
        what = args.wav
    else:
        from test_stream import words_over_noise
        x, labels, _ = words_over_noise(args.words, -30)
        what = f"{len(labels)} test words over room noise"
    if args.rate == 48:
        x = np.clip(resample_poly(x.astype(np.float32), 3, 1), -32768, 32767).astype(np.int16)
    print(f"replaying {len(x) / (args.rate * 1000):.0f} s at {args.rate} kHz: {what}")
    t0 = time.time()
    p_t, cycles, hz = replay_teensy(ser, x, args.rate)
    print(f"Teensy: {len(p_t)} network runs in {time.time() - t0:.1f} s, CPU {hz / 1e6:.0f} MHz, "
          f"inference {np.median(cycles) / hz * 1e6:.0f} us median, {cycles.max() / hz * 1e6:.0f} us max")
    p_h = replay_host(x, args.rate)
    if len(p_h) != len(p_t):
        sys.exit(f"FAIL: {len(p_t)} runs on the Teensy, {len(p_h)} on the PC")
    diff = np.abs(p_t - p_h).max()
    agree = (p_t.argmax(1) == p_h.argmax(1)).mean()
    print(f"Teensy vs PC: max |probability difference| {diff:.2e}, same top class {100 * agree:.2f} %")
    print("PASS" if diff < 1e-3 and agree > 0.999 else "FAIL")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["listen", "record", "replay"])
    ap.add_argument("out", nargs="?", help="record: output WAV")
    ap.add_argument("--seconds", type=float, default=5)
    ap.add_argument("--detect", action="store_true", help="record: print live detections (PC build of lib/kws)")
    ap.add_argument("--wav", help="replay: 16 kHz int16 WAV (default: test words over room noise)")
    ap.add_argument("--rate", type=int, choices=[16, 48], default=16, help="replay: rate sent to the Teensy")
    ap.add_argument("--words", type=int, default=4, help="replay: test words per class")
    ap.add_argument("--port")
    args = ap.parse_args()
    with open_teensy(args.port) as ser:
        if args.cmd == "listen":
            listen(ser)
        elif args.cmd == "record":
            if not args.out:
                sys.exit("record needs an output file")
            live = LiveDetector() if args.detect else None
            x = record(ser, args.seconds, live)
            if live:
                live.close()
            wavfile.write(args.out, K.SR, x)
            rms = np.sqrt(np.mean((x / 32768.0) ** 2))
            print(f"wrote {args.out}: {args.seconds} s, rms {20 * np.log10(rms + 1e-12):.1f} dBFS, peak {np.abs(x).max()}")
        else:
            replay(ser, args)


if __name__ == "__main__":
    main()
