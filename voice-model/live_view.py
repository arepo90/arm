"""Live view of the keyword spotter on this PC: what the network sees and hears, as you speak.

  python3 live_view.py                  # the laptop microphone, through the firmware's 48 kHz path
  python3 live_view.py --wav FILE       # a recording instead (16 or 48 kHz mono), in real time
  python3 live_view.py --wav FILE --save out.png --until 26.4   # no window: process, then save one picture

Window: the big word is the last detection; below it the scrolling log-mel spectrogram (the network's input,
with detections marked) and the 12 class probabilities of every network run. Keys: + / - threshold, q quit.

The probabilities come from lib/kws compiled for the PC (build/host_test, the same C code and int8 network as
the firmware), fed through a pipe. The spectrogram, noise floor and detector are redone here in Python exactly
as lib/kws does them (kws_push48k(), kws_push16k(), kws_detect()), so the window can show them.
"""
import argparse
import collections
import queue
import subprocess
import sys
import threading
import time

import numpy as np
from scipy.io import wavfile
from scipy.signal import lfilter

import kws_dsp as K

SPAN = 6.0                         # seconds on screen
FRAME_S = K.HOP / K.SR             # 20 ms per feature frame
EVERY = 8                          # frames per network run (KWS_INFER_EVERY): 160 ms
NCOL = int(SPAN / FRAME_S)         # spectrogram columns
NRUN = int(SPAN / (EVERY * FRAME_S)) + 1
DIGITS = K.LABELS[2:]


class Engine:
    """Audio in; frames, network runs and detections out. feed() and poll() may run on different threads."""

    def __init__(self, rate, threshold=0.7, min_snr_db=10.0, refractory=6, smooth=2):
        from test_host import BIN, build
        build()
        assert rate in (16000, 48000), "lib/kws takes 16 or 48 kHz"
        self.rate = rate
        self.proc = subprocess.Popen(["stdbuf", "-o0", str(BIN), f"probs{rate // 1000}k"], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE)
        self.lock = threading.Lock()
        self.probs = []                                   # one array per network run
        threading.Thread(target=self._read, daemon=True).start()

        # front end state, as kws_stream_t
        self.dc_zi = np.zeros(1)
        self.fir_zi = np.zeros(K.DECIM_TAPS - 1)
        self.phase = 0                                    # 48 kHz samples since the last 16 kHz output
        self.hist = np.zeros(K.WIN - K.HOP, np.float32)   # the window's older part
        self.pending = np.zeros(0, np.float32)            # 16 kHz samples not yet in a frame
        self.hann, self.fb = K.hann_window(), K.mel_filterbank()
        self.frames = collections.deque(maxlen=NCOL)      # log-mel frames on screen
        self.frame_db, self.noise_db = [], []             # every frame since the start
        self.noise = -60.0

        # detector state, as kws_detector_t
        self.threshold, self.min_snr_db, self.refractory, self.smooth = threshold, min_snr_db, refractory, smooth
        self.cooldown = 0
        self.done = 0                                     # network runs already through the detector
        self.runs = collections.deque(maxlen=NRUN)        # (frame, probs) on screen
        self.detections = []                              # (frame, class, score, snr)
        self.last = None                                  # the latest run's (best digit, avg score, snr)

    def _read(self):
        n = 4 * len(K.LABELS)
        while True:
            rec = self.proc.stdout.read(n)
            if len(rec) < n:
                return
            with self.lock:
                self.probs.append(np.frombuffer(rec, np.float32))

    def feed(self, pcm):
        """pcm: int16 samples at self.rate."""
        self.proc.stdin.write(pcm.tobytes())
        self.proc.stdin.flush()
        x = pcm.astype(np.float32) / 32768.0
        if self.rate == 48000:
            y, self.dc_zi = lfilter([1.0, -1.0], [1.0, -0.9995], x, zi=self.dc_zi)  # DC blocker
            y, self.fir_zi = lfilter(K.decim_taps(), [1.0], y, zi=self.fir_zi)
            first = (2 - self.phase) % 3                   # kws_push48k() outputs every 3rd sample
            self.phase = (self.phase + len(y)) % 3
            x = y[first::3].astype(np.float32)
        self.pending = np.concatenate([self.pending, x])
        new = []
        while len(self.pending) >= K.HOP:
            hop, self.pending = self.pending[:K.HOP], self.pending[K.HOP:]
            frame = np.concatenate([self.hist, hop])
            self.hist = frame[K.HOP:]
            db = 10 * np.log10(np.mean(hop.astype(np.float64) ** 2) + 1e-12)
            self.noise += (0.3 if db < self.noise else 0.002) * (db - self.noise)
            spec = np.abs(np.fft.rfft(frame * self.hann, K.NFFT)) ** 2
            new.append((np.log(spec @ self.fb.T + K.LOG_EPS), db, self.noise))
        with self.lock:
            for f, db, nf in new:
                self.frames.append(f)
                self.frame_db.append(db)
                self.noise_db.append(nf)

    def close(self):
        self.proc.stdin.close()

    def poll(self):
        """Runs the detector on network runs whose frames are in; returns new detections."""
        found = []
        with self.lock:
            nframes = len(self.frame_db)
            while self.done < len(self.probs) and (self.done + 1) * EVERY <= nframes:
                j = self.done
                end = (j + 1) * EVERY                      # this run saw frames [end - 49, end)
                peak = max(self.frame_db[max(0, end - K.NFRAMES):end])
                snr = peak - self.noise_db[end - 1]
                avg = np.mean(self.probs[max(0, j - self.smooth + 1):j + 1], axis=0)
                best = int(avg.argmax())
                self.runs.append((end, self.probs[j]))
                self.last = (int(avg[2:].argmax()) + 2, float(avg[2:].max()), snr)
                self.done += 1
                if self.cooldown > 0:
                    self.cooldown -= 1
                elif best >= 2 and avg[best] >= self.threshold and snr >= self.min_snr_db:
                    self.cooldown = self.refractory
                    det = (end, best, float(avg[best]), snr)
                    self.detections.append(det)
                    found.append(det)
        return found

    def now(self):
        return len(self.frame_db)


class View:
    def __init__(self, engine, interactive=True):
        import matplotlib
        if not interactive:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.colors import LinearSegmentedColormap

        self.plt, self.e = plt, engine
        plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "toolbar": "None"})
        cmap = LinearSegmentedColormap.from_list("seq_blue", ["#f7f9fc", "#bcd3ea", "#3b6e9e", "#16304d"])
        self.fig = plt.figure(figsize=(12, 7.2))
        self.fig.canvas.manager.set_window_title("lib/kws live view")
        gs = self.fig.add_gridspec(3, 1, height_ratios=[0.9, 2.2, 1.6], hspace=0.3, left=0.08, right=0.98,
                                   top=0.97, bottom=0.08)
        top = self.fig.add_subplot(gs[0])
        top.axis("off")
        self.word = top.text(0.0, 0.5, "listening…", fontsize=40, fontweight="bold", color="#9aa5b1",
                             va="center", transform=top.transAxes)
        self.detail = top.text(1.0, 0.72, "", fontsize=12, ha="right", va="center", color="#1f2933",
                               transform=top.transAxes)
        self.status = top.text(1.0, 0.28, "", fontsize=11, ha="right", va="center", color="#6b7785",
                               transform=top.transAxes, family="DejaVu Sans Mono")

        self.ax_s = self.fig.add_subplot(gs[1])
        self.spec = self.ax_s.imshow(np.zeros((K.NMEL, NCOL)), origin="lower", aspect="auto", cmap=cmap,
                                     interpolation="nearest", extent=[-SPAN, 0, -0.5, K.NMEL - 0.5])
        self.ax_s.set_ylabel("mel band\n(low → high pitch)")
        self.ax_s.set_xlim(-SPAN, 0)
        self.ax_s.tick_params(labelbottom=False)
        self.clim = None

        self.ax_p = self.fig.add_subplot(gs[2], sharex=self.ax_s)
        self.prob = self.ax_p.imshow(np.zeros((len(K.LABELS), NRUN)), aspect="auto", cmap=cmap, vmin=0, vmax=1,
                                     interpolation="nearest", extent=[-SPAN, 0, len(K.LABELS) - 0.5, -0.5])
        self.ax_p.set_yticks(range(len(K.LABELS)), K.LABELS, fontsize=9)
        self.ax_p.set_xlabel("seconds ago")
        self.ax_p.set_xlim(-SPAN, 0)
        for a in (self.ax_s, self.ax_p):
            for s in a.spines.values():
                s.set_color("#6b7785")

        self.marks = []          # (frame, artists)
        self.last_det = None     # (wall time, detection)
        if interactive:
            self.fig.canvas.mpl_connect("key_press_event", self.key)

    def key(self, ev):
        if ev.key in ("+", "=", "-"):
            self.e.threshold = float(np.clip(self.e.threshold + (0.05 if ev.key != "-" else -0.05), 0.3, 0.95))
        elif ev.key == "q":
            self.plt.close(self.fig)

    def update(self, _=None):
        for det in self.e.poll():
            frame, k, score, snr = det
            print(f"{frame * FRAME_S:8.2f} s  {K.LABELS[k]:6s} p={score:.2f} snr={snr:.0f} dB", flush=True)
            self.last_det = (time.monotonic(), det)
            lines = [self.ax_s.axvline(0, color="#2f7a4f", lw=2), self.ax_p.axvline(0, color="#2f7a4f", lw=2)]
            label = self.ax_s.text(0, K.NMEL + 0.3, K.LABELS[k], ha="center", va="bottom", fontsize=12,
                                   fontweight="bold", color="#2f7a4f", clip_on=False)
            self.marks.append((frame, lines, label))

        with self.e.lock:
            now = self.e.now()
            frames = np.array(self.e.frames) if self.e.frames else np.zeros((0, K.NMEL))
            runs = list(self.e.runs)
            last, noise = self.e.last, (self.e.noise_db[-1] if self.e.noise_db else -60.0)

        # spectrogram, newest on the right
        img = np.full((K.NMEL, NCOL), np.nan)
        if len(frames):
            img[:, NCOL - len(frames):] = frames.T
            lo, hi = np.nanpercentile(img, [3, 99.7])
            self.clim = (lo, hi) if self.clim is None else tuple(0.9 * np.array(self.clim) + 0.1 * np.array([lo, hi]))
            self.spec.set_clim(*self.clim)
        self.spec.set_data(np.ma.masked_invalid(img))

        # probabilities: column i is the run that ended at runs[i][0]; place by time
        if runs:
            p = np.full((len(K.LABELS), NRUN), np.nan)
            for i, (_, pr) in enumerate(runs):
                p[:, NRUN - len(runs) + i] = pr
            right = (runs[-1][0] - now) * FRAME_S
            self.prob.set_data(np.ma.masked_invalid(p))
            self.prob.set_extent([right - NRUN * EVERY * FRAME_S, right, len(K.LABELS) - 0.5, -0.5])

        # detection markers
        keep = []
        for frame, lines, label in self.marks:
            t = (frame - now) * FRAME_S
            if t < -SPAN:
                for a in (*lines, label):
                    a.remove()
                continue
            for ln in lines:
                ln.set_xdata([t, t])
            label.set_x(t)
            keep.append((frame, lines, label))
        self.marks = keep

        # the big word fades to grey after 2 s
        if self.last_det:
            age = time.monotonic() - self.last_det[0]
            _, k, score, snr = self.last_det[1]
            self.word.set_text(K.LABELS[k])
            self.word.set_color("#2f7a4f" if age < 2.0 else "#9aa5b1")
            self.detail.set_text(f"p = {score:.2f}   {snr:.0f} dB above noise")
        if last:
            k, s, snr = last
            ok = lambda c: "✓" if c else "✗"
            self.status.set_text(f"best digit {K.LABELS[k]:>5s} {s:.2f} {ok(s >= self.e.threshold)} (≥{self.e.threshold:.2f})"
                                 f"   level {snr:4.1f} dB {ok(snr >= self.e.min_snr_db)} (≥{self.e.min_snr_db:.0f})"
                                 f"   noise {noise:5.1f} dBFS")
        return []


def mic_source(engine, rate, stop):
    import pyaudio
    pa = pyaudio.PyAudio()
    q = queue.Queue()
    stream = pa.open(format=pyaudio.paInt16, channels=1, rate=rate, input=True, frames_per_buffer=rate // 50,
                     stream_callback=lambda data, n, t, s: (q.put(data), (None, pyaudio.paContinue))[1])
    stream.start_stream()
    while not stop.is_set():
        try:
            engine.feed(np.frombuffer(q.get(timeout=0.2), np.int16))
        except queue.Empty:
            pass
    stream.stop_stream()
    stream.close()
    pa.terminate()


def wav_source(engine, x, rate, stop, realtime=True):
    chunk = rate // 50
    t0 = time.monotonic()
    for i in range(0, len(x), chunk):
        if stop.is_set():
            break
        engine.feed(x[i:i + chunk])
        if realtime:
            time.sleep(max(0.0, t0 + (i + chunk) / rate - time.monotonic()))


def load_wav(path):
    rate, x = wavfile.read(path)
    if x.ndim > 1:
        x = x.mean(1)
    if x.dtype != np.int16:
        x = np.clip(x / np.abs(x).max() * 32767 if x.dtype.kind == "f" else x >> 16, -32768, 32767)
    return rate, x.astype(np.int16)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--wav", help="a recording instead of the microphone (16 or 48 kHz)")
    ap.add_argument("--save", help="with --wav: no window; process the file and save the view as this PNG")
    ap.add_argument("--until", type=float, help="with --save: stop at this time in the file (s)")
    ap.add_argument("--threshold", type=float, default=0.7)
    args = ap.parse_args()

    stop = threading.Event()
    if args.wav:
        rate, x = load_wav(args.wav)
        engine = Engine(rate, args.threshold)
        if args.save:
            if args.until:
                x = x[:int(args.until * rate)]
            wav_source(engine, x, rate, stop, realtime=False)
            engine.close()
            engine.proc.wait()
            time.sleep(0.2)                                # let the reader take the last outputs
            view = View(engine, interactive=False)
            view.update()
            view.fig.savefig(args.save, dpi=110, facecolor="white")
            print(args.save)
            return
        src = threading.Thread(target=wav_source, args=(engine, x, rate, stop), daemon=True)
    else:
        rate = 48000
        engine = Engine(rate, args.threshold)
        src = threading.Thread(target=mic_source, args=(engine, rate, stop), daemon=True)

    view = View(engine)
    src.start()
    from matplotlib.animation import FuncAnimation
    anim = FuncAnimation(view.fig, view.update, interval=50, cache_frame_data=False)  # noqa: F841 (kept alive)
    print("listening for", ", ".join(DIGITS), "(close the window or press q to stop)", flush=True)
    view.plt.show()
    stop.set()
    engine.close()


if __name__ == "__main__":
    sys.exit(main())
