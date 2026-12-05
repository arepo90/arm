"""Shared signal-processing definition for the keyword spotter.

This file is the single source of truth for the front end: the 48k->16k decimation filter, the
analysis window, the FFT tables and the mel filterbank are generated here and exported to
lib/kws/kws_tables.h, so the Teensy computes exactly the same features the model was trained on.

Run directly to (re)generate lib/kws/kws_tables.h.
"""
import os
from pathlib import Path

import numpy as np
from scipy.signal import firwin

SR = 16000          # model sample rate
I2S_SR = 48000      # mic sample rate on the Teensy (decimated by 3)
WIN = 480           # 30 ms analysis window
HOP = 320           # 20 ms hop
NFFT = 512
NBINS = NFFT // 2 + 1
NMEL = 40
FMIN, FMAX = 60.0, 7000.0
CLIP = SR           # 1 s model input
NFRAMES = 1 + (CLIP - WIN) // HOP   # 49
LOG_EPS = 1e-6
DECIM_TAPS = 96

REPO = Path(__file__).resolve().parents[1] / "firmware"

# Vocabularies. Index 0/1 of the labels are fixed (silence, unknown); every other dataset word is
# trained as "unknown". The environment variable KWS_VOCAB picks one for every script here (default:
# "digits", the vocabulary the firmware is built for). Keys besides "labels":
#   mswc: also train on MLCommons Spoken Words clips (mswc.py extracts them first); without it,
#         Speech Commands only.
#   per_class: keyword clips per class per epoch, drawn with repeats for small classes. Without it,
#         every keyword clip once per epoch (v1's recipe).
#   wake / no_wake: the wake word, and the words that act without it (lib/kws, kws_wake_step()).
#   soundalikes: dataset words left out of "unknown" because they sound like a keyword.
#   export_dir: where train.py and quantize.py write the C headers. lib/kws is what the firmware
#         compiles; other vocabularies go to a copy under scripts/kws/build/ for the host tests.
VOCABS = {
    # Speech Commands digits, v1's recipe: the hand firmware's commands (README §7).
    "digits": dict(labels=["silence", "unknown", "zero", "one", "two", "three", "four", "five", "six", "seven",
                           "eight", "nine"],
                   export_dir=REPO / "lib/kws"),
    # The digits plus a wake word and hand commands, from Speech Commands + MSWC (README §11).
    "commands": dict(labels=["silence", "unknown", "zero", "one", "two", "three", "four", "five", "six",
                             "seven", "eight", "nine", "computer", "open", "close", "hold", "release", "point",
                             "rest", "stop"],
                     mswc=True, per_class=3000, wake="computer", no_wake=["hold", "stop"],
                     soundalikes=["won", "too", "for", "fore", "ate", "clothes"]),
}
VOCAB = os.environ.get("KWS_VOCAB", "digits")
assert VOCAB in VOCABS, f"KWS_VOCAB={VOCAB}: not one of {list(VOCABS)}"
V = dict(mswc=False, per_class=None, wake=None, no_wake=[], soundalikes=[],
         export_dir=Path(__file__).resolve().parent / f"build/{VOCAB}") | VOCABS[VOCAB]
LABELS = V["labels"]


def hann_window():
    n = np.arange(WIN)
    return (0.5 - 0.5 * np.cos(2 * np.pi * n / WIN)).astype(np.float32)


def _hz_to_mel(f):
    return 2595.0 * np.log10(1.0 + f / 700.0)


def _mel_to_hz(m):
    return 700.0 * (10 ** (m / 2595.0) - 1.0)


def mel_filterbank():
    """(NMEL, NBINS) triangular filters, HTK mel scale, peak height 1."""
    pts = _mel_to_hz(np.linspace(_hz_to_mel(FMIN), _hz_to_mel(FMAX), NMEL + 2))
    freqs = np.arange(NBINS) * SR / NFFT
    fb = np.zeros((NMEL, NBINS), np.float32)
    for m in range(NMEL):
        lo, mid, hi = pts[m], pts[m + 1], pts[m + 2]
        up = (freqs - lo) / (mid - lo)
        down = (hi - freqs) / (hi - mid)
        fb[m] = np.maximum(0, np.minimum(up, down))
    assert (fb.sum(1) > 0).all(), "empty mel filter"
    return fb


def decim_taps():
    """Low-pass FIR for 48 kHz -> 16 kHz decimation (cutoff 7.2 kHz)."""
    return firwin(DECIM_TAPS, 7200, fs=I2S_SR, window=("kaiser", 8.0)).astype(np.float32)


def logmel_np(x):
    """Reference features. x: float waveform at 16 kHz in [-1, 1] -> (frames, NMEL) log-mel."""
    w = hann_window()
    fb = mel_filterbank()
    n = 1 + (len(x) - WIN) // HOP
    frames = np.stack([x[i * HOP:i * HOP + WIN] for i in range(n)]) * w
    spec = np.abs(np.fft.rfft(frames, NFFT)) ** 2
    return np.log(spec @ fb.T + LOG_EPS).astype(np.float32)


def normalize(feats):
    """Model input normalization: subtract the window's mean log energy (gain invariance).
    feats: (..., frames, NMEL)."""
    return feats - feats.mean((-2, -1), keepdims=True)


class TorchLogMel:
    """Same features as logmel_np, batched on the GPU. x: (B, T) float tensor."""

    def __init__(self, device):
        import torch
        self.torch = torch
        self.w = torch.tensor(hann_window(), device=device)
        self.fb = torch.tensor(mel_filterbank().T, device=device)

    def __call__(self, x):
        torch = self.torch
        frames = x.unfold(1, WIN, HOP) * self.w            # (B, F, WIN)
        spec = torch.fft.rfft(frames, NFFT).abs() ** 2     # (B, F, NBINS)
        return torch.log(spec @ self.fb + LOG_EPS)         # (B, F, NMEL)


def _c_float(v):
    s = f"{v:.9g}"
    return s + (".0f" if s.lstrip("-").isdigit() else "f")


def _c_array(name, a, per_line=8, qualifiers="static const"):
    vals = [_c_float(v) for v in np.asarray(a, np.float32).ravel()]
    lines = [", ".join(vals[i:i + per_line]) for i in range(0, len(vals), per_line)]
    return f"{qualifiers} float {name}[{len(vals)}] = {{\n  " + ",\n  ".join(lines) + "\n};\n"


def fft_tables():
    """Twiddles and bit-reversal permutation for the C radix-2 FFT."""
    k = np.arange(NFFT // 2)
    bits = NFFT.bit_length() - 1
    rev = [int(f"{i:0{bits}b}"[::-1], 2) for i in range(NFFT)]
    return np.cos(2 * np.pi * k / NFFT), -np.sin(2 * np.pi * k / NFFT), rev


def export_tables(path=REPO / "lib/kws/kws_tables.h"):
    fb = mel_filterbank()
    starts, lens, weights = [], [], []
    for row in fb:
        nz = np.nonzero(row)[0]
        starts.append(int(nz[0]))
        lens.append(int(nz[-1] - nz[0] + 1))
        weights.extend(row[nz[0]:nz[-1] + 1])
    cos, sin, rev = fft_tables()
    out = [
        "// Generated by scripts/kws/kws_dsp.py -- do not edit.\n#pragma once\n",
        f"#define KWS_MEL_WEIGHTS {len(weights)}\n",
        _c_array("kws_decim_taps", decim_taps()),
        _c_array("kws_hann", hann_window()),
        _c_array("kws_fft_cos", cos),
        _c_array("kws_fft_sin", sin),
        f"static const short kws_fft_rev[{NFFT}] = {{{', '.join(map(str, rev))}}};\n",
        f"static const short kws_mel_start[{NMEL}] = {{{', '.join(map(str, starts))}}};\n",
        f"static const short kws_mel_len[{NMEL}] = {{{', '.join(map(str, lens))}}};\n",
        _c_array("kws_mel_weights", weights),
    ]
    path.write_text("\n".join(out))
    print(f"wrote {path}")


if __name__ == "__main__":
    export_tables()
