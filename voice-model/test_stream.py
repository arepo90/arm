"""Simulate continuous listening: test-set words every 2 s over real room noise, run through the
firmware's detection loop (lib/kws compiled for the PC), and count hits / misses / false alarms.
A vocabulary with a wake word (KWS_VOCAB=commands) is also run through the wake word gate: the wake
word followed by each command, each command alone, and other words alone.

  python3 test_stream.py [--speech-db -30] [--every 8] [--threshold 0.7 --snr 10 --smooth 2]
  python3 test_stream.py --wav recording.wav   # print the detections in any 16 kHz recording
"""
import argparse
import subprocess

import numpy as np
from scipy.io import wavfile

import kws_dsp as K
from test_host import BIN, build
from train import HERE, UNKNOWN, batch, corpus, select


def run_stream(x, params=()):
    """-> [(time s, word, gate event, line)] for every detection"""
    out = subprocess.run([str(BIN), "stream", *map(str, params)], input=x.astype(np.int16).tobytes(),
                         capture_output=True, check=True).stdout.decode()
    dets = []
    for line in out.splitlines():
        f = line.split()
        dets.append((float(f[0]), f[3], f[6], line.strip()))
    return dets


def by_slot(dets, slot):
    """Item i is centered at (i + 1) * slot samples; a detection belongs to the nearest item."""
    got = {}
    for t, lab, ev, _ in dets:
        got.setdefault(int(round(t * K.SR / slot)) - 1, []).append((lab, ev))
    return got


def score(dets, labels, slot):
    hits, wrong, tot = (np.zeros(len(K.LABELS), int) for _ in range(3))
    got = by_slot(dets, slot)
    for i, lab in enumerate(labels):
        tot[lab] += 1
        labs = [l for l, _ in got.get(i, [])]
        hits[lab] += K.LABELS[lab] in labs
        wrong[lab] += any(l != K.LABELS[lab] for l in labs)
    for lab in range(2, len(K.LABELS)):
        print(f"  {K.LABELS[lab]:>8}: detected {hits[lab]}/{tot[lab]}, wrong/extra detections {wrong[lab]}")
    n_kw = tot[2:].sum()
    print(f"  keywords {hits[2:].sum()}/{n_kw} ({100 * hits[2:].sum() / n_kw:.0f}%), wrong {wrong[2:].sum()}, "
          f"false alarms on {tot[UNKNOWN]} other words: {wrong[UNKNOWN]}")
    stray = [d for d in dets if int(round(d[0] * K.SR / slot)) - 1 not in range(len(labels))]
    print(f"  detections outside word slots: {len(stray)}")
    return hits[2:].sum() / n_kw, wrong[2:].sum() / n_kw, wrong[UNKNOWN] / tot[UNKNOWN]


class TestWords:
    """Test-set clips of every class, placed into a stream at a given active-speech level."""

    def __init__(self, speech_db, seed):
        self.rng = np.random.default_rng(seed)
        self.x_mm, words, split, source = corpus()
        self.idx, self.y = select(words, split, source)["test"]
        self.speech_db = speech_db

    def place(self, stream, i, center):
        """Adds test clip i (an index into self.idx) centered at sample `center`."""
        w = batch(self.x_mm, self.idx[[i]]).numpy()[0].astype(np.float32)
        frames = w.reshape(-1, 400)
        active = np.sort((frames ** 2).mean(1))[-len(frames) // 3:].mean()  # loudest third = speech
        w *= 10 ** (self.speech_db / 20) * 32768 / np.sqrt(active + 1e-9)
        stream[center - K.SR // 2:center + K.SR // 2] += w


def room_noise(n):
    sr, noise = wavfile.read(HERE / "data/noise/room_teensy_mic.wav")
    return np.resize(noise.astype(np.float32), n)  # loop the real room noise


def words_over_noise(per_class, speech_db, seed=1):
    """Test-set words every 2 s over the looped room-noise recording: per_class clips of every keyword,
    twice as many other words. -> (int16 stream at 16 kHz, labels, slot in samples)"""
    tw = TestWords(speech_db, seed)
    picks = []
    for lab in range(1, len(K.LABELS)):
        cand = np.nonzero(tw.y == lab)[0]
        picks += list(tw.rng.choice(cand, per_class * (2 if lab == UNKNOWN else 1), replace=False))
    tw.rng.shuffle(picks)
    slot = 2 * K.SR
    stream = room_noise(slot * (len(picks) + 1))
    for i, p in enumerate(picks):
        tw.place(stream, p, (i + 1) * slot)
    return np.clip(stream, -32768, 32767).astype(np.int16), tw.y[picks], slot


def wake_trials(per_word, speech_db, seed=2):
    """One trial every 5 s over room noise: the wake word then a command 1.0-1.3 s later (per_word
    per command), each command alone (per_word each), other words alone (10 x per_word).
    -> (int16 stream, [(kind "wake" / "alone", class)], slot in samples)"""
    tw = TestWords(speech_db, seed)
    wake = K.LABELS.index(K.V["wake"])
    cmds = [c for c in range(2, len(K.LABELS)) if c != wake]
    pools = {c: tw.rng.permutation(np.nonzero(tw.y == c)[0]) for c in range(1, len(K.LABELS))}
    used = dict.fromkeys(pools, 0)

    def take(c):  # cycles through the class's test clips (the wake word has fewer than needed)
        used[c] += 1
        return pools[c][(used[c] - 1) % len(pools[c])]

    trials = [(kind, c) for kind in ("wake", "alone") for c in cmds for _ in range(per_word)]
    trials += [("alone", UNKNOWN)] * (10 * per_word)
    trials = [trials[i] for i in tw.rng.permutation(len(trials))]
    slot = 5 * K.SR
    stream = room_noise(slot * (len(trials) + 1))
    for i, (kind, c) in enumerate(trials):
        t = (i + 1) * slot
        if kind == "wake":
            tw.place(stream, take(wake), t - K.SR // 2)
            tw.place(stream, take(c), t + K.SR // 2 + int(tw.rng.integers(0, 3 * K.SR // 10)))
        else:
            tw.place(stream, take(c), t)
    print(f"  wake word test clips: {len(pools[wake])}, used {used[wake]} times")
    return np.clip(stream, -32768, 32767).astype(np.int16), trials, slot


def score_wake(dets, trials, slot):
    got = by_slot(dets, slot)
    no_wake = [K.LABELS.index(w) for w in K.V["no_wake"]]
    rows = {}
    for i, (kind, c) in enumerate(trials):
        evs = got.get(i, [])
        cmd = [l for l, e in evs if e == "command"]
        r = rows.setdefault((kind, c), np.zeros(4, int))  # trials, woke, right command, wrong command
        r += [1, any(e == "wake" for _, e in evs), K.LABELS[c] in cmd, any(l != K.LABELS[c] for l in cmd)]
    print(f"  {'command':>8}  {'after the wake word: woke, acted, wrong':>40}  {'alone: acted':>13}")
    tot = np.zeros((2, 4), int)
    for c in sorted({c for _, c in trials if c != UNKNOWN}):
        w, a = rows[("wake", c)], rows[("alone", c)]
        tot[0] += w
        tot[1] += a if c not in no_wake else 0
        print(f"  {K.LABELS[c]:>8}  {w[1]:>18}/{w[0]} {w[2]:>8}/{w[0]} {w[3]:>8}/{w[0]}  {a[2]:>11}/{a[0]}"
              + ("  (acts without the wake word)" if c in no_wake else ""))
    u = rows[("alone", UNKNOWN)]
    print(f"  wake word + command: woke {tot[0, 1]}/{tot[0, 0]} ({100 * tot[0, 1] / tot[0, 0]:.0f}%), right command "
          f"{tot[0, 2]}/{tot[0, 0]} ({100 * tot[0, 2] / tot[0, 0]:.0f}%), wrong command {tot[0, 3]}")
    print(f"  commands alone that acted (stop excluded): {tot[1, 2] + tot[1, 3]}/{tot[1, 0]}")
    print(f"  other words alone: false wakes {u[1]}/{u[0]}, commands {u[2] + u[3]}/{u[0]}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speech-db", type=float, default=-30, help="word level (dBFS, active speech)")
    ap.add_argument("--per-class", type=int, default=60)
    ap.add_argument("--per-word", type=int, default=20, help="wake word trials per command")
    ap.add_argument("--wav")
    ap.add_argument("--threshold", type=float, default=0.7)
    ap.add_argument("--snr", type=float, default=10, help="min window peak above noise floor (dB)")
    ap.add_argument("--smooth", type=int, default=2, help="inferences averaged")
    ap.add_argument("--every", type=int, default=8, help="frames (20 ms) between inferences")
    args = ap.parse_args()
    build()
    params = (args.threshold, args.snr, args.smooth, args.every)
    if args.wav:
        sr, x = wavfile.read(args.wav)
        assert sr == K.SR
        for *_, line in run_stream(x, params):
            print(line)
        return

    print(f"words every 2 s over room noise, {args.per_class} per keyword:")
    stream, labels, slot = words_over_noise(args.per_class, args.speech_db)
    score(run_stream(stream, params), labels, slot)
    print(f"(speech {args.speech_db} dBFS over room noise, {len(stream) / K.SR:.0f} s, inference every "
          f"{20 * args.every} ms)")
    if K.V["wake"]:
        print(f"wake word gate, \"{K.V['wake']}\" + command, a trial every 5 s:")
        stream, trials, slot = wake_trials(args.per_word, args.speech_db)
        score_wake(run_stream(stream, params), trials, slot)


if __name__ == "__main__":
    main()
