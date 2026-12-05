"""Extract keyword and "unknown" clips from the MLCommons Multilingual Spoken Words corpus (MSWC,
English) for the current vocabulary (KWS_VOCAB), into a clip cache that train.py reads alongside
Speech Commands.

  KWS_VOCAB=commands python3 mswc.py --list       # archives needed, and which are missing
  KWS_VOCAB=commands python3 mswc.py --download   # fetch the missing ones (~320 MB each, resumable)
  KWS_VOCAB=commands python3 mswc.py              # -> ~/datasets/kws_cache_mswc_<vocab>/

The Hugging Face archives (data/opus/en/<split>/audio/<n>.tar.gz) are consecutive 60,000-row blocks of
<split>.csv in ~/datasets/mswc_en, which is sorted by word, so only the archives that hold a keyword are
needed. Their other words become "unknown" examples: a few clips per word, ten times more for words that
contain or start like a keyword ("someone", "opened", "eighteen"). MSWC splits by speaker; its dev
split is used for validation. Decoding the opus clips needs soundfile with OPUS support.
"""
import argparse
import csv
import io
import random
import tarfile
import urllib.request
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import soundfile as sf
from scipy.signal import resample_poly

import kws_dsp as K

ROOT = Path.home() / "datasets/mswc_en"
CACHE = Path.home() / f"datasets/kws_cache_mswc_{K.VOCAB}"
URL = "https://huggingface.co/datasets/MLCommons/ml_spoken_words/resolve/main/data/opus/en/{}/audio/{}.tar.gz"
SHARD_ROWS = 60000
SPLITS = {"train": "train", "dev": "val", "test": "test"}  # MSWC name -> name used here (Speech Commands')
KEYWORD_CAP = {"train": 4000, "dev": 400, "test": 400}  # clips per keyword
UNKNOWN_PER_WORD = {"train": 15, "dev": 3, "test": 3}
NEAR_MISS_FACTOR = 10
UNKNOWN_CAP = {"train": 40000, "dev": 3000, "test": 3000}


def archive(split, shard):
    return ROOT / f"{split}_{shard}.tar.gz"


def select(split, rng):
    """-> (archives holding a keyword, [(shard, member name, word)] to extract)"""
    keywords = set(K.LABELS[2:])
    rows = list(csv.DictReader(open(ROOT / f"{split}.csv")))
    shards = sorted({i // SHARD_ROWS for i, r in enumerate(rows) if r["WORD"] in keywords})
    by_word = defaultdict(list)
    for s in shards:
        for r in rows[s * SHARD_ROWS:(s + 1) * SHARD_ROWS]:
            if r["VALID"] == "True":
                by_word[r["WORD"]].append((s, r["LINK"].replace("/", "_")))  # archive member name
    picked = []
    for w in sorted(by_word):
        rng.shuffle(by_word[w])
        if w in keywords:
            picked += [(s, m, w) for s, m in by_word[w][:KEYWORD_CAP[split]]]

    def cap(w):
        near = any(w.startswith(k[:4]) or k in w for k in keywords)
        return UNKNOWN_PER_WORD[split] * (NEAR_MISS_FACTOR if near else 1)

    unknown = [(s, m, w) for w in sorted(by_word) if w not in keywords and w not in K.V["soundalikes"]
               for s, m in by_word[w][:cap(w)]]
    rng.shuffle(unknown)
    return shards, picked + unknown[:UNKNOWN_CAP[split]]


def decode_shard(job):
    path, wanted = job  # wanted: {member name: row in the cache}
    rows, clips = [], []
    with tarfile.open(path, "r:gz") as tar:
        for m in tar:
            row = wanted.get(m.name.lstrip("/"))
            if row is None:
                continue
            x, sr = sf.read(io.BytesIO(tar.extractfile(m).read()), dtype="float32")
            if x.ndim > 1:
                x = x[:, 0]
            if sr != K.SR:
                x = resample_poly(x, K.SR, sr)
            clip = np.zeros(K.CLIP, np.int16)
            x = np.clip(np.round(x[:K.CLIP] * 32768), -32768, 32767)
            clip[:len(x)] = x
            rows.append(row)
            clips.append(clip)
    return rows, np.array(clips).reshape(-1, K.CLIP)


def download(split, shard):
    out = archive(split, shard)
    part = out.with_name(out.name + ".part")
    have = part.stat().st_size if part.exists() else 0
    req = urllib.request.Request(URL.format(split, shard), headers={"Range": f"bytes={have}-"} if have else {})
    with urllib.request.urlopen(req) as r, open(part, "ab" if have and r.status == 206 else "wb") as f:
        while chunk := r.read(1 << 20):
            f.write(chunk)
    part.rename(out)
    print(f"downloaded {out.name}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", action="store_true", help="print the archives needed")
    ap.add_argument("--download", action="store_true", help="download the missing archives")
    args = ap.parse_args()
    assert K.V["mswc"], f"vocabulary {K.VOCAB} doesn't use MSWC (set KWS_VOCAB)"
    rng = random.Random(0)
    sel = {split: select(split, rng) for split in SPLITS}
    missing = [(split, s) for split, (shards, _) in sel.items() for s in shards if not archive(split, s).exists()]
    if args.list or args.download:
        for split, (shards, _) in sel.items():
            print(f"{split}: " + " ".join(f"{s}{'' if archive(split, s).exists() else ' (missing)'}" for s in shards))
        for split, s in missing if args.download else []:
            download(split, s)
        return
    if missing:
        raise SystemExit(f"missing archives {missing}: run with --download")

    picked = [(split, s, m, w) for split, (_, p) in sel.items() for s, m, w in p]
    jobs = defaultdict(dict)
    for row, (split, s, m, _) in enumerate(picked):
        jobs[split, s][m] = row
    CACHE.mkdir(exist_ok=True)
    x = np.lib.format.open_memmap(CACHE / "x.npy", "w+", np.int16, (len(picked), K.CLIP))
    found = np.zeros(len(picked), bool)
    print(f"decoding {len(picked)} clips from {len(jobs)} archives ...", flush=True)
    with Pool(8) as pool:
        for rows, clips in pool.imap_unordered(decode_shard, [(archive(*k), v) for k, v in sorted(jobs.items())]):
            x[rows] = clips
            found[rows] = True
    x.flush()
    assert found.all(), f"{(~found).sum()} clips not found in their archives"
    words = np.array([w for *_, w in picked])
    split = np.array([SPLITS[sp] for sp, *_ in picked])
    np.savez(CACHE / "meta.npz", words=words, split=split, keywords=np.array(K.LABELS[2:]))
    for sp in SPLITS.values():
        w = words[split == sp]
        kw = {k: int((w == k).sum()) for k in K.LABELS[2:]}
        print(f"{sp}: {len(w)} clips, {len(set(w) - set(kw))} other words; keywords {kw}")


if __name__ == "__main__":
    main()
