"""Train the keyword-spotting network and export it to the C headers (kws_model.h, kws_labels.h).

  python3 train.py                         # train the default architecture, export it to lib/kws
  python3 train.py --arch tc_s --no-export # train another architecture (model study), keep lib/kws
  python3 train.py --export-from models/tc_s.pt
  KWS_VOCAB=commands python3 train.py      # another vocabulary (kws_dsp.VOCABS): models/commands_tc_m.pt,
                                           # exported to its own directory, scripts/kws/build/commands

The recipe is the one of the first Teensy model ("v1", Oct 2026): Speech Commands, every other
dataset word as "unknown" (1200 clips per word), level/shift/noise augmentation with the dataset's
background noise plus room noise recorded through the Teensy mic (data/noise/*.wav), SpecAugment,
40 epochs, best epoch by validation accuracy. A vocabulary with "mswc" adds the MLCommons Spoken Words
clips that mswc.py extracted, and one with "per_class" balances the keywords in every epoch. Each run
appends its numbers to models/results.jsonl.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from scipy.io import wavfile

import kws_dsp as K

HERE = Path(__file__).resolve().parent
SC_ROOT = Path.home() / "datasets/speech_commands_v0.02"
SILENCE, UNKNOWN = 0, 1

# kind 2d: 3x3 convs over the (frames x mel) picture, 2x2 max-pool after all but the last, global
#          average pool. kind 1d: convs along time with the mel bands as channels, max-pool by 2 after
#          all but the last, global average pool ("flatten": pool after every conv, then flatten,
#          which is Edge Impulse's stock audio network).
ARCHS = {
    "cnn": dict(kind="2d", channels=[16, 32, 64, 64]),  # v1
    "cnn_half": dict(kind="2d", channels=[8, 16, 32, 32]),
    "tc_xs": dict(kind="1d", channels=[8, 16], k=3, head="flatten"),
    "tc_s": dict(kind="1d", channels=[32, 32, 64], k=3),
    "tc_s5": dict(kind="1d", channels=[32, 32, 64], k=5),
    "tc_s7": dict(kind="1d", channels=[32, 32, 64], k=7),
    "tc_ms": dict(kind="1d", channels=[48, 48, 64, 64], k=3),
    "tc_m": dict(kind="1d", channels=[64, 64, 96, 96], k=3),
}
DEFAULT_ARCH = "tc_m"


class KwsNet(nn.Module):
    def __init__(self, arch=DEFAULT_ARCH, n_classes=len(K.LABELS)):
        super().__init__()
        self.arch = arch
        a = ARCHS[arch]
        self.kind, self.head = a["kind"], a.get("head", "gap")
        conv, bn, pool = (nn.Conv2d, nn.BatchNorm2d, nn.MaxPool2d) if self.kind == "2d" else \
                         (nn.Conv1d, nn.BatchNorm1d, nn.MaxPool1d)
        k = a.get("k", 3)
        layers, cin, t = [], 1 if self.kind == "2d" else K.NMEL, K.NFRAMES
        for i, c in enumerate(a["channels"]):
            layers += [conv(cin, c, k, padding=k // 2, bias=False), bn(c), nn.ReLU()]
            if i < len(a["channels"]) - 1 or self.head == "flatten":
                layers.append(pool(2))
                t //= 2
            cin = c
        self.features = nn.Sequential(*layers)
        self.drop = nn.Dropout(0.2)
        self.fc = nn.Linear(cin * t if self.head == "flatten" else cin, n_classes)

    def forward(self, feats):  # (B, NFRAMES, NMEL) un-normalized log-mel
        x = K.normalize(feats)
        x = self.features(x[:, None] if self.kind == "2d" else x.transpose(1, 2))
        if self.head == "flatten":
            x = x.transpose(1, 2).flatten(1)  # time-major, like the C activations
        else:
            x = x.mean(dim=tuple(range(2, x.dim())))
        return self.fc(self.drop(x))


def cost(model):
    """(parameters, multiply-adds per inference) of the network (normalization not counted)."""
    macs = []

    def hook(m, inp, out):
        if isinstance(m, (nn.Conv1d, nn.Conv2d)):
            macs.append(out[0].numel() * m.in_channels // m.groups * int(np.prod(m.kernel_size)))
        elif isinstance(m, nn.Linear):
            macs.append(m.in_features * m.out_features)

    hs = [m.register_forward_hook(hook) for m in model.modules() if isinstance(m, (nn.Conv1d, nn.Conv2d, nn.Linear))]
    was = model.training
    model.eval()
    with torch.no_grad():
        model(torch.zeros(1, K.NFRAMES, K.NMEL, device=next(model.parameters()).device))
    model.train(was)
    for h in hs:
        h.remove()
    # as exported: batch norm folds into one bias per conv output channel
    params = sum(m.weight.numel() + (m.out_channels if isinstance(m, (nn.Conv1d, nn.Conv2d)) else m.bias.numel())
                 for m in model.modules() if isinstance(m, (nn.Conv1d, nn.Conv2d, nn.Linear)))
    return params, sum(macs)


def save_model(model, path):
    torch.save({"arch": model.arch, "labels": K.LABELS, "state": model.state_dict()}, path)


def load_model(path):
    d = torch.load(path, map_location="cpu")
    assert d["labels"] == K.LABELS, f"{path} was trained for {d['labels']}, not KWS_VOCAB={K.VOCAB}"
    model = KwsNet(d["arch"])
    model.load_state_dict(d["state"])
    return model.eval()


# ----------------------------------------------------------------------------- data

def speech_commands():
    """All Speech Commands clips, cached once: (x memmap int16 [N, CLIP], words [N], split [N])."""
    cache = SC_ROOT.parent / "kws_cache_sc"
    if not (cache / "meta.npz").exists():
        cache.mkdir(exist_ok=True)
        val = set((SC_ROOT / "validation_list.txt").read_text().split())
        test = set((SC_ROOT / "testing_list.txt").read_text().split())
        files = [(w.name, f) for w in sorted(SC_ROOT.iterdir()) if w.is_dir() and not w.name.startswith("_")
                 for f in sorted(w.glob("*.wav"))]
        print(f"caching {len(files)} Speech Commands clips (once) ...")
        x = np.lib.format.open_memmap(cache / "x.npy", "w+", np.int16, (len(files), K.CLIP))
        for i, (_, f) in enumerate(files):
            sr, a = wavfile.read(f)
            assert sr == K.SR, f
            x[i, :min(len(a), K.CLIP)] = a[:K.CLIP]
        x.flush()
        rel = [f"{w}/{f.name}" for w, f in files]
        split = np.array(["val" if r in val else "test" if r in test else "train" for r in rel])
        np.savez(cache / "meta.npz", words=np.array([w for w, _ in files]), split=split)
    meta = np.load(cache / "meta.npz")
    return np.load(cache / "x.npy", mmap_mode="r"), meta["words"], meta["split"]


class Clips:
    """Several clip arrays (memory maps) read as one: clips[idx] for an index array -> int16 [len, CLIP]."""

    def __init__(self, parts):
        self.parts = parts
        self.starts = np.cumsum([0] + [len(p) for p in parts])

    def __len__(self):
        return int(self.starts[-1])

    def __getitem__(self, idx):
        idx = np.asarray(idx)
        out = np.empty((len(idx), K.CLIP), np.int16)
        part = np.searchsorted(self.starts, idx, side="right") - 1
        for j, p in enumerate(self.parts):
            m = part == j
            if m.any():
                out[m] = p[idx[m] - self.starts[j]]
        return out


def corpus():
    """Every clip of the vocabulary's datasets: (clips, words [N], split [N], source [N]), split
    "train" / "val" / "test", source "sc" (Speech Commands) or "mswc"."""
    x, words, split = speech_commands()
    if not K.V["mswc"]:
        return x, words, split, np.full(len(words), "sc")
    cache = Path.home() / f"datasets/kws_cache_mswc_{K.VOCAB}"  # written by mswc.py
    if not (cache / "meta.npz").exists():
        raise SystemExit(f"{cache} missing: run KWS_VOCAB={K.VOCAB} python3 mswc.py (--download first)")
    m = np.load(cache / "meta.npz")
    assert list(m["keywords"]) == K.LABELS[2:], f"{cache} was extracted for other keywords: re-run mswc.py"
    xm = np.load(cache / "x.npy", mmap_mode="r")
    return (Clips([x, xm]), np.concatenate([words, m["words"]]), np.concatenate([split, m["split"]]),
            np.array(["sc"] * len(words) + ["mswc"] * len(xm)))


def select(words, split, source, unknown_per_word=1200, seed=0):
    """Clip indices and labels per split: every keyword clip, and per other Speech Commands word at
    most unknown_per_word clips for training and unknown_per_word // 8 for validation and test. MSWC's
    other words were already sampled by mswc.py. Soundalikes of keywords are left out."""
    rng = np.random.default_rng(seed)
    keywords = K.LABELS[2:]
    out = {}
    for s in ("train", "val", "test"):
        cap = unknown_per_word if s == "train" else unknown_per_word // 8
        idx = []
        for w in np.unique(words[source == "sc"]):
            wi = np.nonzero((words == w) & (split == s) & (source == "sc"))[0]
            if w not in K.V["soundalikes"]:
                idx.append(wi if w in keywords else rng.permutation(wi)[:cap])
        idx.append(np.nonzero((split == s) & (source == "mswc"))[0])
        idx = np.sort(np.concatenate(idx))
        out[s] = (idx, np.array([K.LABELS.index(w) if w in keywords else UNKNOWN for w in words[idx]]))
    return out


def load_noise():
    srcs = sorted((SC_ROOT / "_background_noise_").glob("*.wav")) + sorted((HERE / "data/noise").glob("*.wav"))
    noise = []
    for p in srcs:
        sr, x = wavfile.read(p)
        if sr != K.SR:
            print(f"skipping {p} ({sr} Hz)")
            continue
        x = x.astype(np.float32) / 32768
        noise.append(x / (np.sqrt(np.mean(x ** 2)) + 1e-9))  # unit RMS
    return noise


def batch(x_mm, idx):
    """Rows of the memory-mapped clips, in the order of idx (reads sorted, for the page cache)."""
    order = np.argsort(idx)
    out = np.empty((len(idx), K.CLIP), np.int16)
    out[order] = x_mm[idx[order]]
    return torch.from_numpy(out)


# ----------------------------------------------------------------------------- augmentation

class Augmenter:
    def __init__(self, noise, device):
        self.noise = torch.tensor(np.concatenate(noise), device=device)
        lens = np.array([len(n) for n in noise])
        self.starts = torch.tensor(np.cumsum(lens) - lens, device=device)
        self.spans = torch.tensor(lens - K.CLIP, device=device)
        self.device = device

    def noise_batch(self, n, gen=None):
        src = torch.randint(0, len(self.spans), (n,), device=self.device, generator=gen)
        off = (torch.rand(n, device=self.device, generator=gen) * self.spans[src]).long()
        return self.noise[(self.starts[src] + off)[:, None] + torch.arange(K.CLIP, device=self.device)]

    def __call__(self, x, y, train=True):
        """x: (B, CLIP) int16 tensor -> float waveform with level/noise augmentation."""
        B, dev = len(x), self.device
        x = x.to(dev).float() / 32768
        gen = None if train else torch.Generator(device=dev).manual_seed(0)  # fixed noise for eval
        u = lambda lo, hi: torch.empty(B, 1, device=dev).uniform_(lo, hi)
        is_sil = (y == SILENCE).to(dev)[:, None]
        if train:
            shift = torch.randint(-1600, 1601, (B, 1), device=dev)
            idx = torch.arange(K.CLIP, device=dev)[None] - shift
            x = torch.gather(x, 1, idx.clamp(0, K.CLIP - 1)) * ((idx >= 0) & (idx < K.CLIP))
        rms = x.pow(2).mean(1, keepdim=True).sqrt() + 1e-6
        speech_db = u(-45, -15) if train else torch.full((B, 1), -26.0, device=dev)
        x = x / rms * 10 ** (speech_db / 20)
        noise = self.noise_batch(B, gen)
        snr = u(0, 30) if train else torch.full((B, 1), 20.0, device=dev)
        use_noise = (torch.rand(B, 1, device=dev) < 0.85) if train else torch.ones(B, 1, device=dev, dtype=bool)
        sil_db = u(-80, -25) if train else torch.full((B, 1), -50.0, device=dev)
        noise_db = torch.where(is_sil, sil_db, speech_db - snr)
        x = torch.where(is_sil, 0 * x, x) + noise * 10 ** (noise_db / 20) * (use_noise | is_sil)
        floor_db = u(-95, -70) if train else torch.full((B, 1), -85.0, device=dev)
        return x + torch.randn(x.shape, device=dev, generator=gen) * 10 ** (floor_db / 20)


def spec_augment(f):
    B, T, M = f.shape
    dev = f.device
    tilt = torch.empty(B, 1, 1, device=dev).uniform_(-1, 1) * torch.linspace(-1, 1, M, device=dev)
    f = f + tilt
    for size, dim in ((5, 2), (6, 1)):  # one frequency mask and one time mask per clip
        n = f.shape[dim]
        w = torch.randint(0, size + 1, (B, 1), device=dev)
        s = (torch.rand(B, 1, device=dev) * (n - w)).long()
        r = torch.arange(n, device=dev)[None]
        m = ((r >= s) & (r < s + w))
        m = m[:, None, :] if dim == 2 else m[:, :, None]
        f = torch.where(m, f.mean(dim=(1, 2), keepdim=True), f)
    return f


# ----------------------------------------------------------------------------- export

def export_header(model, source, path=K.V["export_dir"] / "kws_model.h"):
    import export
    path.parent.mkdir(parents=True, exist_ok=True)
    export.write(model, path, Path(source).resolve().relative_to(HERE).as_posix())


# ----------------------------------------------------------------------------- training

def evaluate(model, logmel, aug, x_mm, idx, y, device, bs=1024):
    """Accuracy, confusion matrix (rows = true) and predictions. idx < 0 are silent clips."""
    model.eval()
    preds = []
    with torch.no_grad():
        for i in range(0, len(idx), bs):
            ib, yb = idx[i:i + bs], torch.from_numpy(y[i:i + bs])
            xb = batch(x_mm, np.maximum(ib, 0))
            xb[torch.from_numpy(ib < 0)] = 0
            preds.append(model(logmel(aug(xb, yb, train=False))).argmax(1).cpu())
    p = torch.cat(preds).numpy()
    conf = np.zeros((len(K.LABELS),) * 2, int)
    np.add.at(conf, (y, p), 1)
    return (p == y).mean(), conf, p


def with_silence(idx, y, n):
    return np.concatenate([idx, np.full(n, -1)]), np.concatenate([y, np.full(n, SILENCE)])


def print_confusion(conf):
    print("confusion (rows = true):")
    print("          " + " ".join(f"{l[:7]:>7}" for l in K.LABELS))
    for l, row in zip(K.LABELS, conf):
        print(f"{l:>9} " + " ".join(f"{v:7d}" for v in row))
    off = conf.copy()
    np.fill_diagonal(off, 0)
    top = np.dstack(np.unravel_index(np.argsort(-off, axis=None)[:10], off.shape))[0]
    print("most common mistakes: " + ", ".join(f"{K.LABELS[a]}->{K.LABELS[b]} {off[a, b]}" for a, b in top))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", default=DEFAULT_ARCH, choices=ARCHS)
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--unknown-per-word", type=int, default=1200)
    ap.add_argument("--per-class", type=int, default=K.V["per_class"],
                    help="keyword clips per class per epoch (default: the vocabulary's; none: every clip once)")
    ap.add_argument("--out", type=Path, help="checkpoint (default models/<arch>.pt)")
    ap.add_argument("--no-export", action="store_true", help="don't overwrite lib/kws/kws_model.h")
    ap.add_argument("--export-from", type=Path, help="export a saved checkpoint and exit")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    if args.export_from:
        export_header(load_model(args.export_from), args.export_from)
        return
    torch.manual_seed(args.seed); np.random.seed(args.seed)
    out = args.out or HERE / f"models/{'' if K.VOCAB == 'digits' else K.VOCAB + '_'}{args.arch}.pt"
    out.parent.mkdir(exist_ok=True)

    device = "cuda" if torch.cuda.is_available() else "cpu"
    print(f"vocabulary {K.VOCAB}: {', '.join(K.LABELS[2:])}")
    x_mm, words, split, source = corpus()
    sel = select(words, split, source, args.unknown_per_word)
    aug, logmel = Augmenter(load_noise(), device), K.TorchLogMel(device)
    itr, ytr = sel["train"]
    iva, yva = with_silence(*sel["val"], 300)
    ite, yte = with_silence(*sel["test"], 300)

    kw_idx = np.nonzero(ytr >= 2)[0]
    unk_idx = np.nonzero(ytr == UNKNOWN)[0]
    by_class = [np.nonzero(ytr == c)[0] for c in range(2, len(K.LABELS))]
    n_kw = args.per_class * len(by_class) if args.per_class else len(kw_idx)
    print(f"train: {len(kw_idx)} keyword, {len(unk_idx)} unknown pool; val {len(yva)}; test {len(yte)}")
    print("training clips per keyword: " + ", ".join(f"{l} {len(b)}" for l, b in zip(K.LABELS[2:], by_class)))

    model = KwsNet(args.arch).to(device)
    params, macs = cost(model)
    print(f"arch {args.arch}: {params} parameters, {macs} multiply-adds per inference")
    bs = 256
    steps_per_epoch = int(n_kw * 1.7) // bs
    opt = torch.optim.AdamW(model.parameters(), lr=3e-3, weight_decay=1e-3)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, 3e-3, total_steps=args.epochs * steps_per_epoch)
    best, t0 = 0, time.time()
    for ep in range(args.epochs):
        model.train()
        # per epoch: all keywords (or per_class of each) + 0.5x as many unknowns (fresh sample) + 0.2x silence
        kw = np.concatenate([np.random.choice(b, args.per_class, replace=len(b) < args.per_class)
                             for b in by_class]) if args.per_class else kw_idx
        idx = np.concatenate([kw, np.random.choice(unk_idx, n_kw // 2, replace=False)])
        n_sil = n_kw // 5
        order = np.random.permutation(len(idx) + n_sil)
        tot_loss = 0
        for step in range(steps_per_epoch):
            s = order[step * bs:(step + 1) * bs]
            real = s[s < len(idx)]
            xb = torch.cat([batch(x_mm, itr[idx[real]]), torch.zeros(len(s) - len(real), K.CLIP, dtype=torch.int16)])
            yb = torch.cat([torch.from_numpy(ytr[idx[real]]), torch.full((len(s) - len(real),), SILENCE)])
            feats = spec_augment(logmel(aug(xb, yb)))
            loss = F.cross_entropy(model(feats), yb.to(device), label_smoothing=0.05)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            tot_loss += loss.item()
        acc, _, _ = evaluate(model, logmel, aug, x_mm, iva, yva, device)
        print(f"epoch {ep + 1:2d} loss {tot_loss / steps_per_epoch:.3f} val acc {acc:.4f}", flush=True)
        if acc >= best:
            best = acc
            save_model(model, out)

    model = load_model(out).to(device)
    acc, conf, pred = evaluate(model, logmel, aug, x_mm, ite, yte, device)
    print(f"test acc {acc:.4f} (best val {best:.4f}), {time.time() - t0:.0f} s")
    src = np.where(ite < 0, "silence", source[np.maximum(ite, 0)])
    by_src = {s: round(float(np.mean(pred[src == s] == yte[src == s])), 4) for s in np.unique(src)}
    if K.V["mswc"]:
        print("test acc by source: " + ", ".join(f"{s} {a} ({(src == s).sum()} clips)" for s, a in by_src.items()))
    print_confusion(conf)
    recall = conf.diagonal() / conf.sum(1)
    with open(HERE / "models/results.jsonl", "a") as f:
        f.write(json.dumps({"vocab": K.VOCAB, "arch": args.arch, "seed": args.seed, "params": params, "macs": macs,
                            "per_class": args.per_class, "val_acc": round(best, 4), "test_acc": round(float(acc), 4),
                            "test_acc_by_source": by_src,
                            "recall": dict(zip(K.LABELS, np.round(recall, 3).tolist())),
                            "seconds": round(time.time() - t0)}) + "\n")
    if not args.no_export:
        export_header(model, out)


if __name__ == "__main__":
    main()
