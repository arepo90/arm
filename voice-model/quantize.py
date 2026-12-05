"""Post-training int8 quantization of a trained 1d network, in the arithmetic of CMSIS-NN.

  python3 quantize.py models/tc_m.pt              # calibrate, compare with float, export to lib/kws
  python3 quantize.py models/tc_m.pt --no-export
  KWS_VOCAB=commands python3 quantize.py models/commands_tc_m.pt   # exports to scripts/kws/build/commands

The quantized network is also saved as models/<name>_int8.pkl; test_host.py checks the C code against it.
The export goes to the vocabulary's export_dir (kws_dsp.VOCABS).

- Weights: int8, symmetric (no zero point), one scale per output channel for the convolutions and
  one for the fully connected layer. Biases: int32 at the scale of input x weight.
- Activations: int8 with a scale and a zero point. Their ranges are measured on augmented training
  audio ("calibration"); after a ReLU the range starts at 0, so all 256 levels are >= 0.
- forward_int() reproduces lib/CMSIS-NN's integer arithmetic exactly (built with
  CMSIS_NN_USE_SINGLE_ROUNDING), so test_host.py requires bit-identical int8 outputs from the C code.
"""
import argparse
import pickle
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

import kws_dsp as K
from export import fold_bn
from train import HERE, SILENCE, Augmenter, batch, corpus, load_model, load_noise, select


@dataclass
class QConv:
    k: int
    cin: int
    cout: int
    pool: bool
    w: np.ndarray       # int8 [cout][k][cin]
    b: np.ndarray       # int32 [cout]
    mult: np.ndarray    # int32 [cout], with shift: requantization factor in_scale * w_scale / out_scale
    shift: np.ndarray   # int32 [cout]
    in_zp: int
    out_zp: int


@dataclass
class QModel:
    arch: str
    in_scale: float     # feature (after mean removal) = (q - in_zp) * in_scale
    in_zp: int
    convs: list
    fc_w: np.ndarray    # int8 [classes][channels]
    fc_b: np.ndarray    # int32 [classes]
    fc_mult: int
    fc_shift: int
    fc_in_zp: int
    logit_scale: float
    logit_zp: int


def save_qmodel(qm, path):
    with open(path, "wb") as f:
        pickle.dump(asdict(qm), f)  # plain fields: loadable whichever script saved it


def load_qmodel(path):
    with open(path, "rb") as f:
        d = pickle.load(f)
    d["convs"] = [QConv(**c) for c in d["convs"]]
    return QModel(**d)


def quantize_multiplier(m):
    """real factor m > 0 -> (multiplier, shift) with m = multiplier * 2^(shift - 31), as TFLite."""
    if m == 0:
        return 0, 0
    frac, exp = np.frexp(m)
    q = int(round(frac * (1 << 31)))
    if q == 1 << 31:
        q //= 2
        exp += 1
    assert -31 < exp <= 30, f"requantization factor {m} out of range"
    return q, int(exp)


def requantize(acc, mult, shift):
    """CMSIS-NN arm_nn_requantize with CMSIS_NN_USE_SINGLE_ROUNDING (int64, arithmetic shifts)."""
    acc = np.asarray(acc, np.int64)
    total = 31 - np.asarray(shift, np.int64)
    r = (acc * np.asarray(mult, np.int64)) >> (total - 1)
    return (r + 1) >> 1


def c_div(a, n):
    """C integer division (truncates toward zero) by a positive n."""
    return np.sign(a) * (np.abs(a) // n)


def asym(lo, hi):
    """int8 scale and zero point covering [lo, hi] (widened to include 0)."""
    lo, hi = min(lo, 0.0), max(hi, 0.0)
    scale = (hi - lo) / 255 or 1.0
    zp = int(np.clip(round(-128 - lo / scale), -128, 127))
    return float(np.float32(scale)), zp


def input_inv_scale(qm):
    return np.float32(1.0 / qm.in_scale)


def quantize_input(qm, feats):
    """Normalized float features (B, frames, mel) -> int8, as lib/kws does it in float32."""
    x = feats.astype(np.float32) * input_inv_scale(qm)
    return np.clip(np.rint(x).astype(np.int32) + qm.in_zp, -128, 127).astype(np.int8)


def forward_int(qm, q):
    """int8 network input (B, frames, mel) -> int8 logits (B, classes), exactly like lib/kws + CMSIS-NN."""
    x = q.astype(np.int64)
    for L in qm.convs:
        B, T, C = x.shape
        h = L.k // 2
        xp = np.pad(x - L.in_zp, ((0, 0), (h, h), (0, 0)))           # zero padding at the real 0
        patches = np.stack([xp[:, j:j + T] for j in range(L.k)], 2)   # (B, T, k, C)
        acc = patches.reshape(B, T, -1) @ L.w.reshape(L.cout, -1).T.astype(np.int64) + L.b
        x = np.clip(requantize(acc, L.mult, L.shift) + L.out_zp, L.out_zp, 127)  # ReLU: real 0 = out_zp
        if L.pool:
            T2 = x.shape[1] // 2
            x = np.maximum(x[:, 0:2 * T2:2], x[:, 1:2 * T2:2])
    T = x.shape[1]
    s = x.sum(1)
    x = np.clip(c_div(s + np.where(s > 0, T // 2, -(T // 2)), T), -128, 127)  # arm_avgpool_s8 rounding
    acc = (x - qm.fc_in_zp) @ qm.fc_w.T.astype(np.int64) + qm.fc_b
    return np.clip(requantize(acc, qm.fc_mult, qm.fc_shift) + qm.logit_zp, -128, 127).astype(np.int8)


def probs_of(qm, logits_q):
    z = (logits_q.astype(np.float32) - qm.logit_zp) * np.float32(qm.logit_scale)
    z = np.exp(z - z.max(1, keepdims=True))
    return z / z.sum(1, keepdims=True)


def calibration_features(n=4096, seed=0):
    """Normalized features of n augmented training clips (keywords, unknown and silence), as the
    network sees them in training."""
    device = "cuda" if torch.cuda.is_available() else "cpu"
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    x_mm, words, split, source = corpus()
    itr, ytr = select(words, split, source)["train"]
    pick = rng.choice(len(itr), n, replace=False)
    aug, logmel = Augmenter(load_noise(), device), K.TorchLogMel(device)
    out = []
    for i in range(0, n, 512):
        p = pick[i:i + 512]
        y = torch.from_numpy(ytr[p])
        y[: len(p) // 10] = SILENCE  # some silence too
        xb = batch(x_mm, itr[p])
        xb[: len(p) // 10] = 0
        with torch.no_grad():
            out.append(K.normalize(logmel(aug(xb, y))).cpu().numpy())
    return np.concatenate(out)


def quantize(model, feats):
    """Float model + normalized calibration features -> QModel."""
    assert model.kind == "1d" and model.head == "gap", "int8 export supports 1d networks with average pooling"
    model = model.cpu().eval()
    mods = list(model.features)
    relu_out = []
    hooks = [m.register_forward_hook(lambda m, i, o: relu_out.append(o.detach().numpy()))
             for m in mods if isinstance(m, nn.ReLU)]
    logits = []
    hooks.append(model.fc.register_forward_hook(lambda m, i, o: logits.append(o.detach().numpy())))
    with torch.no_grad():
        for i in range(0, len(feats), 512):
            model(torch.from_numpy(feats[i:i + 512]))  # feats are normalized; normalizing again is a no-op
    for h in hooks:
        h.remove()
    n_relu = sum(isinstance(m, nn.ReLU) for m in mods)
    act_hi = [max(float(a.max()) for a in relu_out[j::n_relu]) for j in range(n_relu)]
    logits = np.concatenate(logits)

    in_scale, in_zp = asym(float(feats.min()), float(feats.max()))
    s_prev, z_prev = in_scale, in_zp
    convs = []
    ci = 0
    for i, m in enumerate(mods):
        if not isinstance(m, nn.Conv1d):
            continue
        w, b = fold_bn(m, mods[i + 1])                       # [cout][k][cin]
        w, b = w.detach().numpy().astype(np.float64), b.detach().numpy().astype(np.float64)
        s_w = np.maximum(np.abs(w).reshape(len(w), -1).max(1), 1e-12) / 127
        s_out, z_out = act_hi[ci] / 255, -128
        mult, shift = zip(*[quantize_multiplier(s_prev * s / s_out) for s in s_w])
        convs.append(QConv(
            k=m.kernel_size[0], cin=m.in_channels, cout=m.out_channels,
            pool=i + 3 < len(mods) and isinstance(mods[i + 3], nn.MaxPool1d),
            w=np.clip(np.round(w / s_w[:, None, None]), -127, 127).astype(np.int8),
            b=np.round(b / (s_prev * s_w)).astype(np.int32),
            mult=np.array(mult, np.int32), shift=np.array(shift, np.int32), in_zp=z_prev, out_zp=z_out))
        s_prev, z_prev = s_out, z_out
        ci += 1
    W, bfc = model.fc.weight.detach().numpy().astype(np.float64), model.fc.bias.detach().numpy().astype(np.float64)
    s_fw = max(np.abs(W).max(), 1e-12) / 127
    logit_scale, logit_zp = asym(float(logits.min()), float(logits.max()))
    fc_mult, fc_shift = quantize_multiplier(s_prev * s_fw / logit_scale)
    return QModel(arch=model.arch, in_scale=in_scale, in_zp=in_zp, convs=convs,
                  fc_w=np.clip(np.round(W / s_fw), -127, 127).astype(np.int8),
                  fc_b=np.round(bfc / (s_prev * s_fw)).astype(np.int32),
                  fc_mult=fc_mult, fc_shift=fc_shift, fc_in_zp=z_prev,
                  logit_scale=logit_scale, logit_zp=logit_zp)


def test_features(n_sil=300):
    """Normalized features and labels of the test set, as train.py evaluates it (fixed noise)."""
    from train import with_silence
    device = "cuda" if torch.cuda.is_available() else "cpu"
    x_mm, words, split, source = corpus()
    idx, y = with_silence(*select(words, split, source)["test"], n_sil)
    aug, logmel = Augmenter(load_noise(), device), K.TorchLogMel(device)
    out = []
    for i in range(0, len(idx), 1024):
        ib = idx[i:i + 1024]
        xb = batch(x_mm, np.maximum(ib, 0))
        xb[torch.from_numpy(ib < 0)] = 0
        with torch.no_grad():
            out.append(K.normalize(logmel(aug(xb, torch.from_numpy(y[i:i + 1024]), train=False))).cpu().numpy())
    return np.concatenate(out), y


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("checkpoint")
    ap.add_argument("--no-export", action="store_true")
    ap.add_argument("--calib", type=int, default=4096, help="calibration clips")
    args = ap.parse_args()
    model = load_model(HERE / args.checkpoint if not args.checkpoint.startswith("/") else args.checkpoint)
    qm = quantize(model, calibration_features(args.calib))
    feats, y = test_features()
    with torch.no_grad():
        p_f = torch.softmax(model(torch.from_numpy(feats)), 1).numpy()
    p_q = probs_of(qm, forward_int(qm, quantize_input(qm, feats)))
    print(f"{model.arch}: test accuracy float {np.mean(p_f.argmax(1) == y):.4f}, int8 {np.mean(p_q.argmax(1) == y):.4f}; "
          f"same top class {np.mean(p_f.argmax(1) == p_q.argmax(1)):.4f}, max |p float - p int8| {np.abs(p_f - p_q).max():.3f}")
    print(f"input scale {qm.in_scale:.4f} zp {qm.in_zp}; logits scale {qm.logit_scale:.4f} zp {qm.logit_zp}")
    if not args.no_export:
        import export
        saved = Path(args.checkpoint).with_name(Path(args.checkpoint).stem + "_int8.pkl")
        save_qmodel(qm, HERE / saved)
        K.V["export_dir"].mkdir(parents=True, exist_ok=True)
        export.write_int8(qm, K.V["export_dir"] / "kws_model.h", saved.as_posix())


if __name__ == "__main__":
    main()
