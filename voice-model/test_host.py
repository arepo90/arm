"""Check that the firmware's C code (lib/kws, compiled for the PC) matches the Python model.

  python3 test_host.py            # the network exported to lib/kws, on every Speech Commands test clip
  KWS_VOCAB=commands python3 test_host.py   # that vocabulary's export (scripts/kws/build/commands) on
                                            # every test clip of its datasets

Prints PASS when the C features match numpy and the C probabilities match the Python model: PyTorch
for a float network; for an int8 one, quantize.forward_int(), whose int8 logits the C code must
reproduce exactly. lib/CMSIS-NN is built for the PC once (build/libcmsisnn.a).
"""
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import torch
from scipy.signal import resample_poly

import kws_dsp as K
from train import HERE, batch, corpus, load_model, select, with_silence

REPO = K.REPO
LIB = REPO / "lib/kws"
SRC = K.V["export_dir"]  # lib/kws, or a vocabulary's own export with lib/kws's sources copied in
BIN = HERE / "build/host_test" if SRC == LIB else SRC / "host_test"
NN = REPO / "lib/CMSIS-NN"
NN_LIB = HERE / "build/libcmsisnn.a"
NN_FLAGS = ["-DCMSIS_NN_USE_SINGLE_ROUNDING", f"-I{NN}/Include"]  # as lib/CMSIS-NN/library.json


def build_cmsis_nn():
    srcs = sorted(NN.glob("Source/**/*.c"))
    if NN_LIB.exists() and NN_LIB.stat().st_mtime >= max(p.stat().st_mtime for p in srcs):
        return
    objdir = HERE / "build/cmsis-nn"
    objdir.mkdir(parents=True, exist_ok=True)

    def cc(src):
        obj = objdir / f"{src.stem}.o"
        subprocess.run(["gcc", "-std=c11", "-O2", "-w", *NN_FLAGS, "-c", str(src), "-o", str(obj)], check=True)
        return str(obj)

    with ThreadPoolExecutor() as ex:
        objs = list(ex.map(cc, srcs))
    NN_LIB.unlink(missing_ok=True)
    subprocess.run(["ar", "rcs", str(NN_LIB), *objs], check=True)


def build():
    BIN.parent.mkdir(exist_ok=True)
    build_cmsis_nn()
    if SRC != LIB:
        assert (SRC / "kws_model.h").exists(), f"nothing exported to {SRC} yet (train.py or quantize.py)"
        for f in ("kws.c", "kws.h", "kws_tables.h"):
            shutil.copy2(LIB / f, SRC / f)
    subprocess.run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", f"-I{SRC}", *NN_FLAGS, "-o", str(BIN),
                    str(HERE / "host_test.c"), str(SRC / "kws.c"), str(NN_LIB), "-lm"], check=True)


def exported_source():
    """-> (path the exported network came from, True if int8)"""
    head = (SRC / "kws_model.h").read_text()[:400]
    m = re.search(r"(?:export|quantize)\.py from (\S+) ", head)
    assert m, f"{SRC}/kws_model.h names no source; re-export it (train.py --export-from or quantize.py)"
    return HERE / m.group(1), "#define KWS_MODEL_INT8 1" in head


def run_c(mode, clips):
    out = subprocess.run([str(BIN), mode], input=clips.astype(np.int16).tobytes(),
                         capture_output=True, check=True).stdout
    rec = np.frombuffer(out, np.float32).reshape(len(clips), -1)
    n = K.NFRAMES * K.NMEL
    return rec[:, :n].reshape(-1, K.NFRAMES, K.NMEL), rec[:, n:]


def main():
    build()
    src, int8 = exported_source()
    x_mm, words, split, source = corpus()
    idx, y = with_silence(*select(words, split, source)["test"], 300)
    x = batch(x_mm, np.maximum(idx, 0)).numpy()
    x[idx < 0] = 0
    ref = np.stack([K.logmel_np(c.astype(np.float32) / 32768) for c in x])
    exact = True
    if int8:
        import quantize as Q
        qm = Q.load_qmodel(src)
        print(f"{src.name} ({qm.arch}, int8) on {len(x)} test clips")
        q_in = Q.quantize_input(qm, K.normalize(ref))
        out = subprocess.run([str(BIN), "net8"], input=q_in.tobytes(), capture_output=True, check=True).stdout
        c_logits = np.frombuffer(out, np.int8).reshape(len(x), -1)
        py_logits = Q.forward_int(qm, q_in)
        exact = np.array_equal(c_logits, py_logits)
        print(f"int8 logits C == Python (same quantized inputs): {'all identical' if exact else 'DIFFERENT'} "
              f"({np.mean(np.all(c_logits == py_logits, 1)):.4f} of clips)")
        ref_p = Q.probs_of(qm, py_logits)
    else:
        model = load_model(src)
        print(f"{src.name} ({model.arch}) on {len(x)} test clips")
        with torch.no_grad():
            ref_p = torch.softmax(model(torch.tensor(ref)), 1).numpy()

    feats, probs = run_c("clip16k", x)
    print(f"features  max |C - numpy|      = {np.abs(feats - ref).max():.2e}")
    print(f"probs     max |C - Python|     = {np.abs(probs - ref_p).max():.2e}")
    print(f"argmax agreement C vs Python   = {(probs.argmax(1) == ref_p.argmax(1)).mean():.4f}")
    print(f"C accuracy (clean test clips)  = {(probs.argmax(1) == y).mean():.4f}")

    sub = np.random.default_rng(0).permutation(np.nonzero(idx >= 0)[0])[:500]  # spoken clips
    x48 = np.clip(np.stack([resample_poly(c.astype(np.float32), 3, 1) for c in x[sub]]), -32768, 32767)
    f48, p48 = run_c("clip48k", x48)
    # the decimator delays the audio by ~16 samples, so the 48 kHz path is close, not exact
    corr = np.mean([np.corrcoef(a.ravel(), b.ravel())[0, 1] for a, b in zip(f48, ref[sub])])
    print(f"48 kHz path: feature corr {corr:.4f}, argmax agreement {(p48.argmax(1) == ref_p[sub].argmax(1)).mean():.4f}")
    agree = (probs.argmax(1) == ref_p.argmax(1)).mean()
    if int8:  # float features differ in the last bits, which can move an input by one int8 step
        ok = exact and np.abs(feats - ref).max() < 1e-2 and agree > 0.995
    else:
        ok = np.abs(feats - ref).max() < 1e-2 and np.abs(probs - ref_p).max() < 1e-3
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
