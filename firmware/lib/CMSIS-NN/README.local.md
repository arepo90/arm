# CMSIS-NN (vendored)

- Source: https://github.com/ARM-software/CMSIS-NN, tag `v8.0.0`
  (commit 13c97dbb6f781d4aab38ed34e6e441f42b79aff4, 2026-08-20). Apache-2.0, see `LICENSE`.
- Copied unmodified: `Include/` and the int8/int16 sources of `Source/`. Left out: the float
  sources (`*_f16.c`, `*_f32.c`, which need the float API this project doesn't enable) and the
  Python bindings (`Source/Bindings`).
- Used by `lib/kws` for the int8 network. Every build that compiles these sources must define
  `CMSIS_NN_USE_SINGLE_ROUNDING` (`library.json` does it for PlatformIO; `scripts/kws/test_host.py`
  for the PC build), because `scripts/kws/quantize.py` reproduces that rounding exactly.
- Plain C with no other dependency: the same files build for bare metal.
