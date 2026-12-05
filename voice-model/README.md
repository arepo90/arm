# E. Voice model

The keyword spotter that runs on the Teensy (`../firmware/lib/kws`): a small 1-D convolutional network
(68,308 parameters), int8, run with CMSIS-NN. 20 classes: silence, unknown, the digits zero to nine, the
wake word "computer", and open, close, hold, release, point, rest, stop.

## Results (test set, before int8 quantisation)

16,684 clips: **91.8 %** (Speech Commands 94.0 %, MSWC 89.3 %, silence 99.7 %).
Per-word recall and every training run are in `results/results.jsonl`; the full training logs are in
`results/logs/` (the model in the firmware: `commands_tc_m.log`).

## Files

| File | What it does |
| --- | --- |
| `kws_dsp.py` | Front end shared with the firmware (filters, window, mel filterbank), vocabularies |
| `mswc.py` | Extracts keyword and "unknown" clips from the MLCommons Spoken Words corpus |
| `train.py` | Trains the network (Speech Commands + MSWC, noise augmentation with `data/noise/`) |
| `quantize.py` | Post-training int8 quantisation in CMSIS-NN arithmetic; exports the C headers |
| `export.py` | Writes a network to `kws_model.h` and `kws_labels.h` |
| `test_host.py` | Checks the C code (compiled for the PC) against the Python model |
| `test_stream.py` | Continuous listening: test words over room noise, hits / misses / false alarms |
| `voice.py`, `live_view.py`, `host_test.c` | Tools: talk to the Teensy, live view on the PC, the C library on the PC |
| `models/commands_tc_m.pt` | The trained float network that `quantize.py` turns into the firmware's |

## Steps

Needs Python 3 with PyTorch, NumPy, SciPy and soundfile, and Speech Commands v0.02 in
`~/datasets/speech_commands_v0.02`.

```bash
export KWS_VOCAB=commands
python3 mswc.py --download && python3 mswc.py       # MSWC clips
python3 train.py                                    # -> models/commands_tc_m.pt
python3 quantize.py models/commands_tc_m.pt         # -> build/commands/kws_model.h, kws_labels.h
python3 test_host.py                                # C code == Python model
```

Copy the two headers into `../firmware/lib/kws/` to put a new network in the firmware.
