# B. Test data

Raw logs of the tests in Section 8 of the report, and the scripts that make its figures.

## Logs

| Path | Date | Content; where it is used |
| --- | --- | --- |
| `logs/bench/2026-10-30_180001_bench/` | Oct. 30 | Weight bench, one servo: 71 runs (`runs/*.csv`) and their analysis; motor model, current estimate (Fig. kfit) |
| `logs/torque/2026-10-30_190502/` | Oct. 30 | Current-loop steps with a 2 kg load (Fig. bench) |
| `logs/grip/2026-11-27_t1_free_close.log` | Nov. 27 | Free-air close, old spring table (Fig. trackfix) |
| `logs/grip/2026-11-27_t2_elbow_free.log` | Nov. 27 | Elbow bends in free air: false contacts |
| `logs/grip/2026-11-27_t3_bottle_*.log` | Nov. 27 | 3 bottle runs, old table: the thumb missed |
| `logs/grip/2026-11-27_t4..t6_*.log` | Nov. 27 | Re-calibration (thumb, then all fingers) |
| `logs/grip/2026-11-27_t7_free_newtables.log` | Nov. 27 | Free-air close, new table (Fig. trackfix) |
| `logs/grip/2026-11-27_t8_*.log`, `t9_*.log` | Nov. 27 | Bottle grasps 1 and 2 (Fig. bottle, Table tests) |
| `logs/grip/2026-11-27_t10..t13_*.log` | Nov. 27 | Foam cube by voice and by the elbow; a free-air close between them |
| `logs/elbow/2026-11-25_*.log` | Nov. 25 | Elbow-bend sessions on the hand, final magnet |
| `logs/hall/2026-11-25_141120.csv` | Nov. 25 | Elbow hall sensor recording, final magnet |
| `logs/settings/settings_2026-11-30_homeall_fresh.txt` | Nov. 30 | Final calibration and spring tables (Fig. sizing) |

The hand logs (`grip/`, `elbow/`) are the Teensy's USB output with the PC time in seconds at the start of
each line: `>` a command sent, `#` a message, `L` a fast log sample, `S` a status line (10 Hz). The fields
of `L` and `S` are listed at the top of `scripts/logparse.py`. The bench and torque logs are CSV files with
a header row.

## Figures

```bash
cd scripts
python3 make_plots.py      # data figures from the logs -> out/
python3 make_diagrams.py   # block diagrams (architecture, control loop, mission) -> out/
```

Needs Python 3 with NumPy and Matplotlib.
