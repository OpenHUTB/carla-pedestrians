# Repeat experiments and controls (2026-12-05)

Scripts behind the six Town01 turnaround repeats, the length-matched one-way
control, the s1 re-acquisition and the five Town05 straight-route repeats. The
trajectories and per-run tables are distributed as `datasets/Repeats_20261205`
in the asset bundle and are not tracked here.

## Rebuild the table

```bash
python3 neuro/kbs/repeats/eval_repeats.py --root <bundle>/datasets/Repeats_20261205
```

Reads the bundle layout directly and prints the closed-loop per-run table,
mean/sd/median, paired differences (bootstrap CI, one-sided Wilcoxon), recovery
factors and the Town05 repeat summary. Caliber: skip 400 frames, fit the
similarity transform on the next 500, read the terminal frame.

Expected for the six repeats: EKF core 765.84 ± 24.57 m, loop line
15.23 ± 23.11 m (median 6.69, range 3.04--62.27), paired median −765.40 m
(CI −783.6 to −702.9), p = 0.016, recovery 11.7--257.0×. For Town05: full
system 21.94 ± 9.32 m, EKF+scale 21.01 ± 7.44 m, paired difference
+0.93 ± 2.31 m, negative in two of five repeats.

## Files

| file | role |
|---|---|
| `eval_repeats.py` | bundle reader and table rebuild (the entry point above) |
| `turn_collect.py` | Town01 turnaround acquisition wrapper (empty town, fixed start pose) |
| `oneway_collect.py` | length-matched one-way control, same start pose and road, no lane flip |
| `rep_collect_fixed.py` | fixed-start-pose repeat acquisition used for Town05 |
| `eval_turn.py` | single-run anchored/full Sim(3) evaluator used during the campaign |
| `summarize_turn6.py` | working-tree summariser; expects `NLM_REPEAT_ROOT` with `turn_runs/` and `nlm_data/` |
| `run_new_pipelines.ps1`, `run_s2off.ps1` | session wrappers (depth replay, DINOv2, MATLAB NLM, S2-off); absolute paths of the acquisition machine, kept for provenance |
| `turn_closed_loop_metrics_n6.csv` | per-run metrics table quoted in the paper |

The acquisition wrappers import the repository collector
`neuro/00_collect_data/IMU_Vision_Fusion_EKF.py`; set `NLM_COLLECT_DIR` to
override. The replay chain uses the internal MATLAB NLM reference
(`run_p2s.m`), which is not part of this folder.
