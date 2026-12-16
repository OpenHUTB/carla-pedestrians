# Reproducing the paper — script map

Every number in the manuscript traces to one of the scripts below. Paths are
relative to the repository root; scripts are intended to be run from
`neuro/kbs/` (most of them `chdir` to their own location, so either works).

Environment: `pip install -r neuro/requirements.txt`; for the learned components
(scale-head training, DINOv2 embeddings) additionally
`pip install -r neuro/requirements-learned.txt`.

## Release identity

The version this document describes is tagged `kbs-submission-20261211` on
branch `polish/pre-submission`. Cite the tag, not a bare branch name: the
branch moves, the tag does not.

```bash
git fetch --tags && git checkout kbs-submission-20261211
git rev-parse HEAD          # the exact commit the tagged numbers come from
```

The asset bundle carries its own `MANIFEST.sha256`; verify with
`sha256sum -c MANIFEST.sha256` before running anything. Two things are
deliberately outside the tag and the bundle: the raw CARLA frame trees and the
SynPerData ground truth (Section 4, rows 1 and 6).

### Table numbers in the submission build (81 pp.)

The build deposited with the journal has 18 tables over 81 pages. This document was
first written against the 89-page release, whose numbering is retired; two of its
tables no longer sit in the main text, planarity being Supplementary Table S4 and the
five-repeat table Supplementary Table S5. The current order is:

| Table | Content |
|---|---|
| 1 | comparison of bio-inspired frameworks |
| 2 | the ten state entries |
| 3 | observation branches of the fusion core |
| 4 | path-integration gains and cell sizes |
| 5 | the five record types |
| 6 | deployed loop-closure gate set |
| 7 | the three query schemas |
| 8 | the functional chain |
| 9 | dataset characteristics |
| 10 | ablation ladder |
| 11 | main results, two calibers |
| 12 | per-module runtime |
| 13 | biological ablation |
| 14 | loop-candidate audit |
| 15 | closed-loop benchmark |
| 16 | candidate pairs on KITTI 07 |
| 17 | loop-gate sweep |
| 18 | external comparison |

---

## 0. Pre-flight

| Step | Command | Checks |
|---|---|---|
| dataset structure | `python3 neuro/kbs/check_datasets.py` | the five per-sequence files the metrics need (`ground_truth.txt`, `fusion_pose.txt`, `visual_odometry.txt`, `slam_results/trajectories.mat`, `slam_results/experiences.mat`); exit code 0 = ready |
| number guard | `python3 neuro/kbs/check_baseline.py --offline` | 113 frozen baseline numbers (`baseline_frozen.json`); it guards the **committed** metric files against accidental edits (no data needed, so it cannot validate recomputation) and exits 1 on any regression — run it after touching any of the JSON files |

Re-run log against the released bundle (2026-11, six sequences): `check_datasets.py`
passes on all; `compute_final_metrics.py` and `se3_metrics.py` reproduce the
committed numbers **cell for cell** — loop-line 41.14 / 22.91 / 39.49 / 18.61 /
18.45 m (Sim(3)) over the untuned core, the last of these being the bundle's stand-in for the printed KITTI cell (13.94, carried from the fine-tuned run); the `EKF` and `VO` columns are identical to Table 11, cross-check
`PASS`, closed-loop terminal drift 842.54 → 55.92 m (15.07×). What the bundle
does *not* contain is listed in §1, "What the released asset bundle covers".

---

## 1. Table by table

Manuscript table numbering (as compiled in `NeuroSLAM_KBS.pdf`, 81 pp.) follows the list
above. Tables 1, 2, 4--8, 10, 13, 14, 16 and 17 have no standalone section below; their
values live in the JSON files in this directory and are cross-checked by
`run_all_checks.py` where a machine check exists. The internal JSON keys `table1` /
`table3` in `expected_values.json` predate the renumbering and refer to the datasets and
results tables respectively.

### Table S4 — planarity of the evaluated routes

`python3 neuro/kbs/src/terrain_stats.py --root <repro_assets>/datasets --json terrain.json`
reads each sequence's `ground_truth.txt` and writes the per-sequence extremes of
roll and pitch and the vertical excursion, which is every entry of this table.
The CARLA logs carry the angles in radians and the KITTI conversions in degrees,
so the script converts by family and wraps the KITTI angles into [-180, 180)
before taking an absolute maximum. Verified output on the released bundle is
`terrain_stats.json` in this directory, in the order (max |roll|, max |pitch|,
vertical range): Town05 0.46 / 0.56 deg / 0.03 m, Town03 1.51 / 10.02 / 8.01,
Town07 15.20 / 15.54 / 9.86, Town10HD 0.38 / 0.49 / 0.01, KITTI 07 4.35 / 1.88 / 0.72.
The range is max(z) - min(z) and counts only the two endpoints. The same JSON
carries `vertical_path_m`, the accumulated sum |z[t+1] - z[t]|, which is a
different quantity and the one the planarity prose uses when it apportions a
stretch of route to the vertical motion: Town05 0.51, Town03 8.40, Town07 21.66,
Town10HD 0.45, KITTI 07 5.54. The two are not interchangeable, so a stretch can
carry most of the path while accounting for less of the range.
The script also writes the distribution that the prose uses to separate a spike
from a persistent tilt, namely the 99th percentile of the frame-wise
max(|roll|,|pitch|), the fraction of frames above 5 deg, and the mean grade from
the vertical excursion over route length: Town05 0.44 / 0.000 / 0.00,
Town03 9.58 / 0.113 / 0.97, Town07 5.05 / 0.013 / 0.91,
Town10HD 0.43 / 0.000 / 0.00, KITTI 07 3.64 / 0.000 / 0.06.

### Dead-reckoning bound (the dead-reckoning paragraph)

`python3 neuro/kbs/src/imu_dead_reckoning.py --root <repro_assets>/datasets --json imu_dr.json`
integrates each route's `aligned_imu.txt` with no visual, depth or map input:
first-frame attitude from the reference, initial velocity from the first five
reference samples, gyroscope for attitude, accelerometer minus gravity for
translation, no bias or gravity estimation. It reproduces the numbers of that
paragraph: 1.0–1.6 m at 10 s and 4.7–7.6 m at 30 s on all four towns, then
696 m (Town05), 1.29 km (Town03) and 1.34 km (Town10HD) at 250 s, with Town07
reaching 414 m at 60 s and 98.7 km at 250 s. The verified output is `imu_dr.json`
in this directory. The first record of every IMU file is a device-initialisation
artefact and is filtered out by an acceleration-magnitude test.

### Table 9 — dataset characteristics
Not a computed table: lengths and frame counts come from the collection logs,
and the template/node/link counts are the ones written into
`neuro/kbs/final_metrics.json` by step 2 below (`NUM_EXPS`, template count,
accepted-link count per sequence).

### Table 3 — observation branches and thresholds
The thresholds are source constants, not a produced table. Authoritative file:
`neuro/00_collect_data/IMU_Vision_Fusion_EKF.py`, constant block at the top
(`R_heading`, `R_vel`, `R_att`, `R_pos`, `R_Z_PRIOR`, `SCALE_R_BASE`,
`DEPTH_SCALE_R`, `DEPTH_SCALE_DEADBAND`, `POSITION_WIN`, `HEADING_MAX_STEP`,
`TURN_GATE_*`, `VO_SCALE_Q`, `Q_cont`, `P0`). The chi-square thresholds sit in
the same class (`chi2_heading`, `chi2_vel`, `chi2_att`, `chi2_scale`,
`chi2_pos`). The heading branch is switched by `HEADING_OBS_ENABLED`, which is
`False` in the configuration that produced the reported numbers.

### Supplementary numbers (S.1 / S.2 / S.3)
`neuro/kbs/supplementary_metrics.json` records the figures quoted in the supplementary
material. **S.2** (KITTI-07 dual baseline) is derivable from `se3_metrics.json` (the
`KITTI07Data_IMU_Fusion` row). **S.3** (KITTI-09) was regenerated on 2026-12-01 from the
raw drive and is no longer a carried row: the sequence is assembled by
`kitti09_assemble_raw.py` and `kitti_prepare_fusion.py`, and the four reported
configurations are rerunnable from it (`P2FT94_KITTI09.m` for the 07-fitted 128-d
embedding, `P2FT94_KITTI09_ZS.m` for the untuned 384-d one). The regenerated row reads
loop line 37.40 / 57.42 m against EKF core 40.13 / 57.07 m (Sim(3) / SE(3)), against
monocular VO 207.83 / 212.50 m, and supersedes the 2026-10 batch numbers (42.37 / 42.34
and 54.63 / 54.77) that earlier drafts quoted. **S.1** (KITTI-07 true-VIO replay) comes
from an internal batch whose trajectories are **not** part of the released bundle, so
those numbers (17.75 / 44.01 / 23.13 / 23.12 / 40.99 m) cannot be recomputed here; they
are recorded in the same JSON for traceability and are available from the authors on
request.

### Table 12 — per-module runtime and throughput
The timing numbers (67--76~FPS on the four CARLA towns, 39~FPS / 25.6~ms on
KITTI~07, and the per-module shares in Table~12) come from full `matlab -batch`
wall-clock runs plus one MATLAB-profiler pass on a 250-frame KITTI~07 subset;
the underlying measurements (per-town frame counts, wall clock, ms/frame,
profiler shares) are kept in the internal measurement log that is not part of
this repository. They are **not** recomputable from the
released asset bundle: they need the raw frames and a MATLAB install on the
reference hardware (Intel Core i9-14900HX, 32~GB RAM, CPU only). Per-module
shares are quoted from the profiler pass because profiler overhead inflates
absolute times (34.4 vs 25.6~ms/frame); the end-to-end FPS numbers are from the
clean wall-clock runs.

### Table 18 — external comparison (our rows)
Only our own rows are recomputable; the published rows are literature values
taken from the KITTI odometry leaderboard and from the original papers.

```bash
python3 neuro/kbs/kitti_rte.py <repro_assets>/datasets/KITTI07Data_IMU_Fusion
```

Expected (official relative translation error, \% of traversed distance):

| row | RTE raw | RTE after 7-DoF alignment | ATE (m) | RTE after dropping top-50 frames |
|---|---|---|---|---|
| EKF core | 94.72 | 72.09 | 22.09 | 38.20 |
| full system | 101.06 | 75.15 | 18.45 | 46.91 |

These eight numbers belong to the untuned core; the printed KITTI 07 entry of the loop-line column is the fine-tuned run (13.94) and is carried. `run_all_checks.py` (section E) recomputes the eight numbers above and compares them
with `expected_values.json -> table6`, so Table~11 is no longer the one table
whose rows had no machine check.

### Table 11 — main results (5 scenarios × 2 calibers)
```bash
python3 neuro/kbs/se3_metrics.py               # -> se3_metrics.json : Table 11, all four configurations × both calibers
python3 neuro/kbs/compute_final_metrics.py     # -> final_metrics.json : loop-line caliber only (Table 9 counts + §4.4 ablation row)
```

Both scripts honour `NLM_DATA_ROOT`, so the released bundle can be evaluated in place
without copying it into `neuro/data/`:

```bash
NLM_DATA_ROOT=<bundle>/datasets python3 neuro/kbs/compute_final_metrics.py
NLM_DATA_ROOT=<bundle>/datasets python3 neuro/kbs/se3_metrics.py
```

**Three trajectory directories feed these numbers, and only the first is the
full system.** Prepare them per sequence before running either script:

| directory / file | configuration it holds | used by |
|---|---|---|
| `slam_results_scale_nlm/trajectories.mat` | **full system** (EKF core + scale head + loop line) — this is the `Ours` column of Table 11 | `se3_metrics.py` → `NLM-fullsystem` |
| `slam_results/trajectories.mat` | loop line only, no scale branch | `se3_metrics.py` → `NLM-loopline`; `compute_final_metrics.py` → `nlm` |
| `slam_results_orbonly/trajectories.mat` | loop line with classical ORB descriptors (§4.4 ablation) | `se3_metrics.py` → `ORB-only` |
| `_p11_backup_20261014/<seq>/fp_head030.txt` | EKF core + scale head, no loop (dead-band 0.30 replay) | `se3_metrics.py` → `EKF+scale` |

Consequently `final_metrics.json` reports the **loop-line** value (Town05:
41.14 m), not the 18.07 m quoted in Table 11; the full-system column must be
read from `se3_metrics.json`. Run both scripts, and compare against
`se3_metrics.json` for Table 11 and against `final_metrics.json` only for the
Table 9 counts and the "loop line over the unscaled EKF core" ablation row.

Data roots are overridable, so the released asset bundle can be evaluated
without copying it into `neuro/data/`:

```bash
NLM_DATA_ROOT=/path/NLM_Repro_Assets_*/datasets \
NLM_BACKUP_ROOT=/path/_p11_backup_20261014 \
python3 neuro/kbs/se3_metrics.py
```

### What the released asset bundle covers (checked 2026-11)

`se3_metrics.json` marks every cell it computed from the data root with no
flag, and every cell carried over from an earlier batch with `"carried": true`
(listed in `_meta.configs_carried`). Running `se3_metrics.py` over
`NLM_Repro_Assets_*` reproduces, cell by cell:

| column | status in the asset bundle | note |
|---|---|---|
| `EKF`, `VO` (both calibers) | **recomputed** | 15 cells, all match Table 11 to the printed precision |
| `NLM-loopline` (both calibers) | **recomputed** | 41.14 / 46.37 (Town05), 18.45 / 29.99 (KITTI 07, untuned 384-d core) |
| `Ours` and loop-line on KITTI 07 (13.94 / 17.68) | carried | fine-tuned 128-d and true-VIO-core runs; the bundle's `slam_results_p2ft_t94` is the pre-fix Sim(3) version (23.33) |
| `Ours` on 4 CARLA sets (18.07 / 15.31 / 28.75 / 14.44 Sim(3)) | carried | needs `slam_results_scale_nlm/`, not in the bundle |
| `EKF+scale` (20.10 / 16.07 / 27.90 / 14.44) | carried | needs `_p11_backup_20261014/<seq>/fp_head030.txt` |
| `ORB-only` (44.72 on Town05) | carried | needs `slam_results_orbonly/` |
| KITTI 09 row (Table 11 and Supplementary S.3) | **regenerated** | sequence assembled from the public raw drive on 2026-12-01; the four rows are rerunnable, see the S.3 note above |

To close the three carried groups, run this on the machine that holds the
original run tree — it copies what the evaluator needs (inputs, the closed-loop
`slam_results/`, and the missing artifacts), verifies row counts against the
ground truth, and writes a sha256 manifest. `--src` accepts the run tree
(`<src>/01_NeuroSLAM_Datasets/...`), the released bundle root
(`<src>/datasets/...`), or its `datasets/` sub-directory — the level is
auto-detected:

```bash
python3 neuro/kbs/export_repro_bundle.py --src /path/to/runs --out neuro/kbs/repro_assets --check-only  # dry run
python3 neuro/kbs/export_repro_bundle.py --src /path/to/runs --out neuro/kbs/repro_assets
```

`neuro/kbs/repro_assets/` is kept out of the repository (see the comment block
in `.gitignore`); the manuscript states that the bundle is available from the
corresponding author on reasonable request. If it is ever published with the
repository, uncomment the release rules in `.gitignore`. When it exists locally
it is read directly by the evaluator, so no copying into `neuro/data/` is needed:

```bash
NLM_DATA_ROOT=neuro/kbs/repro_assets/01_NeuroSLAM_Datasets \
NLM_BACKUP_ROOT=neuro/kbs/repro_assets/_p11_backup_20261014 \
python3 neuro/kbs/se3_metrics.py
```

The expected `--src` layout is documented in the script header
(`01_NeuroSLAM_Datasets/<seq>/slam_results_*` plus `_p11_backup_20261014/<short>/fp_head030.txt`).
Once those artifacts exist, the `carried` cells turn into recomputed cells on
the next `se3_metrics.py` run — no edits to the JSON are needed.

MATLAB cross-check of the same two calibers: `neuro/kbs/crosscheck_sim3.m`.
Per-frame error curves for a single sequence: `python3 neuro/kbs/perframe_err.py`.

### Ablation (§4.4)
```bash
# scale branch on/off, and the deployed dead-band setting
python3 neuro/kbs/replay_depth_ab.py --sets Town05 Town03 Town07 Town10HD \
        --depth-file depth_scale_head.txt --deadband 0.30 --tag head030
python3 neuro/kbs/replay_depth_ab.py --sets Town05 --nodp --tag nodp
```
MATLAB re-anchoring variants: `kb_replay_ab.m`, `kb_replay_ab_simple.m`.
Fixed-R ablation is a runtime flag inside the filter (`fixed_r`), which makes
`_r_scale` return 1.0.

### Scale branch (§3.6)
```bash
python3 neuro/kbs/scale_series_p1.py      # per-frame GT / kinematic / depth scale series -> scale_p1/scale_series_<seq>.npz
python3 neuro/kbs/pr_scale_head.py        # train-once on Town05/03/07 -> pr_scale_head.pt
python3 neuro/kbs/predict_kitti_depth_head.py   # zero-shot on KITTI 07 (the failure reported in S.1)
```

### Loop-closure line (§3.8)
```bash
python3 neuro/kbs/pr_dinov2_embed.py      # frozen DINOv2-S embeddings per frame (needs `transformers`)
python3 neuro/kbs/pr_train_head.py        # train-once metric-learning head -> pr_head.pt
python3 neuro/kbs/pr_eval_finetuned.py    # fine-tuned embeddings + P/R on all five sequences
python3 neuro/kbs/tau_scan.py             # similarity-threshold sweep behind tau = 0.94
python3 neuro/kbs/diag_pr_gates.py        # gate-by-gate attribution of every true/false loop
```
Gate constants used by the MATLAB detector: `HART_INPUT_GATE / HART_FORGET_GATE /
HART_OUTPUT_GATE` (defaults 0.5 / 0.5 / 0.9); grid search: `grid_search_gates.sh`.

### Threshold sensitivity without a GPU (four simulated routes; backs no table)
`tau_scan.py` re-runs the head, so it needs CUDA and `pr_head.pt`.
`neuro/kbs/src/tau_sensitivity.py` answers the same question from the stored
embeddings instead: it re-thresholds `slam_results/pr_dinov2s_ft.npy` on the four
simulated routes, needs neither a GPU nor the head checkpoint, and sweeps
0.88--0.98 rather than 0.90--0.98.

```bash
python3 neuro/kbs/src/tau_sensitivity.py --root <bundle>/datasets --json /tmp/tau.json
```

Released values: Town05 holds 1 true event with 8--11 false ones across
0.90--0.96, Town03 and Town10HD release nothing above 0.92, and Town07 is the
only sensitive route (5 true / 5 false at 0.88, 3 true / 1 false at 0.94, 2 true
/ 0 false from 0.96 on, the pair's median ground-truth gap falling to 1.1 m at
0.98). The script reports event counts, the true/false split and the
ground-truth spacing of each accepted pair, and **not** ATE: the relaxation that
turns an event set into a trajectory lives in the MATLAB reference, so this is
the part of the sweep the released features alone can answer. It backs no table.
Table 17 is the KITTI 07 sweep and is reproduced through the MATLAB drivers, and
the 09 sweep is Supplementary S.3.

### Table 15 — closed-loop benchmark (§4.5; six repeats and the archived run)
Route: Town01 **turnaround** (out-and-back on the same streets), re-collected as
an empty town — same sensor suite, 20 Hz logging and 12 km/h speed command as the
five main sequences, but no background traffic, so the measured drift is
attributable to the loop machinery alone. Length 881 m / 500 s / 10000 frames,
realized average 6.3 km/h; 36 accepted loop-closure events.

Caliber: **anchored Sim(3)** — the similarity transform is fitted on the first
100 frames and then applied unchanged to the whole trajectory (stricter than the
full-Sim(3) refit of Table 11, which would absorb the drift the benchmark is meant
to expose). The quantity reported in §4.5 is the **terminal error** (last-frame
position error after the anchored fit), *not* the RMSE over the whole trajectory.
`kb_s2_se3_check` prints both and labels the caliber, because an earlier version
returned RMSE only and therefore printed 87.25 / 477.76 instead of the paper's
55.92 / 842.54.

```bash
python3 neuro/kbs/export_closed_loop_inputs.py \
        --seq ../data/01_NeuroSLAM_Datasets/Town01Turnaround_IMU_Fusion --out /tmp
# then, in MATLAB:
#   kb_s2_se3_check            % or kb_s2_se3_check('/tmp')
```

`export_closed_loop_inputs.py` writes the five `/tmp/se3_*.txt` files that the
MATLAB script reads (whitespace-free `x,y,z`, one row per frame, truncated to the
common length; events one frame index per line). Verified values on the released
bundle:

| file | content | terminal (paper) | RMSE (diagnostic) |
|---|---|---|---|
| `se3_final.txt` | deployed trajectory (A + loop re-anchoring) | **55.92 m** | 87.25 m |
| `se3_ekf.txt` | EKF core (`fusion_pose.txt`) | **842.54 m** | 477.76 m |
| `se3_pres2.txt` | before the loop correction (A only) | 565.31 m (not reported) | 331.66 m |

Per-event transients: `neuro/kbs/loop_event_deltas.py` reports, for each of the 36
accepted events, the anchored error immediately before and at the event frame
(`loop_event_deltas.json`). 32 of the 36 events raise the instantaneous error, the
worst being frame 9970 ($+$349.41 m). The 55.92 m of Section 4.5 is the terminal
value at frame 9999, i.e. **29 frames after that last event**, once the relaxation
has acted; both numbers describe the same run and are reported separately on
purpose.

Ground truth length 881.5 m over 10000 frames; 36 accepted events
(`a_final/loop_constraint_events.mat`, `NLM_LOOP_EVENTS` = 36 rows). Ratio
842.54 / 55.92 = 15.07, the "15x" of §4.5; it is the smallest of the seven
pairings, because the archived core drift exceeds every repeat.

### Table 15, upper block — six repeats and the two controls

The six closed-loop repeats, the length-matched one-way control, the s1
re-acquisition and the five Town05 repeats are distributed as
`datasets/Repeats_20261205` in the asset bundle (not tracked here):

| path | content |
|---|---|
| `closed_loop/turn_s1 ... turn_s6` | six repeats, seeds 4101--4106, 10000 frames each, 843--883 m |
| `controls/oneway_s1` | length-matched one-way control, 6000 frames, 749 m, no revisit |
| `controls/turn_s1_rerun` | re-acquisition of `turn_s1` with the identical seed and route |
| `town05/fixed_s2003 ... fixed_s2008` | five Town05 straight-route repeats, 5000 frames, 423--812 m |
| `tables/` | per-run metrics quoted in the paper |

Each closed-loop run directory carries `repeat_control.txt` (seed, map, start
pose, frame cap, traffic counts, CARLA version), `ground_truth.txt`,
`fusion_pose_ekf.txt`, `fusion_pose_ekf_scale.txt`, `nlm_s2on.txt`,
`nlm_s2off.txt` and `depth_scale.txt`; the Town05 directories carry the control
file, ground truth and EKF pose.

Rebuild the closed-loop block with the paper's caliber (skip 400 frames, fit the
similarity transform on the next 500, read the terminal frame):

```bash
python3 neuro/kbs/repeats/eval_repeats.py --root <bundle>/datasets/Repeats_20261205
```

It prints the per-run table, mean/sd/median per method, the paired differences
with a percentile bootstrap CI and a one-sided Wilcoxon test, the recovery
factors, and the Town05 repeat summary from
`tables/repeat_fixed_all_methods.csv`. Expected: EKF core 765.84 ± 24.57 m,
loop line 15.23 ± 23.11 m (median 6.69, range 3.04--62.27), paired median
−765.40 m (CI −783.6 to −702.9), p = 0.016, recovery 11.7--257.0×;
Town05 full system 21.94 ± 9.32 m against EKF+scale 21.01 ± 7.44 m,
paired difference +0.93 ± 2.31 m, negative in two of five repeats.

Acquisition wrappers (`NLM_COLLECT_DIR` overrides the collector path):
`neuro/kbs/repeats/turn_collect.py`, `oneway_collect.py`,
`rep_collect_fixed.py`. The working-tree summariser `summarize_turn6.py` expects
`NLM_REPEAT_ROOT` to hold `turn_runs/` and `nlm_data/` from the acquisition
machine; the released bundle is read by `eval_repeats.py` instead.
`run_new_pipelines.ps1` and `run_s2off.ps1` are the session wrappers that drove
depth-scale replay, DINOv2 embedding, the MATLAB NLM run and the S2-off replay;
they keep the absolute paths of the acquisition machine and are included for
provenance rather than as turnkey scripts. The replay itself uses the internal
MATLAB NLM reference (`run_p2s.m`), which is not part of this repository.

---

### Figure 6 / §4.6 — common-window rescoring of the 120 s mono-inertial case

The four rows of Figure 6 are each scored on their own sample set: 2,399 camera
stamps for NeuroLocMap, the EKF core and pure VO, and OpenVINS's 1,144 poses.
The text also quotes a re-scoring on the intersection.

```bash
python3 neuro/kbs/common_window_ate.py     # -> common_window_ate.json
```

Inputs (full run tree, not the small bundle): the 120 s re-collection
`times.txt`, the OpenVINS TUM output, the dense ground truth, and
`slam_results_t03_recap_fix/trajectories.mat`. The script first reproduces the
published per-set rows (53.76 / 53.91 / 60.80 / 9.73 m Sim(3)) so a mismatch is
visible immediately, then re-scores all four on the 2,345 stamps inside the
overlap with OpenVINS interpolated onto that grid. Expected: 53.40 / 53.54 /
58.55 / 9.66 m Sim(3) and 53.54 / 53.64 / 66.21 / 14.24 m SE(3).

---

## 2. Figures

All figure scripts read the same data root as the metric scripts; point it at the
released bundle (or at a full run tree) before running them:

```bash
export NLM_DATA_ROOT=<repro_assets>/datasets        # <seq>/ with GT, fusion_pose, VO, slam_results
export NLM_KITTI_DIR=<repro_assets>/KITTI_07        # optional, defaults to $NLM_DATA_ROOT/../KITTI_07
export NLM_BACKUP_ROOT=<repro_assets>/_p11_backup_20261014   # only for the ablation figure
export NLM_OUT_ROOT=<dir>                          # optional, scratch dir for dc_review.py (default: neuro/kbs/dc_review_out)
export NLM_FIG_OUT_ROOT=<dir>                      # optional, where the MATLAB figure scripts write (default: script dir / pwd)
export NLM_GT_ROOT=<dir>                           # optional, SynPerData GT for neuro/06_main/run_main.m (NOT in the bundle)

python3 neuro/kbs/regen_figures.py         # representative_performance, performance_summary, ablation, KITTI in/out
python3 neuro/kbs/make_all_results_fig.py  # 5-scenario Sim(3)/SE(3) overview + KITTI external RTE
python3 neuro/kbs/regen_ekf_curves.py      # EKF error curves used in the failure analysis
```

Two caveats, both scripted to fail loudly rather than silently:

- `ablation_unified.pdf` also needs the EKF+scale replay
  (`$NLM_BACKUP_ROOT/Town05/fp_head030.txt`), which the small asset bundle does not
  carry. With the bundle alone the script prints `[SKIP] ablation_unified.pdf`
  and still writes the other three figures; run
  `export_repro_bundle.py` first to obtain that file.
- `perframe_err.py` needs the complete run tree (`slam_results/exp_trajectory.txt`),
  not the `.mat`-only bundle; missing sequences are skipped with a message.

Four figures are **not** script-generated: the graphical abstract (`1_abstract.pdf`),
the framework diagram (`2_framework.pdf`), the grid-cell diagram
(`3d_grid_cell_network.pdf`) and the fusion-principle diagram
(`imu_visual_complementary_fusion.pdf`) were exported from the `.pptx` sources in
`fig/`; `src/` holds early draft drawing scripts whose outputs are not used.

All figures land in `neuro/kbs/fig/` and are the files `\includegraphics` pulls
in the LaTeX sources. `neuro/kbs/SCRIPTS.md` indexes every script in this
directory and says which ones belong to the published pipeline.

---

## 3. Manuscript sources

`NeuroSLAM_KBS.tex` (main, elsarticle) inputs `sec_related_work.tex`,
`sec_method_expanded.tex`, `experiment_section.tex`. Build:

```bash
pdflatex NeuroSLAM_KBS.tex && bibtex NeuroSLAM_KBS \
  && pdflatex NeuroSLAM_KBS.tex && pdflatex NeuroSLAM_KBS.tex
```

Supplementary: `supplementary_KBS.tex` (includes `supplementary.tex`).
Cover letter: `cover_letter_KBS.tex`. Highlights: `highlights.tex`.

---

## 4. Known gaps

| Gap | Status |
|---|---|
| processed CARLA sequences not hosted | minimal asset bundle (six sequences, ground truth + EKF/VO + loop-line trajectories) is released; full raw frames available on request |
| `Ours` column on the 4 CARLA sets, `EKF+scale` column, `ORB-only` ablation | artifacts not in the released bundle; use `export_repro_bundle.py` on the original run tree to package them, then re-run `se3_metrics.py` |
| KITTI 09 row (Table 11 and Supplementary S.3) | regenerated from the public raw drive on 2026-12-01 (6.55 GB download, assembled by `kitti09_assemble_raw.py`); rerun the two `P2FT94_KITTI09*.m` drivers to reproduce all four rows |
| EKF gate thresholds not swept by a shipped script | fixed before the ablation runs, values are source constants |
| `*.m` legacy scripts | kept for provenance; published numbers come from the Python path |
| SynPerData ground truth (`01_SynPerData_GT.txt`) | not in the repository nor in the asset bundle; point `NLM_GT_ROOT` at your own copy if you rerun `neuro/06_main/run_main.m` |
| Repeat replay (`run_p2s.m`) | part of the internal MATLAB NLM reference, not shipped; `repeats/` carries the acquisition and evaluation scripts, and the bundle carries the archived trajectories |
| Table 12 raw timing runs | the two MATLAB drivers (`FPS_CLEAN_RUN.m`, `FPS_PROBE_RUN.m`) were session scripts under `/tmp` and are not in the repository; the measured values are kept in an internal log, but the measurement cannot be re-executed from the repo alone |

`se3_metrics.json` records this itself: computed cells are plain, carried cells
carry `"carried": true`, and `_meta.configs_carried` lists them.
