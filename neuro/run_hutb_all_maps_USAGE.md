# HUTB All-Maps One-Click Data Collection Guide

Script: `neuro/run_hutb_all_maps.py`
Windows launcher: `neuro/run_hutb_all_maps.bat`

Purpose: automatically switch through maps on the latest HUTB simulator, run `IMU_Vision_Fusion_EKF.py` to collect BILM/NeuroSLAM data, and summarize frame count, runtime, planar RMSE, endpoint error, and other metrics for each map.

---

## 1. Prerequisites

Default paths are resolved relative to the repository root (`carla-pedestrians/`):

- Simulator: `../hutb_simulator/hutb/CarlaUE4.exe`
- Simulator Python API: `../hutb_simulator/pyapi312`
- Collector: `neuro/00_collect_data/IMU_Vision_Fusion_EKF.py`
- Python 3.12: the `.bat` launcher prefers `py -3.12` from `PATH`; if launched with another `python`, the script switches to a Python 3.12 interpreter automatically
- CARLA service: `localhost:2000`

Usually no manual environment setup is needed. If the simulator is located elsewhere, pass repo-relative paths via `--sim-dir`, `--pyapi-dir`, `--python`, or set `HUTB_SIM_DIR`, `HUTB_PYAPI_DIR`, `HUTB_PYTHON`.

---

## 2. Quick Start

### Option A: Double-click

Double-click `neuro/run_hutb_all_maps.bat`.

Default behavior: run all 20 `Town*` maps, 5000 frames per map, retry failed maps up to 2 times, and write results to `neuro/data_hutb/`.

### Option B: Command line

Run from the repository root (the directory containing `neuro/`):

```powershell
python neuro/run_hutb_all_maps.py
```

---

## 3. Common Commands

### Quick validation (recommended first)

All 20 Town maps, 40 frames each:

```powershell
python neuro/run_hutb_all_maps.py --max-frames 40 --retries 2
```

Only selected maps:

```powershell
python neuro/run_hutb_all_maps.py --maps Town02,Town03 --max-frames 40 --retries 2
```

`--maps Town02,Town03` runs only those two maps.

### Full collection

All Town maps, 5000 frames each (default values):

```powershell
python neuro/run_hutb_all_maps.py
```

Selected maps with the default frame count:

```powershell
python neuro/run_hutb_all_maps.py --maps Town01,Town02,Town03
```

### Rerun while preserving old data

Re-collect completed maps; old directories are moved to `_backups/` automatically:

```powershell
python neuro/run_hutb_all_maps.py --maps Town02 --force
```

Write rerun data to a separate root so the original output directory stays untouched:

```powershell
python neuro/run_hutb_all_maps.py --maps Town02 --output-root neuro/data_hutb_rerun
```

### List available maps

Print the server map list and exit without collecting:

```powershell
python neuro/run_hutb_all_maps.py --list-maps
```

### Try all maps (including non-Town maps)

```powershell
python neuro/run_hutb_all_maps.py --maps all --max-frames 40
```

If a non-Town map cannot be loaded by the server, it is marked `SKIP_UNSUPPORTED` and is not counted as a normal failure.

### Headless simulator launch

```powershell
python neuro/run_hutb_all_maps.py --offscreen
```

### Keep the simulator running after collection

```powershell
python neuro/run_hutb_all_maps.py --keep-simulator
```

By default, a simulator started by the script is closed after all maps finish.

### Add background traffic and pedestrians

```powershell
python neuro/run_hutb_all_maps.py --traffic-vehicles 20 --pedestrians 10
```

Both are disabled by default (`0`) to avoid interfering with trajectory evaluation.

---

## 4. Options

| Option | Default | Description |
|---|---:|---|
| `--maps` | `town` | `town`=all Town* maps; `all`=all server maps; or comma-separated map names such as `Town02,Town03` |
| `--max-frames` | `5000` | Frames per map; use `40` for quick validation |
| `--output-root` | `neuro/data_hutb` | Output root, relative to the repository root; each map writes to `<root>/<map>/` |
| `--retries` | `2` | Maximum retries per map after failure; each retry restarts the simulator and picks a new random spawn point |
| `--force` | off | Ignore completed datasets and re-collect; old directories are moved to `_backups/` |
| `--timeout` | `0` | Absolute timeout in seconds per map; `0` disables the absolute timeout |
| `--stall-timeout` | `600` | Terminate if no new frame appears for this many seconds |
| `--control-timeout-limit` | `4` | Abort the attempt after this many 60-second control-command timeouts |
| `--map-load-timeout` | `240` | Map loading timeout in seconds |
| `--startup-timeout` | `180` | Simulator startup timeout in seconds |
| `--keep-simulator` | off | Keep the simulator running after completion |
| `--offscreen` | off | Launch simulator with `-RenderOffScreen -quality-level=Low` |
| `--no-start-simulator` | off | Do not start the simulator; require an existing service at `localhost:2000` |
| `--reuse-simulator` | off | Do not restart the simulator before every map; faster, but currently not recommended on HUTB because consecutive map switches can fail |
| `--traffic-vehicles` | `0` | Number of background vehicles |
| `--pedestrians` | `0` | Number of background pedestrians |
| `--sim-dir` | `../hutb_simulator/hutb` | Simulator directory containing `CarlaUE4.exe`, relative to the repository root |
| `--pyapi-dir` | `../hutb_simulator/pyapi312` | CARLA Python API directory, relative to the repository root |
| `--python` | auto-detect 3.12 | Python interpreter for the collector; a repo-relative path is recommended |
| `--host` / `--port` | `localhost` / `2000` | CARLA service address and port |
| `--list-maps` | off | Print the server map list and exit |

---

## 5. Output Layout

Default output root is `neuro/data_hutb/` (the paper's old dataset `neuro/data/` is never touched):

```text
neuro/data_hutb/
├── Town01/
│   ├── 0001.png ... 5000.png
│   ├── ground_truth.txt
│   ├── fusion_pose.txt
│   ├── visual_odometry.txt
│   ├── aligned_imu.txt
│   ├── dataset_metadata.txt
│   ├── trajectory_comparison.png
│   └── trajectory_comparison.pdf
├── Town01_Opt/
├── ...
├── logs/
│   ├── Town01.log
│   └── ...
├── _backups/                 # Old directories moved before rerun
├── run_summary.json          # JSON summary of the current run
└── summary.csv               # CSV table of the current run
```

`summary.csv` columns: `map,status,frames,duration_s,rmse_xy_m,end_error_xy_m,vo_end_error_xy_m,note`.

---

## 6. How It Works

1. **Fresh simulator process before every map**: on the current HUTB build, switching maps repeatedly with `load_world` inside one process can hang the collector during sensor/control setup; restarting per map is the default and costs about 10–15 seconds per map.
2. **Warmup after map load**: the script waits for the server to advance one real frame after loading, reducing the chance of the first control command hitting a 60-second timeout on large maps.
3. **Spawn settling**: on some maps (for example Town15) vehicles spawn about 4 m above the ground; the collector waits for the vehicle to settle before planning the route.
4. **Automatic retries**: a failed map restarts the simulator and chooses a new random spawn point; default maximum is 2 retries.
5. **Resume support**: completed and valid datasets are skipped by default; missing, broken, or incomplete maps are re-collected.
6. **Dataset validation**: success requires five non-empty text files, enough frames, ground-truth path length >= 0.5 m, and `[EKF UPDATE]` entries in the log, preventing static or padded data from being accepted.

Status values:

| Status | Meaning |
|---|---|
| `OK` | Collection succeeded and passed quality checks |
| `SKIP_DONE` | Existing dataset is complete and valid, skipped |
| `SKIP_UNSUPPORTED` | Map is not listed by the server or cannot be loaded |
| `FAIL` | Still failed after retries; check `logs/<map>.log` |

---

## 7. FAQ

**Q: Why does a map sometimes wait 60 seconds before continuing?**
A: Large HUTB maps occasionally hit a 60-second timeout on the first control call after loading. The script detects this, waits, and retries automatically; maps such as Town03 and Town10HD may take 1–2 minutes.

**Q: Why restart the simulator for every map?**
A: Consecutive map switches inside one HUTB process have been observed to cause collection failures. Restarting per map is the most reliable mode; `--reuse-simulator` disables it but is not recommended.

**Q: Will rerunning a map delete old data?**
A: No. The old directory is moved to `_backups/<map>_<timestamp>/`; new data is written to `<output-root>/<map>/`.

**Q: How do I check whether everything succeeded?**
A: Check the final summary table in the terminal, or open `summary.csv` / `run_summary.json`. Zero `FAIL` entries means all maps succeeded.

**Q: Where is the log for one map?**
A: `logs/<map>.log`; retry history is kept as `logs/<map>_try1.log`, `_try2.log`, etc.

**Q: How far has this been tested?**
A: All 20 Town maps passed a 40-frame smoke test (test output directory: `neuro/data_hutb_smoke8/`). A full 5000-frame run across all maps has not yet been completed end to end.