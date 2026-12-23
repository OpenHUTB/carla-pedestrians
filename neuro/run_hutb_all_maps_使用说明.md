# HUTB 全地图一键采集脚本使用说明

脚本位置：`neuro/run_hutb_all_maps.py`
双击入口：`neuro/run_hutb_all_maps.bat`

作用：在最新 HUTB 模拟器上自动逐张切换地图，调用 `IMU_Vision_Fusion_EKF.py` 采集 BILM/NeuroSLAM 所需数据，并汇总每张地图的帧数、耗时、平面 RMSE、终点误差等结果。

---

## 1. 运行前准备

默认按仓库相对位置查找（以下均相对于仓库根目录 `carla-pedestrians/`）：

- 模拟器：`../hutb_simulator/hutb/CarlaUE4.exe`
- 模拟器 Python API：`../hutb_simulator/pyapi312`
- 采集脚本：`neuro/00_collect_data/IMU_Vision_Fusion_EKF.py`
- Python 3.12：双击入口优先使用 PATH 中的 `py -3.12`；如果使用其它 `python` 启动，脚本也会自动切换到 3.12 解释器
- CARLA 服务：`localhost:2000`

一般不需要手动配置环境变量。如果目录位置不同，可用 `--sim-dir` / `--pyapi-dir` / `--python` 传入相对仓库根目录的路径，或设置 `HUTB_SIM_DIR` / `HUTB_PYAPI_DIR` / `HUTB_PYTHON`。

---

## 2. 最快开始

### 方式 A：双击运行

直接双击 `neuro/run_hutb_all_maps.bat`。

默认行为：依次跑全部 20 张 `Town*` 地图，每张 5000 帧，失败自动重试 2 次，输出到 `neuro/data_hutb/`。

### 方式 B：命令行运行

在仓库根目录（包含 `neuro/` 的目录）执行：

```powershell
python neuro/run_hutb_all_maps.py
```

---

## 3. 常用命令

### 快速验证（推荐先跑）

全部 20 张 Town 地图各采 40 帧：

```powershell
python neuro/run_hutb_all_maps.py --max-frames 40 --retries 2
```

只验证某几张地图：

```powershell
python neuro/run_hutb_all_maps.py --maps Town02,Town03 --max-frames 40 --retries 2
```

`--maps Town02,Town03` 表示**只跑这两张图**，不会跑其它地图。

### 正式采集

全部 Town 地图，每张 5000 帧（默认值，可省略参数）：

```powershell
python neuro/run_hutb_all_maps.py
```

只跑指定地图的全量数据：

```powershell
python neuro/run_hutb_all_maps.py --maps Town01,Town02,Town03
```

### 强制重跑

忽略已有完整数据，重新采集；旧目录自动移到 `_backups/`：

```powershell
python neuro/run_hutb_all_maps.py --maps Town02 --force
```

### 查看服务器地图列表

只列地图并退出，不启动采集：

```powershell
python neuro/run_hutb_all_maps.py --list-maps
```

### 尝试全部地图（包括非 Town 地图）

```powershell
python neuro/run_hutb_all_maps.py --maps all --max-frames 40
```

非 Town 地图若服务器无法加载，会记为 `SKIP_UNSUPPORTED`，不算普通失败。

### 无窗口启动模拟器

```powershell
python neuro/run_hutb_all_maps.py --offscreen
```

### 采集结束后保留模拟器

```powershell
python neuro/run_hutb_all_maps.py --keep-simulator
```

默认情况下，脚本自己启动的模拟器会在全部采集结束后关闭。

### 加背景车流/行人

```powershell
python neuro/run_hutb_all_maps.py --traffic-vehicles 20 --pedestrians 10
```

默认都关闭（`0`），避免干扰轨迹评估。

---

## 4. 参数说明

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `--maps` | `town` | `town`=全部 Town*；`all`=服务器全部地图；或逗号分隔地图名，如 `Town02,Town03` |
| `--max-frames` | `5000` | 每张地图采集帧数；快速验证可用 `40` |
| `--output-root` | `neuro/data_hutb` | 输出根目录（相对仓库根目录），每张图写到 `<root>/<地图名>/` |
| `--retries` | `2` | 单张地图失败后最多重试次数；每次重试会重启模拟器并重新随机出生点 |
| `--force` | 关闭 | 忽略已完成数据强制重采，旧目录移到 `_backups/` |
| `--timeout` | `0` | 单张地图绝对超时秒数；`0` 表示不设绝对超时 |
| `--stall-timeout` | `600` | 连续多少秒没有新帧认为卡死并终止 |
| `--control-timeout-limit` | `4` | 控制命令 60 秒超时达到多少次后中止该次尝试 |
| `--map-load-timeout` | `240` | 单张地图加载超时秒数 |
| `--startup-timeout` | `180` | 模拟器启动等待超时秒数 |
| `--keep-simulator` | 关闭 | 结束后保留模拟器 |
| `--offscreen` | 关闭 | 用 `-RenderOffScreen -quality-level=Low` 启动模拟器 |
| `--no-start-simulator` | 关闭 | 不自动启动模拟器，要求 `localhost:2000` 已有可用服务 |
| `--reuse-simulator` | 关闭 | 不在每张图前重启模拟器；更快但当前 HUTB 连续切图容易异常，不推荐 |
| `--traffic-vehicles` | `0` | 背景车辆数量 |
| `--pedestrians` | `0` | 背景行人数量 |
| `--sim-dir` | `../hutb_simulator/hutb` | 模拟器目录（含 `CarlaUE4.exe`，相对仓库根目录） |
| `--pyapi-dir` | `../hutb_simulator/pyapi312` | CARLA Python API 目录（相对仓库根目录） |
| `--python` | 自动查找 3.12 | 指定 Python 解释器（建议传相对仓库根目录的路径） |
| `--host` / `--port` | `localhost` / `2000` | CARLA 服务地址与端口 |
| `--list-maps` | 关闭 | 只打印服务器返回的地图列表并退出 |

---

## 5. 输出目录结构

默认输出到 `neuro/data_hutb/`（不会覆盖论文旧数据 `neuro/data/`）：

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
├── _backups/                 # 重跑/失败残留的旧目录
├── run_summary.json          # 本次汇总（JSON）
└── summary.csv               # 本次汇总（表格）
```

`summary.csv` 字段：`map,status,frames,duration_s,rmse_xy_m,end_error_xy_m,vo_end_error_xy_m,note`。

---

## 6. 脚本的工作机制

1. **每张地图前重启全新模拟器进程**：当前 HUTB 同一进程连续 `load_world` 切图后，采集器容易在传感器或控制阶段卡死，因此默认每图重启（约多 10–15 秒/张）。
2. **自动预热**：地图加载后先等待服务器真实跑一帧，降低大图首个控制命令 60 秒超时的概率。
3. **车辆落地等待**：部分地图（如 Town15）出生点悬空约 4 米，采集前会等车辆落稳再规划路线。
4. **失败自动重试**：单张地图失败会重启仿真器换随机出生点重试，默认最多 2 次。
5. **断点续跑**：默认跳过已经完整且有效的数据集；只重跑缺失、损坏或未完成的地图。
6. **数据有效性校验**：要求 5 个文本文件非空、图片帧数达标、轨迹长度 ≥ 0.5 m、日志存在 `[EKF UPDATE]`，防止把静止/补帧数据当成功。

状态含义：

| 状态 | 含义 |
|---|---|
| `OK` | 本次采集成功并通过质量检查 |
| `SKIP_DONE` | 之前已完成且有效，本次跳过 |
| `SKIP_UNSUPPORTED` | 服务器地图列表里没有/无法加载该地图，跳过 |
| `FAIL` | 重试后仍失败，查看对应 `logs/<地图名>.log` |

---

## 7. 常见问题

**Q：为什么某张图跑得很慢，等了 60 秒才继续？**
A：HUTB 大图加载后偶尔出现首个控制命令等待 60 秒。脚本会自动等待、检测并重试；`Town03`、`Town10HD` 等地图可能耗时 1–2 分钟，属于已知现象。

**Q：为什么脚本要反复重启模拟器？**
A：实测同一 HUTB 进程连续切图后容易采集异常，默认每图重启是最稳的方案。`--reuse-simulator` 可以关闭，但不推荐。

**Q：重跑某张图，旧数据会被删吗？**
A：不会。旧目录会移到 `_backups/<地图>_<时间戳>/`，新数据重新写到 `<output-root>/<地图名>/`。

**Q：怎么看是否全部成功？**
A：看命令行最后的汇总，或打开 `summary.csv` / `run_summary.json`。`FAIL` 为 0 即全部成功。

**Q：只想看某张图的日志？**
A：打开 `logs/<地图名>.log`；如果该图经过重试，历史日志会保留为 `logs/<地图名>_try1.log`、`_try2.log`。

**Q：当前电脑上已经验证到哪一步？**
A：20 张 Town 地图各 40 帧已全部验证通过（测试目录 `neuro/data_hutb_smoke8/`）；每张 5000 帧的全量采集尚未完整跑过一轮。