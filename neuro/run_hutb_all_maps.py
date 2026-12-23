#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""HUTB/CARLA 新仿真器全地图一键采集监督器（Windows）。

功能：
  1. 自动检查/启动 HUTB 仿真器（CarlaUE4.exe）；
  2. 自动发现可用地图（默认跑全部 Town* 行驶地图，可用 --maps all 尝试所有地图）；
  3. 逐张地图切换、调用 IMU_Vision_Fusion_EKF.py 采集，日志写入 output_root/logs/；
  4. 默认输出到 neuro/data_hutb/<地图名>，不覆盖论文旧数据 neuro/data/；
  5. 支持断点续跑（默认跳过已完成地图，--force 重跑）；
  6. 每张地图采集后自动计算平面 RMSE/终点误差，结果写入 run_summary.json 和 summary.csv；
  7. 某张地图失败/仿真器崩溃时自动记录并重启仿真器继续下一张；
  8. 所有 carla API 调用放在独立短生命周期子进程里，避免 CARLA C++ 客户端异常拖垮监督器。

用法（在 PowerShell 或 CMD 中）：
  python neuro/run_hutb_all_maps.py
  python neuro/run_hutb_all_maps.py --max-frames 40 --maps Town02,Town03   # 快速验证
  python neuro/run_hutb_all_maps.py --maps all --keep-simulator
"""

import argparse
import csv
import json
import math
import os
import shutil
import socket
import subprocess
import sys
import time
import traceback
from datetime import datetime
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
DEFAULT_SIM_DIR = Path("..") / "hutb_simulator" / "hutb"
DEFAULT_PYAPI_DIR = Path("..") / "hutb_simulator" / "pyapi312"
COLLECTOR_REL = Path("00_collect_data") / "IMU_Vision_Fusion_EKF.py"
DEFAULT_OUTPUT_ROOT = Path("neuro") / "data_hutb"


def resolve_repo_path(value):
    """把相对路径按仓库根目录解析；绝对路径仅用于调用方显式传入时兼容。"""
    p = Path(value).expanduser()
    return p if p.is_absolute() else (REPO_ROOT / p).resolve()

REQUIRED_DATASET_FILES = (
    "ground_truth.txt",
    "fusion_pose.txt",
    "visual_odometry.txt",
    "aligned_imu.txt",
    "dataset_metadata.txt",
)


# ---------------------------------------------------------------------------
# CARLA API 短生命周期子进程（--_helper）
# ---------------------------------------------------------------------------

def carla_helper_main(req):
    """在独立 Python 进程中调用 carla API，结果以 CARLA_RESULT: 前缀输出。"""
    try:
        import time as _time
        import carla
        host = req.get("host", "localhost")
        port = int(req.get("port", 2000))
        timeout = float(req.get("timeout", 10.0))
        c = carla.Client(host, port)
        c.set_timeout(timeout)
        cmd = req["cmd"]
        if cmd == "alive":
            world = c.get_world()
            out = {"ok": True, "current": world.get_map().name}
        elif cmd == "server_info":
            world = c.get_world()
            out = {
                "ok": True,
                "version": c.get_server_version(),
                "current": world.get_map().name,
                "maps": list(c.get_available_maps()),
            }
        elif cmd == "load_map":
            world = c.load_world(req["map"])
            actual = world.get_map().name
            spawn = len(world.get_map().get_spawn_points())
            # 等服务器真实跑完一帧再交给采集器，避免大图刚切完时首个控制命令 60s 超时
            warmup = float(req.get("warmup", 3.0))
            if warmup > 0:
                try:
                    world.wait_for_tick(15.0)
                except Exception:
                    pass
                _time.sleep(warmup)
            out = {"ok": True, "actual": actual, "spawn": spawn,
                   "base": actual.rstrip("/").split("/")[-1]}
        else:
            out = {"ok": False, "error": f"unknown helper cmd: {cmd}"}
    except Exception as e:
        out = {"ok": False, "error": f"{type(e).__name__}: {e}",
               "kind": "not_found" if "not found" in str(e).lower() else "error"}
    print("CARLA_RESULT:" + json.dumps(out, ensure_ascii=False), flush=True)
    return 0


# ---------------------------------------------------------------------------
# 参数与 Python 解释器自举
# ---------------------------------------------------------------------------

def choose_python(explicit=None):
    """选择装有 HUTB Python API 的解释器（优先 Python 3.12）。"""
    if explicit:
        return Path(explicit).expanduser().resolve()
    env_py = os.environ.get("HUTB_PYTHON")
    if env_py:
        return Path(env_py).expanduser().resolve()
    cur = Path(sys.executable).resolve()
    if sys.version_info[:2] == (3, 12):
        return cur
    # 通过 PATH 中的 py 启动器/命令查找 3.12，不写死任何本机绝对路径
    py_launcher = shutil.which("py")
    if py_launcher:
        try:
            out = subprocess.check_output(
                [py_launcher, "-3.12", "-c", "import sys; print(sys.executable)"],
                text=True, timeout=10).strip()
            if out:
                return Path(out).resolve()
        except Exception:
            pass
    for name in ("python3.12", "python312"):
        cand = shutil.which(name)
        if cand:
            return Path(cand).resolve()
    return cur


def build_parser():
    p = argparse.ArgumentParser(
        description="HUTB/CARLA 新仿真器全地图一键采集监督器",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--maps", default="town",
                   help="'town'=全部 Town* 地图；'all'=服务器列出的全部地图；或逗号分隔的地图名，如 Town02,Town03")
    p.add_argument("--max-frames", type=int, default=5000,
                   help="每张地图采集帧数（默认 5000；快速验证可设 40）")
    p.add_argument("--output-root", default=str(DEFAULT_OUTPUT_ROOT),
                   help="输出根目录，每张地图存到 <root>/<地图名>/")
    p.add_argument("--sim-dir", default=os.environ.get("HUTB_SIM_DIR", str(DEFAULT_SIM_DIR)),
                   help="HUTB 模拟器目录（含 CarlaUE4.exe，默认相对仓库根目录）")
    p.add_argument("--pyapi-dir", default=os.environ.get("HUTB_PYAPI_DIR", str(DEFAULT_PYAPI_DIR)),
                   help="HUTB Python API 目录（默认相对仓库根目录的 ../hutb_simulator/pyapi312）")
    p.add_argument("--python", default="",
                   help="运行采集器的 Python 解释器（默认自动找 Python 3.12）")
    p.add_argument("--host", default="localhost", help="CARLA 服务地址")
    p.add_argument("--port", type=int, default=2000, help="CARLA 服务端口")
    p.add_argument("--no-start-simulator", action="store_true",
                   help="不自动启动仿真器（要求仿真器已在运行）")
    p.add_argument("--keep-simulator", action="store_true",
                   help="脚本结束后保留仿真器（默认：由脚本启动的仿真器会在结束时关闭）")
    p.add_argument("--reuse-simulator", action="store_true",
                   help="不每张地图重启仿真器（更快，但当前 HUTB 连续切图后采集容易崩，不推荐）")
    p.add_argument("--offscreen", action="store_true",
                   help="以 -RenderOffScreen 模式启动仿真器（默认窗口模式）")
    p.add_argument("--map-load-timeout", type=int, default=240,
                   help="单张地图加载超时（秒）")
    p.add_argument("--timeout", type=int, default=0,
                   help="单张地图采集的绝对超时秒数（0=不设绝对超时，仅用 --stall-timeout）")
    p.add_argument("--stall-timeout", type=int, default=600,
                   help="连续多少秒采集帧数无增长则认为卡死并终止")
    p.add_argument("--control-timeout-limit", type=int, default=4,
                   help="采集日志中连续控制命令 60s 超时达到多少次后中止该次尝试")
    p.add_argument("--retries", type=int, default=2,
                   help="单张地图失败后最多重试次数（每次会重启仿真器换随机出生点）")
    p.add_argument("--startup-timeout", type=int, default=180,
                   help="仿真器启动等待超时（秒）")
    p.add_argument("--force", action="store_true",
                   help="忽略已完成数据集，强制重新采集（旧目录会移到 _backups/）")
    p.add_argument("--list-maps", action="store_true",
                   help="只打印仿真器返回的地图列表并退出")
    p.add_argument("--traffic-vehicles", type=int, default=0, help="背景车辆数")
    p.add_argument("--pedestrians", type=int, default=0, help="背景行人数")
    return p


def reexec_with_python(args):
    """纯标准库阶段：切到装有 carla API 的 Python 3.12 子进程。"""
    target = choose_python(args.python or None)
    try:
        cur = Path(sys.executable).resolve()
        same = cur == target
    except Exception:
        same = False
    if same:
        return
    if not target.exists():
        print(f"[WARN] 指定的 Python 不存在: {target}，继续使用当前解释器 {sys.executable}")
        return
    env = os.environ.copy()
    env["HUTB_RUNNER_REEXEC"] = "1"
    cmd = [str(target), "-u", str(Path(__file__).resolve())] + sys.argv[1:]
    print("[INFO] 切换到 Python 3.12 解释器重新运行...")
    raise SystemExit(subprocess.call(cmd, env=env))


# ---------------------------------------------------------------------------
# 通用小工具
# ---------------------------------------------------------------------------

def now_str():
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def count_png(directory):
    """只统计 0001.png 这类采集帧图像，不统计 trajectory_comparison.png。"""
    try:
        with os.scandir(directory) as it:
            return sum(1 for e in it
                       if e.is_file() and e.name.lower().endswith(".png")
                       and e.name[:-4].isdigit())
    except OSError:
        return 0


def count_lines(path):
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            return sum(1 for _ in f)
    except OSError:
        return 0


def read_metadata(path):
    meta = {}
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                if "=" in line:
                    k, v = line.strip().split("=", 1)
                    meta[k.strip()] = v.strip()
    except OSError:
        pass
    return meta


def kill_process_tree(pid):
    try:
        subprocess.run(["taskkill", "/PID", str(pid), "/T", "/F"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                       timeout=15)
    except Exception:
        try:
            os.kill(pid, 9)
        except Exception:
            pass


def dataset_complete(out_dir, expected_frames):
    """判断输出目录是否是完整的数据集（用于断点续跑）。"""
    d = Path(out_dir)
    if not d.is_dir():
        return False, "目录不存在"
    for name in REQUIRED_DATASET_FILES:
        p = d / name
        if not p.exists() or p.stat().st_size == 0:
            return False, f"缺少/空文件 {name}"
    meta = read_metadata(d / "dataset_metadata.txt")
    try:
        total = int(meta.get("total_images", "0"))
    except ValueError:
        total = 0
    if total < expected_frames:
        return False, f"元数据总帧数 {total} < {expected_frames}"
    png = count_png(d)
    if png < expected_frames:
        return False, f"PNG 数 {png} < {expected_frames}"
    gt_lines = count_lines(d / "ground_truth.txt")
    if gt_lines < expected_frames + 1:
        return False, f"ground_truth 行数 {gt_lines} < {expected_frames + 1}"
    return True, f"完整 ({total} 帧)"


def trajectory_metrics(out_dir):
    """读 ground_truth/fusion_pose/visual_odometry，计算平面误差。"""
    d = Path(out_dir)
    result = {
        "rmse_xy_m": None,
        "end_error_xy_m": None,
        "vo_end_error_xy_m": None,
        "gt_path_len_m": None,
        "frames": 0,
    }
    try:
        with open(d / "ground_truth.txt", "r", encoding="utf-8", errors="ignore") as f:
            gt = list(csv.DictReader(f))
        with open(d / "fusion_pose.txt", "r", encoding="utf-8", errors="ignore") as f:
            fu = list(csv.DictReader(f))
        result["frames"] = len(gt)
        if not gt or not fu:
            return result
        n = min(len(gt), len(fu))
        se = 0.0
        end_err = 0.0
        path_len = 0.0
        prev = None
        for i in range(n):
            gx = float(gt[i]["pos_x"]); gy = float(gt[i]["pos_y"])
            fx = float(fu[i]["pos_x"]); fy = float(fu[i]["pos_y"])
            dx, dy = fx - gx, fy - gy
            se += dx * dx + dy * dy
            end_err = math.hypot(dx, dy)
            if prev is not None:
                path_len += math.hypot(gx - prev[0], gy - prev[1])
            prev = (gx, gy)
        result["rmse_xy_m"] = round(math.sqrt(se / n), 3)
        result["end_error_xy_m"] = round(end_err, 3)
        result["gt_path_len_m"] = round(path_len, 2)
        vo_path = d / "visual_odometry.txt"
        if vo_path.exists() and vo_path.stat().st_size > 0:
            with open(vo_path, "r", encoding="utf-8", errors="ignore") as f:
                vo = list(csv.DictReader(f))
            if vo:
                k = min(len(gt), len(vo))
                gx = float(gt[k - 1]["pos_x"]); gy = float(gt[k - 1]["pos_y"])
                vx = float(vo[k - 1]["vo_x"]); vy = float(vo[k - 1]["vo_y"])
                result["vo_end_error_xy_m"] = round(math.hypot(vx - gx, vy - gy), 3)
    except Exception as e:
        print(f"[WARN] 轨迹指标计算失败: {e}")
    return result


def summarize_log(log_path):
    """从采集日志提取碰撞/卡住恢复/EKF 更新次数。"""
    info = {"collisions": 0, "stuck_recovery": 0, "aborted": False,
            "ekf_updates": 0, "control_timeouts": 0}
    try:
        with open(log_path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                if line.startswith("[COLLISION]"):
                    info["collisions"] += 1
                elif line.startswith("[STUCK RECOVERY]"):
                    info["stuck_recovery"] += 1
                elif line.startswith("[EKF UPDATE]"):
                    info["ekf_updates"] += 1
                elif "控制命令执行失败" in line:
                    info["control_timeouts"] += 1
                elif "放弃运行" in line or "[FATAL]" in line:
                    info["aborted"] = True
    except OSError:
        pass
    return info


def tail_count(path, marker, tail_bytes=16384):
    """统计日志尾部 marker 出现次数（用于发现连续控制命令超时）。"""
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - tail_bytes))
            data = f.read().decode("utf-8", errors="ignore")
        return data.count(marker)
    except OSError:
        return 0


def evaluate_dataset(out_dir, log_path, expected_frames):
    """完整性 + 运动质量检查：防止把静止/补帧数据误判为成功。"""
    ok, reason = dataset_complete(out_dir, expected_frames)
    if not ok:
        return False, reason, trajectory_metrics(out_dir), summarize_log(log_path)
    metrics = trajectory_metrics(out_dir)
    loginfo = summarize_log(log_path) if Path(log_path).exists() else {
        "collisions": 0, "stuck_recovery": 0, "aborted": False,
        "ekf_updates": 0, "control_timeouts": 0}
    path_len = metrics.get("gt_path_len_m")
    if path_len is None or path_len < 0.5:
        return False, f"轨迹无位移 (gt_path_len={path_len} m)", metrics, loginfo
    if Path(log_path).exists() and loginfo.get("ekf_updates", 0) == 0:
        return False, "无 EKF 视觉更新 (采集未真正推进)", metrics, loginfo
    return True, reason, metrics, loginfo


# ---------------------------------------------------------------------------
# 仿真器管理
# ---------------------------------------------------------------------------

class Simulator:
    def __init__(self, args, sim_dir, pyapi_dir):
        self.args = args
        self.sim_dir = Path(sim_dir)
        self.pyapi_dir = Path(pyapi_dir)
        self.exe = self.sim_dir / "CarlaUE4.exe"
        self.started_by_us = False
        self.launcher = None

    def _helper_env(self):
        env = os.environ.copy()
        py_paths = [str(self.pyapi_dir), str(self.sim_dir / "PythonAPI" / "carla")]
        if env.get("PYTHONPATH"):
            py_paths.append(env["PYTHONPATH"])
        env["PYTHONPATH"] = os.pathsep.join(py_paths)
        env["CARLA_ROOT"] = str(self.sim_dir)
        env["PYTHONIOENCODING"] = "utf-8"
        env["PYTHONUTF8"] = "1"
        return env

    def _call_helper(self, req, timeout):
        """在子进程中执行 carla API 调用，返回结果 dict；超时/崩溃返回 None。"""
        full_req = dict(req)
        full_req.setdefault("host", self.args.host)
        full_req.setdefault("port", self.args.port)
        cmd = [sys.executable, "-u", str(Path(__file__).resolve()),
               "--_helper", json.dumps(full_req, ensure_ascii=False)]
        try:
            proc = subprocess.run(cmd, env=self._helper_env(), cwd=str(SCRIPT_DIR),
                                  capture_output=True, text=True, encoding="utf-8",
                                  errors="replace", timeout=timeout)
        except subprocess.TimeoutExpired:
            print(f"[SIM] carla helper 超时（{timeout}s）")
            return None
        except Exception as e:
            print(f"[SIM] carla helper 启动失败: {e}")
            return None
        for line in reversed((proc.stdout or "").splitlines()):
            if line.startswith("CARLA_RESULT:"):
                try:
                    return json.loads(line[len("CARLA_RESULT:"):])
                except json.JSONDecodeError:
                    pass
        tail = ((proc.stderr or "") + "\n" + (proc.stdout or "")).strip()[-400:]
        print(f"[SIM] carla helper 异常退出 rc={proc.returncode}: {tail}")
        return None

    def port_open(self):
        try:
            with socket.create_connection((self.args.host, self.args.port), timeout=1.5):
                return True
        except OSError:
            return False

    def is_alive(self):
        if not self.port_open():
            return False
        res = self._call_helper({"cmd": "alive", "timeout": 3.0}, timeout=10)
        return bool(res and res.get("ok"))

    def server_info(self):
        res = self._call_helper({"cmd": "server_info", "timeout": 15.0}, timeout=25)
        if not res or not res.get("ok"):
            raise RuntimeError(f"无法连接仿真器或读取地图列表: {res}")
        return res

    def stop(self):
        """关闭本机 CarlaUE4 进程（仅 Windows 本机使用）。"""
        for image in ("CarlaUE4-Win64-Shipping.exe", "CarlaUE4.exe"):
            try:
                subprocess.run(["taskkill", "/F", "/T", "/IM", image],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               timeout=20)
            except Exception:
                pass
        deadline = time.time() + 20
        while time.time() < deadline and self.port_open():
            time.sleep(1)
        self.started_by_us = False

    def start(self):
        if not self.exe.exists():
            raise FileNotFoundError(f"未找到模拟器可执行文件: {self.exe}")
        if self.is_alive():
            return
        if self.port_open():
            print("[WARN] 端口已监听但 API 无响应，先清理旧模拟器进程...")
            self.stop()
        if self.args.offscreen:
            cmd = [str(self.exe), "-RenderOffScreen", "-quality-level=Low"]
        else:
            cmd = [str(self.exe), "-windowed", "-ResX=1280", "-ResY=720"]
        print(f"[SIM] 启动 HUTB 模拟器: {self.exe}")
        self.launcher = subprocess.Popen(cmd, cwd=str(self.sim_dir),
                                         stdout=subprocess.DEVNULL,
                                         stderr=subprocess.DEVNULL)
        self.started_by_us = True
        t0 = time.time()
        deadline = t0 + self.args.startup_timeout
        last_msg = 0.0
        while time.time() < deadline:
            if self.is_alive():
                print(f"[SIM] 模拟器就绪，用时 {time.time() - t0:.1f}s")
                return
            if time.time() - last_msg >= 10:
                print(f"[SIM] 等待模拟器启动... {time.time() - t0:.0f}s")
                last_msg = time.time()
            time.sleep(2)
        raise TimeoutError(f"模拟器在 {self.args.startup_timeout}s 内未就绪: {self.exe}")

    def ensure_alive(self):
        if self.is_alive():
            return
        print("[SIM] 检测到模拟器无响应，正在重启...")
        self.stop()
        self.start()

    def restart(self):
        print("[SIM] 重启 HUTB 模拟器...")
        self.stop()
        self.start()

    def load_map(self, map_name, timeout):
        res = self._call_helper({"cmd": "load_map", "map": map_name, "timeout": float(timeout)},
                                timeout=timeout + 20)
        if res is None:
            raise TimeoutError(f"地图加载 helper 超时（{timeout}s）")
        if not res.get("ok"):
            err = res.get("error", "unknown error")
            if res.get("kind") == "not_found" or "not found" in err.lower():
                raise RuntimeError(f"Map '{map_name}' not found")
            raise RuntimeError(err)
        if res.get("base") != map_name:
            raise RuntimeError(f"加载结果不匹配: 期望 {map_name}, 实际 {res.get('actual')}")
        return res["actual"], int(res.get("spawn", 0))


# ---------------------------------------------------------------------------
# 采集主流程
# ---------------------------------------------------------------------------

def select_maps(all_maps, spec):
    spec = (spec or "town").strip()
    low = spec.lower()
    if low in ("town", "default", "towns"):
        selected = [m for m in all_maps if m.lower().startswith("town")]
    elif low in ("all", "*"):
        selected = list(all_maps)
    else:
        selected = [x.strip() for x in spec.split(",") if x.strip()]
        missing = [m for m in selected if all_maps and m not in all_maps]
        if missing:
            print(f"[WARN] 以下地图不在服务器返回列表中（仍会尝试）: {', '.join(missing)}")
    seen = set()
    out = []
    for m in selected:
        if m not in seen:
            seen.add(m)
            out.append(m)
    return out


def ground_truth_path_length(out_dir):
    """读已写出的 ground_truth.txt，返回当前累计平面轨迹长度（米）。读不到返回 0。"""
    p = Path(out_dir) / "ground_truth.txt"
    if not p.exists():
        return 0.0
    pts = []
    try:
        with open(p, "r", encoding="utf-8", errors="ignore", newline="") as f:
            reader = csv.DictReader(f)
            for r in reader:
                try:
                    pts.append((float(r.get("pos_x", "")), float(r.get("pos_y", ""))))
                except (TypeError, ValueError):
                    continue
    except OSError:
        return 0.0
    if len(pts) < 2:
        return 0.0
    return sum(math.hypot(x1 - x0, y1 - y0)
               for (x0, y0), (x1, y1) in zip(pts, pts[1:]))


def backup_existing(out_dir, backups_root, map_name):
    """把未完成/需强制重跑的旧目录移到备份区，避免数据丢失。"""
    d = Path(out_dir)
    if not d.exists():
        return
    backups_root = Path(backups_root)
    backups_root.mkdir(parents=True, exist_ok=True)
    dest = backups_root / f"{map_name}_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    shutil.move(str(d), str(dest))
    print(f"[INFO] 旧目录已备份到: {dest}")


def write_summary(output_root, summary):
    root = Path(output_root)
    root.mkdir(parents=True, exist_ok=True)
    summary["updated_at"] = now_str()
    with open(root / "run_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    with open(root / "summary.csv", "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["map", "status", "frames", "duration_s", "rmse_xy_m",
                    "end_error_xy_m", "vo_end_error_xy_m", "note"])
        for r in summary.get("maps", []):
            w.writerow([r.get("map", ""), r.get("status", ""), r.get("frames", ""),
                        r.get("duration_s", ""), r.get("rmse_xy_m", ""),
                        r.get("end_error_xy_m", ""), r.get("vo_end_error_xy_m", ""),
                        r.get("note", "")])


def print_summary_table(rows):
    print("\n" + "=" * 88)
    print(f"{'地图':<14} {'状态':<10} {'帧数':>6} {'耗时':>8} {'RMSE(m)':>9} {'终点误差(m)':>12}  备注")
    print("-" * 88)
    for r in rows:
        dur = r.get("duration_s", 0) or 0
        rmse = "-" if r.get("rmse_xy_m") is None else f"{r['rmse_xy_m']:.2f}"
        end = "-" if r.get("end_error_xy_m") is None else f"{r['end_error_xy_m']:.2f}"
        note = (r.get("note") or "")[:40]
        print(f"{r.get('map', ''):<14} {r.get('status', ''):<10} "
              f"{int(r.get('frames', 0) or 0):>6} {dur:>7.1f}s {rmse:>9} {end:>12}  {note}")
    print("=" * 88)


def main():
    # 隐藏子进程入口：执行 carla API 调用
    if len(sys.argv) >= 3 and sys.argv[1] == "--_helper":
        try:
            req = json.loads(sys.argv[2])
        except Exception as e:
            print("CARLA_RESULT:" + json.dumps({"ok": False, "error": f"bad helper req: {e}"}))
            return 0
        return carla_helper_main(req)

    parser = build_parser()
    args = parser.parse_args()
    reexec_with_python(args)

    if args.max_frames <= 0:
        parser.error("--max-frames 必须为正整数")

    sim_dir = resolve_repo_path(args.sim_dir)
    if not (sim_dir / "CarlaUE4.exe").exists():
        alt = sim_dir / "hutb"
        if (alt / "CarlaUE4.exe").exists():
            sim_dir = alt
    pyapi_dir = resolve_repo_path(args.pyapi_dir) if args.pyapi_dir else (
        sim_dir.parent / f"pyapi{sys.version_info.major}{sys.version_info.minor}")
    if not pyapi_dir.exists():
        for cand in (sim_dir.parent / "pyapi312", sim_dir.parent / "pyapi"):
            if cand.exists():
                pyapi_dir = cand
                break

    output_root = resolve_repo_path(args.output_root)
    collector = SCRIPT_DIR / COLLECTOR_REL
    if not collector.exists():
        raise FileNotFoundError(f"未找到采集脚本: {collector}")
    logs_dir = output_root / "logs"
    backups_dir = output_root / "_backups"
    logs_dir.mkdir(parents=True, exist_ok=True)

    sim = Simulator(args, sim_dir, pyapi_dir)
    try:
        sim_rel = os.path.relpath(sim_dir, REPO_ROOT)
        out_rel = os.path.relpath(output_root, REPO_ROOT)
    except ValueError:
        sim_rel, out_rel = str(sim_dir), str(output_root)
    summary = {
        "started_at": now_str(),
        "sim_dir": sim_rel,
        "output_root": out_rel,
        "max_frames": args.max_frames,
        "python": f"{sys.version_info.major}.{sys.version_info.minor}.{sys.version_info.micro}",
        "maps": [],
    }
    failed = 0
    try:
        # 1) 仿真器
        if args.no_start_simulator:
            if not sim.is_alive():
                raise RuntimeError(f"仿真器未运行（{args.host}:{args.port}），且指定了 --no-start-simulator")
        elif args.reuse_simulator:
            sim.start()
        else:
            # 默认每张地图都在全新仿真器进程里跑（HUTB 同一进程连续 load_world 后
            # 采集器容易在 spawn sensor 阶段卡死/崩溃，实测 Town02 -> Town03 必挂）。
            if sim.is_alive():
                print("[SIM] 检测到已有模拟器；为保证首张地图也在全新进程中运行，先重启...")
                sim.restart()
            else:
                sim.start()

        # 2) 地图列表
        info = sim.server_info()
        all_maps = list(info.get("maps", []))
        print(f"[INFO] 仿真器版本: {info.get('version')}")
        print(f"[INFO] 当前地图: {info.get('current')}")
        print(f"[INFO] 服务器返回 {len(all_maps)} 张地图: {', '.join(all_maps)}")
        if args.list_maps:
            return 0
        selected = select_maps(all_maps, args.maps)
        if not selected:
            print("[ERROR] 没有匹配到要运行的地图")
            return 1
        print(f"[INFO] 本次计划采集 {len(selected)} 张地图: {', '.join(selected)}")
        print(f"[INFO] 每张地图 {args.max_frames} 帧，输出根目录: {output_root}")

        # 3) 逐图采集
        def run_one_attempt(map_name, attempt_hint, idx):
            """执行一次地图采集；返回 (row, 是否值得重试)。"""
            suffix = f"_try{attempt_hint}" if attempt_hint else ""
            out_dir = output_root / map_name
            # 主日志名固定为 <map>.log（最终成功那次的日志），历史重试日志留档为 _tryN.log
            log_path = logs_dir / f"{map_name}.log"
            if attempt_hint:
                prev_main = logs_dir / f"{map_name}.log"
                prev_archive = logs_dir / f"{map_name}_try{attempt_hint - 1}.log"
                if prev_main.exists():
                    try:
                        if prev_archive.exists():
                            prev_archive.unlink()
                        prev_main.replace(prev_archive)
                    except OSError:
                        pass
            row = {
                "map": map_name, "status": "FAIL", "frames": 0, "duration_s": 0.0,
                "rmse_xy_m": None, "end_error_xy_m": None,
                "vo_end_error_xy_m": None, "note": "",
            }

            # 默认每张地图前重启仿真器；--reuse-simulator 时只保证它还活着；重试时强制换新进程
            if attempt_hint:
                if args.no_start_simulator:
                    sim.ensure_alive()
                else:
                    sim.restart()
            elif idx > 1:
                if args.no_start_simulator or args.reuse_simulator:
                    sim.ensure_alive()
                else:
                    sim.restart()

            # 地图加载（短生命周期 helper；失败/崩溃后继续下一张或重试）
            try:
                sim.ensure_alive()
                t0 = time.time()
                actual, spawn = sim.load_map(map_name, args.map_load_timeout)
                load_s = time.time() - t0
                print(f"[MAP] 加载成功: {actual} (spawn={spawn}, {load_s:.1f}s)")
            except Exception as e:
                msg = str(e)
                row["note"] = f"地图加载失败: {msg}"
                if "not found" in msg.lower():
                    row["status"] = "SKIP_UNSUPPORTED"
                    print(f"[SKIP] {map_name} 不是可加载的行驶地图: {msg}")
                    return row, False
                row["status"] = "FAIL"
                print(f"[FAIL] {map_name} 地图加载失败: {msg}")
                return row, True

            # 备份旧目录（未完成、--force 或上次失败残留）
            if out_dir.exists():
                try:
                    backup_existing(out_dir, backups_dir, f"{map_name}{suffix}")
                except Exception as e:
                    print(f"[WARN] 备份旧目录失败: {e}")

            # 启动采集子进程
            env = os.environ.copy()
            env["CARLA_ROOT"] = str(sim_dir)
            py_paths = [str(pyapi_dir), str(sim_dir / "PythonAPI" / "carla")]
            if env.get("PYTHONPATH"):
                py_paths.append(env["PYTHONPATH"])
            env["PYTHONPATH"] = os.pathsep.join(py_paths)
            env["PYTHONIOENCODING"] = "utf-8"
            env["PYTHONUTF8"] = "1"

            cmd = [
                sys.executable, "-u", str(collector),
                "--headless",
                "--map", map_name,
                "--host", args.host,
                "--port", str(args.port),
                "--max-frames", str(args.max_frames),
                "--output-dir", str(out_dir),
                "--traffic-vehicles", str(args.traffic_vehicles),
                "--pedestrians", str(args.pedestrians),
            ]
            print(f"[RUN] 采集命令: {' '.join(cmd)}")
            t0 = time.time()
            rc = None
            timed_out = False
            abort_reason = ""
            last_png_seen = 0
            last_png_change = t0
            with open(log_path, "w", encoding="utf-8", errors="replace") as logf:
                logf.write(f"# map={map_name} max_frames={args.max_frames} started={now_str()}\n")
                logf.write(f"# cmd={' '.join(cmd)}\n\n")
                logf.flush()
                proc = subprocess.Popen(cmd, cwd=str(collector.parent),
                                        stdout=logf, stderr=subprocess.STDOUT, env=env)
                last_report = time.time()
                while proc.poll() is None:
                    time.sleep(2)
                    elapsed = time.time() - t0
                    if args.timeout > 0 and elapsed > args.timeout:
                        timed_out = True
                        abort_reason = f"超过绝对超时 {args.timeout}s"
                        print(f"[TIMEOUT] {map_name} {abort_reason}，终止进程")
                        kill_process_tree(proc.pid)
                        try:
                            proc.wait(timeout=10)
                        except Exception:
                            pass
                        break
                    # 控制命令反复 60s 超时说明驱动没跑起来：
                    # 出现 2 次且轨迹仍为 0 立即止损重试；即使有位移，超过上限也中止
                    if elapsed > 30 and args.control_timeout_limit > 0:
                        warn_count = tail_count(log_path, "控制命令执行失败")
                        if warn_count >= 2:
                            moved = ground_truth_path_length(out_dir)
                            if moved < 0.1 or warn_count >= args.control_timeout_limit:
                                abort_reason = f"控制命令持续超时，车辆未移动(轨迹{moved:.2f}m)"
                                print(f"[FAIL] {map_name} {abort_reason}，终止采集进程")
                                kill_process_tree(proc.pid)
                                try:
                                    proc.wait(timeout=10)
                                except Exception:
                                    pass
                                break
                    done = count_png(out_dir)
                    if done != last_png_seen:
                        last_png_seen = done
                        last_png_change = time.time()
                    elif args.stall_timeout > 0 and time.time() - last_png_change > args.stall_timeout:
                        timed_out = True
                        abort_reason = f"连续 {args.stall_timeout}s 无新帧"
                        print(f"[TIMEOUT] {map_name} {abort_reason}，终止进程")
                        kill_process_tree(proc.pid)
                        try:
                            proc.wait(timeout=10)
                        except Exception:
                            pass
                        break
                    if time.time() - last_report >= 30:
                        print(f"[{map_name}] 采集进度 {done}/{args.max_frames} 帧 "
                              f"({done / args.max_frames * 100:.1f}%), 已用 {elapsed:.0f}s")
                        last_report = time.time()
                if not timed_out and not abort_reason:
                    rc = proc.wait()
            duration = time.time() - t0
            row["duration_s"] = round(duration, 1)
            row["frames"] = count_png(out_dir)
            row["note"] = f"log={log_path.name}"

            if abort_reason:
                row["status"] = "FAIL"
                row["note"] = f"{abort_reason}; log={log_path.name}"
                print(f"[FAIL] {map_name} {abort_reason} ({duration:.1f}s)")
                return row, True
            if rc != 0:
                row["status"] = "FAIL"
                row["note"] = f"采集脚本退出码 {rc}; log={log_path.name}"
                print(f"[FAIL] {map_name} 采集脚本退出码 {rc}（{duration:.1f}s），日志末尾：")
                try:
                    with open(log_path, "r", encoding="utf-8", errors="ignore") as f:
                        for line in f.readlines()[-15:]:
                            print("   " + line.rstrip())
                except OSError:
                    pass
                return row, True

            ok, reason, metrics, loginfo = evaluate_dataset(out_dir, log_path, args.max_frames)
            row.update({k: metrics.get(k) for k in ("rmse_xy_m", "end_error_xy_m", "vo_end_error_xy_m")})
            if ok:
                row["status"] = "OK"
                row["note"] = f"{reason}; 碰撞{loginfo['collisions']} 卡住恢复{loginfo['stuck_recovery']}"
                print(f"[OK] {map_name} 采集完成: {row['frames']} 帧, 用时 {duration:.1f}s, "
                      f"RMSE={row['rmse_xy_m']}m, 终点误差={row['end_error_xy_m']}m")
                return row, False
            row["status"] = "FAIL"
            row["note"] = f"采集结果无效: {reason}; log={log_path.name}"
            print(f"[FAIL] {map_name} 采集结果无效: {reason}")
            return row, True

        for idx, map_name in enumerate(selected, 1):
            print(f"\n{'=' * 72}\n[{idx}/{len(selected)}] 地图: {map_name}  ({now_str()})\n{'=' * 72}")
            out_dir = output_root / map_name
            log_path = logs_dir / f"{map_name}.log"

            # 已完成检查（断点续跑）
            if not args.force:
                ok, reason = dataset_complete(out_dir, args.max_frames)
                if ok:
                    q_ok, q_reason, metrics, _linfo = evaluate_dataset(out_dir, log_path, args.max_frames)
                    ok, reason = q_ok, q_reason
                if ok:
                    row = {
                        "map": map_name, "status": "SKIP_DONE", "frames": 0, "duration_s": 0.0,
                        "rmse_xy_m": None, "end_error_xy_m": None,
                        "vo_end_error_xy_m": None, "note": reason,
                    }
                    row.update({k: metrics.get(k) for k in ("frames", "rmse_xy_m", "end_error_xy_m", "vo_end_error_xy_m")})
                    print(f"[SKIP] {map_name} 已完成，跳过（{reason}）")
                    summary["maps"].append(row)
                    write_summary(output_root, summary)
                    print_summary_table(summary["maps"])
                    continue
                elif out_dir.exists():
                    print(f"[INFO] 发现未完成目录（{reason}），将重新采集并备份旧目录")

            max_attempts = max(0, args.retries) + 1
            row = None
            for attempt in range(1, max_attempts + 1):
                if attempt > 1:
                    print(f"[RETRY] {map_name} 第 {attempt - 1} 次失败，进行第 {attempt}/{max_attempts} 次尝试...")
                row, retryable = run_one_attempt(
                    map_name, "" if attempt == 1 else attempt, idx)
                if row["status"] in ("OK", "SKIP_UNSUPPORTED") or not retryable:
                    break
                if attempt < max_attempts:
                    time.sleep(1)
            if attempt > 1 and row["status"] == "OK":
                row["note"] += f"; 第{attempt}次尝试成功"
            elif row["status"] == "FAIL" and attempt > 1:
                row["note"] += f"; 已重试{attempt - 1}次"

            if row["status"] == "FAIL":
                failed += 1
            summary["maps"].append(row)
            write_summary(output_root, summary)
            print_summary_table(summary["maps"])

        # 4) 总结
        summary["finished_at"] = now_str()
        summary["failed"] = failed
        write_summary(output_root, summary)
        print(f"\n全部完成：成功 {sum(1 for r in summary['maps'] if r['status'] == 'OK')} 张，"
              f"跳过已完成 {sum(1 for r in summary['maps'] if r['status'] == 'SKIP_DONE')} 张，"
              f"失败 {failed} 张。")
        print(f"汇总文件: {output_root / 'run_summary.json'}")
        print(f"         {output_root / 'summary.csv'}")
        print(f"日志目录: {logs_dir}")
        return 0 if failed == 0 else 1
    except KeyboardInterrupt:
        print("\n[INTERRUPT] 用户中断")
        summary["finished_at"] = now_str()
        summary["failed"] = failed
        write_summary(output_root, summary)
        return 130
    except Exception as e:
        print(f"[FATAL] {type(e).__name__}: {e}")
        traceback.print_exc()
        summary["finished_at"] = now_str()
        summary["failed"] = failed + 1
        write_summary(output_root, summary)
        return 1
    finally:
        if sim.started_by_us and not args.keep_simulator:
            print("[SIM] 关闭由本脚本启动的 HUTB 模拟器（--keep-simulator 可保留）")
            sim.stop()


if __name__ == "__main__":
    sys.exit(main())