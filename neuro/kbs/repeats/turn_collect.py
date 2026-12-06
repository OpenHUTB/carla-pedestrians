#!/usr/bin/env python3
"""Town01 双向折返（真重访）采集包装器 —— 外部注入，不改仓库。

复用仓库采集器 IMU_Vision_Fusion_EKF.py 的 bidir 折返模式：
  定点投放到 --start-x/--start-y 所在双向路段 → 沿路直行 out_dist →
  flip 到对向车道 → 原路返回起点（横向偏移≈车道宽 = 真重访）→ 循环往返，
  直到 TURNAROUND_MAX_FRAMES 帧。

与论文 closed-loop 基准同口径：空城（traffic=0/pedestrians=0）、
12 km/h 速度指令（采集器常量）、20 Hz、640x480。
"""
import argparse
import importlib.util
import os
import random
import sys
import time

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
COLLECT_DIR = os.environ.get('NLM_COLLECT_DIR', os.path.join(_REPO, 'neuro', '00_collect_data'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--map', default='Town01')
    ap.add_argument('--start-x', type=float, default=167.2)
    ap.add_argument('--start-y', type=float, default=59.5)
    ap.add_argument('--out-dist', type=float, default=100.0)
    ap.add_argument('--frames', type=int, default=10000)
    ap.add_argument('--traffic', type=int, default=0)
    ap.add_argument('--pedestrians', type=int, default=0)
    ap.add_argument('--seed', type=int, default=3001)
    a = ap.parse_args()

    os.environ.setdefault('CARLA_ROOT', r'D:\carla')
    if COLLECT_DIR not in sys.path:
        sys.path.insert(0, COLLECT_DIR)

    import numpy as np
    random.seed(a.seed)
    np.random.seed(a.seed)

    src = os.path.join(COLLECT_DIR, 'IMU_Vision_Fusion_EKF.py')
    spec = importlib.util.spec_from_file_location('imu_ekf_collect_turn', src)
    m = importlib.util.module_from_spec(spec)
    sys.modules['imu_ekf_collect_turn'] = m
    spec.loader.exec_module(m)

    m.TARGET_MAP = a.map
    m.OUTPUT_DIR = a.out
    m.TURNAROUND_ACTIVE = True
    m.TURNAROUND_BIDIR_START = (a.start_x, a.start_y)
    m.TURNAROUND_OUT_DIST = a.out_dist
    m.TURNAROUND_MAX_FRAMES = a.frames
    m.TRAFFIC_VEHICLES = a.traffic
    m.TRAFFIC_PEDESTRIANS = a.pedestrians
    m.MAX_SAVE_IMG = a.frames

    print(f'[TURN] tag={a.tag} map={a.map} start=({a.start_x},{a.start_y}) '
          f'out={a.out_dist} frames={a.frames} traffic={a.traffic}/{a.pedestrians} '
          f'seed={a.seed} out_dir={a.out}', flush=True)

    t0 = time.time()
    m.main(headless=True, host='localhost', port=2000)
    dt = time.time() - t0

    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'repeat_control.txt'), 'w', encoding='utf-8') as f:
        f.write('field,value\n')
        f.write(f'tag,{a.tag}\n')
        f.write(f'mode,bidir_turnaround\n')
        f.write(f'map,{a.map}\n')
        f.write(f'start_x,{a.start_x}\n')
        f.write(f'start_y,{a.start_y}\n')
        f.write(f'out_dist_m,{a.out_dist}\n')
        f.write(f'frames_cap,{a.frames}\n')
        f.write(f'traffic_vehicles,{a.traffic}\n')
        f.write(f'pedestrians,{a.pedestrians}\n')
        f.write(f'random_seed,{a.seed}\n')
        f.write('carla_version,0.9.16\n')
        f.write(f'collect_script,{src}\n')
        f.write(f'wall_seconds,{dt:.1f}\n')
    print(f'[TURN] done in {dt:.1f}s -> {a.out}', flush=True)


if __name__ == '__main__':
    main()
