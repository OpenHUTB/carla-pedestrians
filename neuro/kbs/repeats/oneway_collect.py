#!/usr/bin/env python3
"""Town01 同路线「单向」对照采集 —— 与折返实验同起点、同路段、同速度指令，
但关闭 bidir 折返：车辆沿同一方向一直开，不换道、不回访。

用途：把「闭环收益」与「折返机动本身」解耦。若 NLM 的优势只在折返后出现、
单向段上与 EKF 同量级，则说明收益来自重访检测而非轨迹形状。

口径与 turn_collect.py 完全一致：空城（traffic=0/pedestrians=0）、
12 km/h 速度指令、20 Hz、640x480。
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
    ap.add_argument('--frames', type=int, default=6000)
    ap.add_argument('--traffic', type=int, default=0)
    ap.add_argument('--pedestrians', type=int, default=0)
    ap.add_argument('--seed', type=int, default=4101)
    a = ap.parse_args()

    os.environ.setdefault('CARLA_ROOT', r'D:\carla')
    if COLLECT_DIR not in sys.path:
        sys.path.insert(0, COLLECT_DIR)

    import numpy as np
    random.seed(a.seed)
    np.random.seed(a.seed)

    src = os.path.join(COLLECT_DIR, 'IMU_Vision_Fusion_EKF.py')
    spec = importlib.util.spec_from_file_location('imu_ekf_collect_oneway', src)
    m = importlib.util.module_from_spec(spec)
    sys.modules['imu_ekf_collect_oneway'] = m
    spec.loader.exec_module(m)

    m.TARGET_MAP = a.map
    m.OUTPUT_DIR = a.out
    m.TURNAROUND_ACTIVE = False
    m.TURNAROUND_BIDIR_START = (a.start_x, a.start_y)
    m.TRAFFIC_VEHICLES = a.traffic
    m.TRAFFIC_PEDESTRIANS = a.pedestrians
    m.MAX_SAVE_IMG = a.frames

    print(f'[ONEWAY] tag={a.tag} map={a.map} start=({a.start_x},{a.start_y}) '
          f'frames={a.frames} traffic={a.traffic}/{a.pedestrians} '
          f'seed={a.seed} out_dir={a.out}', flush=True)

    t0 = time.time()
    m.main(headless=True, host='localhost', port=2000)
    dt = time.time() - t0

    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'repeat_control.txt'), 'w', encoding='utf-8') as f:
        f.write('field,value\n')
        f.write(f'tag,{a.tag}\n')
        f.write('mode,oneway_control\n')
        f.write(f'map,{a.map}\n')
        f.write(f'start_x,{a.start_x}\n')
        f.write(f'start_y,{a.start_y}\n')
        f.write(f'frames_cap,{a.frames}\n')
        f.write(f'traffic_vehicles,{a.traffic}\n')
        f.write(f'pedestrians,{a.pedestrians}\n')
        f.write(f'random_seed,{a.seed}\n')
        f.write('carla_version,0.9.16\n')
        f.write(f'collect_script,{src}\n')
        f.write(f'wall_seconds,{dt:.1f}\n')
    print(f'[ONEWAY] done in {dt:.1f}s -> {a.out}', flush=True)


if __name__ == '__main__':
    main()
