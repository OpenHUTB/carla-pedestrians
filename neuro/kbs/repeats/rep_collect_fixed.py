#!/usr/bin/env python3
"""固定起点的重复采集（CARLA 0.9.16）。

与 rep_collect.py 的唯一差别：ego 不在随机 spawn_points 里挑，而是固定在
--spawn-x/--spawn-y/--spawn-yaw 给定的位姿上（默认取论文 Town05 原始序列的
首个 GT 位姿）。random.seed 仍然生效，因此背景车流/行人的布点每次都不同——
这正是「同路线 + 不同环境扰动」的重复实验设计。
"""
import argparse
import importlib.util
import math
import os
import random
import sys
import time

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
COLLECT_DIR = os.environ.get('NLM_COLLECT_DIR', os.path.join(_REPO, 'neuro', '00_collect_data'))

PAPER_X, PAPER_Y, PAPER_Z = -158.21, 2.93, 0.03
PAPER_YAW_RAD = -0.0024


def make_fixed_spawn(mod, x, y, z, yaw_rad, lift):
    import carla

    def fixed_spawn(world, bp_lib, max_attempts=10):
        spawn_points = world.get_map().get_spawn_points()
        if not spawn_points:
            raise ValueError(f"地图 {mod.TARGET_MAP} 未找到生成点！")
        print(f"地图 {mod.TARGET_MAP} 找到 {len(spawn_points)} 个生成点"
              f"（固定起点 {x:.2f},{y:.2f},{z:.2f}）", flush=True)
        bp = mod._get_available_vehicle_blueprint(bp_lib)
        bp.set_attribute('role_name', 'hero')
        tf = carla.Transform(carla.Location(x=x, y=y, z=z + lift),
                             carla.Rotation(yaw=math.degrees(yaw_rad)))
        off = lift
        for attempt in range(max_attempts):
            v = world.try_spawn_actor(bp, tf)
            if v is not None:
                print(f"固定起点生成成功（第{attempt + 1}次，z={z + off:.2f} m）",
                      flush=True)
                return v, spawn_points
            off += 0.3
            tf = carla.Transform(carla.Location(x=x, y=y, z=z + off),
                                 carla.Rotation(yaw=math.degrees(yaw_rad)))
            print(f"第{attempt + 1}次生成失败，抬高至 {z + off:.2f} m 重试...",
                  flush=True)
            time.sleep(1)
        raise RuntimeError("固定起点连续生成失败")

    return fixed_spawn


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--map', default='Town05_Opt')
    ap.add_argument('--frames', type=int, default=5000)
    ap.add_argument('--traffic', type=int, default=20)
    ap.add_argument('--pedestrians', type=int, default=20)
    ap.add_argument('--spawn-x', type=float, default=PAPER_X)
    ap.add_argument('--spawn-y', type=float, default=PAPER_Y)
    ap.add_argument('--spawn-z', type=float, default=PAPER_Z)
    ap.add_argument('--spawn-yaw', type=float, default=PAPER_YAW_RAD,
                    help='弧度，与 ground_truth.txt 的 yaw 列同单位')
    a = ap.parse_args()

    os.environ.setdefault('CARLA_ROOT', r'D:\carla')
    if COLLECT_DIR not in sys.path:
        sys.path.insert(0, COLLECT_DIR)

    import numpy as np
    random.seed(a.seed)
    np.random.seed(a.seed)

    src = os.path.join(COLLECT_DIR, 'IMU_Vision_Fusion_EKF.py')
    spec = importlib.util.spec_from_file_location('imu_ekf_collect', src)
    m = importlib.util.module_from_spec(spec)
    sys.modules['imu_ekf_collect'] = m
    spec.loader.exec_module(m)

    m.safe_spawn_vehicle = make_fixed_spawn(m, a.spawn_x, a.spawn_y, a.spawn_z,
                                            a.spawn_yaw, lift=0.0)
    m.TARGET_MAP = a.map
    m.OUTPUT_DIR = a.out
    m.MAX_SAVE_IMG = a.frames
    m.TURNAROUND_ACTIVE = False
    m.TRAFFIC_VEHICLES = a.traffic
    m.TRAFFIC_PEDESTRIANS = a.pedestrians

    print(f'[FIXED] seed={a.seed} map={a.map} frames={a.frames} '
          f'traffic={a.traffic}/{a.pedestrians} spawn=({a.spawn_x},{a.spawn_y}) '
          f'out={a.out}', flush=True)

    m.main(headless=False, host='localhost', port=2000)

    meta = os.path.join(a.out, 'repeat_control.txt')
    os.makedirs(a.out, exist_ok=True)
    with open(meta, 'w', encoding='utf-8') as f:
        f.write('field,value\n')
        f.write(f'seed,{a.seed}\n')
        f.write(f'map,{a.map}\n')
        f.write(f'frames_cap,{a.frames}\n')
        f.write('spawn_mode,fixed\n')
        f.write(f'spawn_x,{a.spawn_x}\n')
        f.write(f'spawn_y,{a.spawn_y}\n')
        f.write(f'spawn_z,{a.spawn_z}\n')
        f.write(f'spawn_yaw_rad,{a.spawn_yaw}\n')
        f.write(f'traffic_vehicles,{a.traffic}\n')
        f.write(f'pedestrians,{a.pedestrians}\n')
        f.write('carla_version,0.9.16\n')
        f.write(f'collect_script,{src}\n')
    print(f'[FIXED] control written {meta}', flush=True)


if __name__ == '__main__':
    main()
