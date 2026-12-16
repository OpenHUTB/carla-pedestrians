#!/usr/bin/env python3
"""Aggregate the P2 repeats into Table-1 style mean +- sd and paired deltas.

    python p2_aggregate.py [--json out.json]

Reads p2_logs/<tag>.eval.json for the eight new runs and evaluates the two
archived seed-0 runs directly, so each town contributes five runs:

    town   archived seed-0 run                      repeats
    t03    Town03Data_IMU_Fusion                    t03_s1..s4
    t10    Town10HDData_IMU_Fusion                  t10_s1..s4
    t05    repeat_exp/nlm_data/fixed_s2003..s2008   (five already-collected)
"""
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from p2_eval import csv3, sim3_full, traj_txt  # noqa: E402

KBS = os.path.dirname(os.path.abspath(__file__))
REP = r'D:\NLM_2026\repeat_exp'
DS = r'D:\openhutb\carla-pedestrians\neuro\data\01_NeuroSLAM_Datasets'
KEYS = ['nlm', 'ekf_scale', 'ekf', 'vo']


def eval_dir(run, scale_sub='slam_results_scale_nlm', core_sub='slam_results'):
    import scipy.io as sio
    gt = csv3(os.path.join(run, 'ground_truth.txt'), ['pos_x', 'pos_y', 'pos_z'])
    if gt is None:
        return None
    out = {'run': os.path.basename(run), 'gt_len_m': round(float(
        np.linalg.norm(np.diff(gt, axis=0), axis=1).sum()), 1)}
    tm = os.path.join(run, scale_sub, 'trajectories.mat')
    if os.path.exists(tm):
        m = sio.loadmat(tm)
        if 'exp_trajectory' in m:
            out['nlm'] = round(sim3_full(np.array(m['exp_trajectory'], dtype=float)[:, :3], gt)[0], 2)
    v = traj_txt(os.path.join(run, scale_sub, 'imu_aided_trajectory.txt'))
    if v is not None:
        out['ekf_scale'] = round(sim3_full(v, gt)[0], 2)
    v = traj_txt(os.path.join(run, core_sub, 'imu_aided_trajectory.txt'))
    if v is not None:
        out['ekf'] = round(sim3_full(v, gt)[0], 2)
    v = csv3(os.path.join(run, 'visual_odometry.txt'), ['vo_x', 'vo_y', 'vo_z'])
    if v is not None and len(v) > 50:
        out['vo'] = round(sim3_full(v, gt)[0], 2)
    return out


def stats(vals):
    a = np.array([v for v in vals if v is not None], dtype=float)
    if len(a) == 0:
        return None
    if len(a) == 1:
        return {'mean': round(float(a[0]), 2), 'sd': None, 'n': 1}
    return {'mean': round(float(a.mean()), 2), 'sd': round(float(a.std(ddof=1)), 2),
            'min': round(float(a.min()), 2), 'max': round(float(a.max()), 2), 'n': int(len(a))}


def main():
    out_json = os.path.join(REP, 'p2_logs', 'p2_summary.json')
    if '--json' in sys.argv:
        out_json = sys.argv[sys.argv.index('--json') + 1]

    groups = {
        't03': [os.path.join(DS, 'Town03Data_IMU_Fusion')] +
               sorted(glob.glob(os.path.join(REP, 'nlm_data', 't03_s*'))),
        't10': [os.path.join(DS, 'Town10HDData_IMU_Fusion')] +
               sorted(glob.glob(os.path.join(REP, 'nlm_data', 't10_s*'))),
        't05': sorted(glob.glob(os.path.join(REP, 'nlm_data', 'fixed_s200*'))),
    }

    summary = {}
    for town, runs in groups.items():
        rows = []
        for r in runs:
            e = eval_dir(r)
            if e is None:
                print(f'[skip] {r} (no ground truth)')
                continue
            rows.append(e)
        if not rows:
            continue
        print(f'\n== {town}: {len(rows)} runs')
        for e in rows:
            print('  {0:26s} '.format(e['run']) +
                  '  '.join(f'{k}={e.get(k, "n/a")}' for k in KEYS))
        summary[town] = {'runs': rows,
                         'n': len(rows),
                         'stats': {k: stats([e.get(k) for e in rows]) for k in KEYS}}
        for k in KEYS:
            s = summary[town]['stats'][k]
            if s and s['sd'] is not None:
                print(f'  {k:10s} {s["mean"]:7.2f} +- {s["sd"]:5.2f}  n={s["n"]}')
        for a, b in [('nlm', 'ekf'), ('nlm', 'ekf_scale')]:
            d = [e[a] - e[b] for e in rows if e.get(a) is not None and e.get(b) is not None]
            if len(d) > 1:
                dd = np.array(d)
                summary[town][f'delta_{a}_{b}'] = {
                    'mean': round(float(dd.mean()), 2), 'sd': round(float(dd.std(ddof=1)), 2),
                    'n': int(len(dd)), 'values': [round(float(x), 2) for x in dd]}
                print(f'  delta {a}-{b}: {dd.mean():+.2f} +- {dd.std(ddof=1):.2f} m '
                      f'({int((dd < 0).sum())}/{len(dd)} negative)')

    with open(out_json, 'w') as fh:
        json.dump(summary, fh, indent=1)
    print(f'\nwrote {out_json}')


if __name__ == '__main__':
    main()
