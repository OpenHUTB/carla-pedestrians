#!/usr/bin/env python3
"""P2 repeat evaluation -- the three Table-1 columns, per repeat run.

Calibration (verified on Town03Data_IMU_Fusion):
    slam_results_scale_nlm/trajectories.mat        -> NLM      15.31
    slam_results_scale_nlm/imu_aided_trajectory.txt-> EKF+scale 16.07
    slam_results/imu_aided_trajectory.txt          -> EKF      23.36
    visual_odometry.txt                            -> VO       49.10
which reproduces the published Table 1 row exactly, so the same routine is
what turns the repeats into mean +- sd.

    python p2_eval.py <run_dir> [--scale-sub slam_results_scale_nlm]
                                [--core-sub slam_results] [--json out.json]
"""
import json
import os
import sys

import numpy as np
import pandas as pd
import scipy.io as sio


def sim3_full(est, gt):
    n = min(len(est), len(gt))
    est, gt = est[:n], gt[:n]
    ec, gc = est - est.mean(0), gt - gt.mean(0)
    U, S, Vt = np.linalg.svd(gc.T @ ec)
    d = np.linalg.det(Vt.T @ U.T)
    T = Vt.T @ np.diag([1, 1, d]) @ U.T
    s = (S @ np.array([1, 1, d])) / (ec ** 2).sum()
    ea = s * (est @ T) + (gt.mean(0) - s * (est.mean(0) @ T))
    err = np.linalg.norm(ea - gt, axis=1)
    L = float(np.linalg.norm(np.diff(gt, axis=0), axis=1).sum())
    return float(np.sqrt((err ** 2).mean())), float(err[-1] / L * 100)


def csv3(path, cols):
    if not os.path.exists(path):
        return None
    a = pd.read_csv(path)
    c = [x for x in cols if x in a.columns]
    return a[c].values.astype(float) if len(c) == 3 else None


def traj_txt(path):
    if not os.path.exists(path):
        return None
    return np.loadtxt(path, delimiter=',')[:, :3]


def main():
    run = sys.argv[1].rstrip('\\/')
    args = sys.argv[2:]
    scale_sub, core_sub, out_json = 'slam_results_scale_nlm', 'slam_results', None
    for i, a in enumerate(args):
        if a == '--scale-sub':
            scale_sub = args[i + 1]
        elif a == '--core-sub':
            core_sub = args[i + 1]
        elif a == '--json':
            out_json = args[i + 1]

    gt = csv3(os.path.join(run, 'ground_truth.txt'), ['pos_x', 'pos_y', 'pos_z'])
    if gt is None:
        sys.exit(f'no ground truth in {run}')

    res = {'run': os.path.basename(run), 'frames': int(len(gt)),
           'gt_len_m': round(float(np.linalg.norm(np.diff(gt, axis=0), axis=1).sum()), 1)}

    tm = os.path.join(run, scale_sub, 'trajectories.mat')
    if os.path.exists(tm):
        m = sio.loadmat(tm)
        if 'exp_trajectory' in m:
            r, dr = sim3_full(np.array(m['exp_trajectory'], dtype=float)[:, :3], gt)
            res['nlm'] = {'rmse': round(r, 2), 'drift': round(dr, 2)}

    for key, sub, fn in [('ekf_scale', scale_sub, 'imu_aided_trajectory.txt'),
                         ('ekf', core_sub, 'imu_aided_trajectory.txt')]:
        v = traj_txt(os.path.join(run, sub, fn))
        if v is not None:
            r, dr = sim3_full(v, gt)
            res[key] = {'rmse': round(r, 2), 'drift': round(dr, 2)}

    v = csv3(os.path.join(run, 'visual_odometry.txt'), ['vo_x', 'vo_y', 'vo_z'])
    if v is not None and len(v) > 50:
        r, dr = sim3_full(v, gt)
        res['vo'] = {'rmse': round(r, 2), 'drift': round(dr, 2)}

    print(json.dumps(res, indent=1))
    if out_json:
        with open(out_json, 'w') as fh:
            json.dump(res, fh, indent=1)


if __name__ == '__main__':
    main()
