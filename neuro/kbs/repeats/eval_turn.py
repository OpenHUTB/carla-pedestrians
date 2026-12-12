# -*- coding: utf-8 -*-
"""折返（闭环）基准口径的指标：终端漂移 + RMSE。

用法: python eval_turn.py <dir> [tag] [skip] [anchor]

两种口径都算:
  full   : 全轨迹最优 Sim(3) 对齐（宽松，漂移会被全局缩放吸收）
  anchor : 只用前 anchor 帧拟合 Sim(3)/SE(3)，再套到全轨迹（论文 closed-loop
           的 "anchored" 口径；漂移不会被后续缩放吸收）
"""
import os
import sys

import numpy as np
import pandas as pd
import scipy.io as sio


def _fit(est, gt, scale=True):
    ec, gc = est - est.mean(0), gt - gt.mean(0)
    U, S, Vt = np.linalg.svd(gc.T @ ec)
    d = np.linalg.det(Vt.T @ U.T)
    T = Vt.T @ np.diag([1, 1, d]) @ U.T
    s = (S @ np.array([1, 1, d])) / (ec ** 2).sum() if scale else 1.0
    t = gt.mean(0) - s * (est.mean(0) @ T)
    return s, T, t


def _apply(est, s, T, t, gt_mean):
    return s * (est @ T) + t


def metrics(est, gt, anchor=500):
    n = min(len(est), len(gt))
    est, gt = np.asarray(est[:n], float), np.asarray(gt[:n], float)
    out = {}
    for name, sc in (('sim3', True), ('se3', False)):
        s, T, t = _fit(est, gt, sc)
        ea = _apply(est, s, T, t, None)
        err = np.linalg.norm(ea - gt, axis=1)
        out[f'{name}_full_term'] = float(err[-1])
        out[f'{name}_full_rmse'] = float(np.sqrt((err ** 2).mean()))
        # anchored
        a = min(anchor, n)
        sa, Ta, ta = _fit(est[:a], gt[:a], sc)
        ea2 = sa * (est @ Ta) + ta
        err2 = np.linalg.norm(ea2 - gt, axis=1)
        out[f'{name}_anc_term'] = float(err2[-1])
        out[f'{name}_anc_rmse'] = float(np.sqrt((err2 ** 2).mean()))
        if name == 'sim3':
            out['sim3_full_s'] = float(s)
            out['sim3_anc_s'] = float(sa)
    return out


def load(path, cols):
    return pd.read_csv(path)[cols].values


def main():
    root = sys.argv[1]
    tag = sys.argv[2] if len(sys.argv) > 2 else os.path.basename(root)
    skip = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    anchor = int(sys.argv[4]) if len(sys.argv) > 4 else 500
    gt = load(os.path.join(root, 'ground_truth.txt'), ['pos_x', 'pos_y', 'pos_z'])[skip:]
    L = float(np.linalg.norm(np.diff(gt, axis=0), axis=1).sum())
    print(f'{tag}  gt_path={L:.1f} m  n={len(gt)}')

    def show(name, est):
        m = metrics(est, gt, anchor)
        print(f'  {name:9s} ANC term={m["sim3_anc_term"]:8.2f} rmse={m["sim3_anc_rmse"]:7.2f} '
              f'| FULL term={m["sim3_full_term"]:7.2f} rmse={m["sim3_full_rmse"]:6.2f} '
              f'| SE3 ANC {m["se3_anc_term"]:8.2f} FULL {m["se3_full_term"]:7.2f} '
              f'| s_anc={m["sim3_anc_s"]:.3f} s_full={m["sim3_full_s"]:.3f}')

    p = os.path.join(root, 'fusion_pose.txt')
    if os.path.exists(p):
        show('EKF', load(p, ['pos_x', 'pos_y', 'pos_z'])[skip:])
    p = os.path.join(root, 'visual_odometry.txt')
    if os.path.exists(p):
        show('VO', load(p, ['vo_x', 'vo_y', 'vo_z'])[skip:])
    p = os.path.join(root, 'slam_results_scale_nlm', 'trajectories.mat')
    if len(sys.argv) > 5:
        p = sys.argv[5]
    if os.path.exists(p):
        show('NLM', np.array(sio.loadmat(p)['exp_trajectory'], dtype=float)[skip:])


if __name__ == '__main__':
    main()
