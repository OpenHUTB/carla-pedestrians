#!/usr/bin/env python3
"""Rebuild the repeat statistics behind Table 10 and the Town05 repeat note.

Reads the released ``Repeats_20261205`` folder (six Town01 turnaround repeats
with fixed start pose and re-seeded background traffic, the five Town05
straight-route repeats, and the two controls) and prints, for the closed-loop
block:

  * per-run anchored Sim(3) terminal error for EKF core, EKF+scale, loop line
    and loop line with the re-anchoring operator off (S2-off);
  * mean / sd / median / range per method, and the recovery factor;
  * the paired difference against EKF core and EKF+scale, with a percentile
    bootstrap CI on the median and a one-sided Wilcoxon signed-rank test;
  * the Town05 repeat summary from ``tables/repeat_fixed_all_methods.csv``.

The caliber is the one used in the paper: skip the first 400 frames, fit the
similarity transform on the next 500 frames only, apply it unchanged to the
whole run and read the error at the terminal frame.

Usage:
    python3 neuro/kbs/repeats/eval_repeats.py --root <bundle>/datasets/Repeats_20261205
    NLM_REPEATS=<bundle>/datasets/Repeats_20261205 python3 neuro/kbs/repeats/eval_repeats.py
"""
import argparse
import os

import numpy as np
import pandas as pd
from scipy.stats import wilcoxon

SKIP = 400
ANCHOR = 500


def fit_sim3(est, gt):
    ec, gc = est - est.mean(0), gt - gt.mean(0)
    U, S, Vt = np.linalg.svd(gc.T @ ec)
    d = np.linalg.det(Vt.T @ U.T)
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    s = (S @ np.array([1, 1, d])) / (ec ** 2).sum()
    return s, R, gt.mean(0) - s * (est.mean(0) @ R)


def terminal(est, gt, skip=SKIP, anchor=ANCHOR):
    n = min(len(est), len(gt)) - skip
    est = np.asarray(est[skip:skip + n], float)
    gt = np.asarray(gt[skip:skip + n], float)
    a = min(anchor, n)
    s, R, t = fit_sim3(est[:a], gt[:a])
    err = np.linalg.norm(s * (est @ R) + t - gt, axis=1)
    return float(err[-1]), float(s)


def read_pose(path):
    return pd.read_csv(path)[['pos_x', 'pos_y', 'pos_z']].values


def read_xyz(path):
    return np.loadtxt(path, delimiter=',')


def boot_ci(d, stat=np.median, n=20000, seed=0):
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(d), size=(n, len(d)))
    return np.percentile(stat(d[idx], axis=1), [2.5, 97.5])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=os.environ.get('NLM_REPEATS', ''),
                    help='Repeats_20261205 folder of the released bundle')
    ap.add_argument('--csv', default='', help='optional per-run CSV output')
    args = ap.parse_args()
    if not args.root:
        ap.error('pass --root or set NLM_REPEATS')

    closed = os.path.join(args.root, 'closed_loop')
    runs = sorted(d for d in os.listdir(closed) if d.startswith('turn_s'))
    methods = [
        ('EKF core', 'fusion_pose_ekf.txt', read_pose),
        ('EKF+scale', 'fusion_pose_ekf_scale.txt', read_pose),
        ('Loop line', 'nlm_s2on.txt', read_xyz),
        ('Loop S2-off', 'nlm_s2off.txt', read_xyz),
    ]

    rows = []
    for run in runs:
        d = os.path.join(closed, run)
        gt = read_pose(os.path.join(d, 'ground_truth.txt'))
        for name, fname, reader in methods:
            p = os.path.join(d, fname)
            if os.path.exists(p):
                e, s = terminal(reader(p), gt)
                rows.append(dict(run=run, method=name, terminal_m=e, scale=s))
    df = pd.DataFrame(rows)
    piv = df.pivot(index='run', columns='method', values='terminal_m')
    print(piv.round(2).to_string())
    print()
    for name, _, _ in methods:
        v = df[df.method == name].terminal_m.values
        if len(v):
            print(f'{name:12s} mean {v.mean():8.2f}  sd {v.std(ddof=1):6.2f}  '
                  f'median {np.median(v):7.2f}  range {v.min():.2f}-{v.max():.2f}')

    for a, b in [('EKF core', 'Loop line'), ('EKF+scale', 'Loop line'),
                 ('EKF+scale', 'Loop S2-off')]:
        d = (piv[b] - piv[a]).dropna().values
        p = wilcoxon(d, alternative='less').pvalue
        lo, hi = boot_ci(d)
        print(f'\n{b} vs {a}: mean {d.mean():+.2f}  sd {d.std(ddof=1):.2f}  '
              f'median {np.median(d):+.2f}  CI_med [{lo:.1f}, {hi:.1f}]  '
              f'p={p:.4g}  better {(d < 0).sum()}/{len(d)}')

    if 'EKF core' in piv and 'Loop line' in piv:
        rec = (piv['EKF core'] / piv['Loop line']).dropna().values
        print('\nrecovery EKF/loop: ' + ', '.join(f'{x:.1f}x' for x in rec) +
              f'  (median {np.median(rec):.1f}x, range {rec.min():.1f}-{rec.max():.1f}x)')

    t5 = os.path.join(args.root, 'tables', 'repeat_fixed_all_methods.csv')
    if os.path.exists(t5):
        t = pd.read_csv(t5)
        print('\nTown05 repeats (Sim(3) ATE RMSE, m):')
        for col, label in [('vo_sim3', 'VO'), ('ekf_sim3', 'EKF core'),
                           ('ekfscale_sim3', 'EKF+scale'), ('nlm_sim3', 'Full system')]:
            print(f'  {label:12s} {t[col].mean():6.2f} +- {t[col].std(ddof=1):5.2f}')
        d = t.nlm_sim3 - t.ekfscale_sim3
        print(f'  full - EKF+scale: {d.mean():+.2f} +- {d.std(ddof=1):.2f} m, '
              f'negative in {(d < 0).sum()}/{len(d)}')

    if args.csv:
        df.to_csv(args.csv, index=False)
        print('\nsaved', args.csv)


if __name__ == '__main__':
    main()
