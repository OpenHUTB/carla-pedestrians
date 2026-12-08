#!/usr/bin/env python3
"""P2.5: decompose the KITTI 07 loop-line deficit on both cores.

For each result directory, evaluate every trajectory variant it stores under the
two calibers the paper reports (full-trajectory Umeyama, Sim(3) with scale and
SE(3) without), plus track length and number of accepted events.
"""
import os
import sys
import glob

import numpy as np
import scipy.io as sio

from pgo_se2 import umeyama, track_len

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data',
                    '01_NeuroSLAM_Datasets', 'KITTI07Data_IMU_Fusion')
DIRS = ['slam_results_p2ft_pgo', 'slam_results_p2ft_pgo_tviovio',
        'slam_results_p2ft_s2', 'slam_results_p2ft_s2_tviovio',
        'slam_results_sens_tau096', 'slam_results_p2ft_pgo_l8']


def load_xyz(path):
    """Read a comma-separated x,y,z table, tolerating a text header."""
    with open(path) as fh:
        first = fh.readline()
    skip = 0 if first.replace(',', '').replace('.', '').replace('-', '').replace(' ', '').strip()[:1].isdigit() else 1
    return np.loadtxt(path, delimiter=',', skiprows=skip)


def events(rdir):
    p = os.path.join(rdir, 'loop_constraint_events.mat')
    if not os.path.exists(p):
        return None
    m = sio.loadmat(p)
    if 'NLM_LOOP_EVENTS' not in m:
        return None
    return len(np.atleast_2d(m['NLM_LOOP_EVENTS']))


def main():
    for d in DIRS:
        rdir = os.path.join(ROOT, d)
        if not os.path.isdir(rdir):
            print(f'{d}: missing')
            continue
        gt_p = os.path.join(rdir, 'ground_truth_backup.txt')
        gt = load_xyz(gt_p)
        ne = events(rdir)
        print(f'\n== {d}   events={ne}')
        for f in sorted(glob.glob(os.path.join(rdir, 'exp_trajectory*.txt'))):
            tr = load_xyz(f)
            if tr.shape[0] != gt.shape[0]:
                print(f'   {os.path.basename(f):34s} n={tr.shape[0]} (≠{gt.shape[0]}, skip)')
                continue
            s3, s = umeyama(tr, gt, scale=True)
            e3, _ = umeyama(tr, gt, scale=False)
            print(f'   {os.path.basename(f):34s} track={track_len(tr):7.1f}  '
                  f'sim3={s3:6.2f}  se3={e3:6.2f}  scale={s:.3f}')


if __name__ == '__main__':
    main()
