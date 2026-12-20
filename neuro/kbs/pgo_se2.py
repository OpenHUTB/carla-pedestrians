# -*- coding: utf-8 -*-
"""SE(2) pose-graph smoothing for the NeuroLocMap loop line (KBS submission).

Replaces the position-only least-squares pass whose objective is
scale-degenerate: with increments at unit weight and a zero-displacement
loop edge, a uniform contraction of the whole chain lowers both terms, so
the exact minimiser of that quadratic form is a collapsed track (~1 m on
KITTI 07). This module keeps the same two roles for the constants but makes
the graph metric: nodes carry (x, y, z, psi), odometry edges pin the body
frame increment measured on the corrected track (so |p_{i+1} - p_i| is
fixed and contraction is infeasible), and loop edges pin the relative
offset recorded in the accepted event. Solved by Gauss-Newton from the
input track, so the solve bends the chain instead of contracting it.

Usage
    python pgo_se2.py <set> <result_dir> [--lam 16] [--omega 100] [--event-source mat]

Reads  <result_dir>/exp_trajectory_preS2.txt and the accepted events from
<result_dir>/loop_constraint_events.mat (NLM_LOOP_EVENTS, columns
[t_now, t_old, cx, cy, cz]); writes <result_dir>/exp_trajectory_pgo.txt and
prints track length and Sim(3) / SE(3) RMSE against the stored ground truth.
"""
import argparse
import os
import sys

import numpy as np
import scipy.io as sio
import scipy.sparse as sp
from scipy.optimize import least_squares

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    "..", "data", "01_NeuroSLAM_Datasets")


def load_xyz(path):
    a = np.loadtxt(path, delimiter=",")
    return a[:, 1:4] if a.shape[1] >= 4 else a[:, :3]


def heading(pts):
    g = np.gradient(pts, axis=0)
    return np.arctan2(g[:, 1], g[:, 0])


def rotz(t):
    c, s = np.cos(t), np.sin(t)
    m = np.zeros((3, 3))
    m[0, 0], m[0, 1] = c, -s
    m[1, 0], m[1, 1] = s, c
    m[2, 2] = 1.0
    return m


def umeyama(X, Y, scale=True):
    mx, my = X.mean(0), Y.mean(0)
    Xc, Yc = X - mx, Y - my
    C = Yc.T @ Xc / len(X)
    U, S, Vt = np.linalg.svd(C)
    d = np.sign(np.linalg.det(U @ Vt))
    D = np.eye(X.shape[1])
    D[-1, -1] = d
    R = U @ D @ Vt
    s = (S * np.diag(D)).sum() / (Xc ** 2).sum() * len(X) if scale else 1.0
    res = ((s * R @ X.T).T + (my - s * R @ mx) - Y)
    return float(np.sqrt((res ** 2).sum(1).mean())), float(s)


def solve(pre, events, lam=16.0, omega=100.0, wth=0.3, maxnfev=300):
    n = len(pre)
    th0 = heading(pre)
    d = np.diff(pre, axis=0)
    dth = np.diff(th0)
    dth = (dth + np.pi) % (2 * np.pi) - np.pi
    dbody = np.array([rotz(-th0[i]).T @ d[i] for i in range(n - 1)])
    loops = []
    for e in events:
        # event columns are 1-based frame ids; the trajectory is 0-based
        tn, to = int(e[0]) - 1, int(e[1]) - 1
        c = np.asarray(e[2:5], dtype=float)
        loops.append((to, tn, rotz(-th0[to]) @ c))

    def fun(x):
        P = x[:3 * n].reshape(n, 3)
        th = x[3 * n:]
        out = [(P[1:] - P[:-1]
                - np.array([rotz(th[i]) @ dbody[i] for i in range(n - 1)])).ravel()]
        out.append(wth * (((th[1:] - th[:-1] - dth) + np.pi) % (2 * np.pi) - np.pi))
        for to, tn, cb in loops:
            out.append(omega * (P[tn] - P[to] - rotz(th[to]) @ cb))
        out.append(lam * (P[2:] - 2 * P[1:-1] + P[:-2]).ravel())
        out.append(1e4 * (P[0] - pre[0]))
        out.append(1e4 * (th[0] - th0[0]))
        return np.concatenate([np.ravel(r) for r in out])

    rows, cols = [], []
    cursor = [0]

    def span(cset):
        r = cursor[0]
        for c in cset:
            rows.append(r)
            cols.append(c)
        cursor[0] += 1

    for i in range(n - 1):                      # odometry, 3 rows per edge
        for a in range(3):
            span([3 * i + a, 3 * (i + 1) + a, 3 * n + i])
    for k in range(n - 1):                      # yaw increments, 1 row each
        span([3 * n + k, 3 * n + k + 1] if k + 1 < n else [3 * n + k])
    for to, tn, _ in loops:                     # loop edges, 3 rows each
        for a in range(3):
            span([3 * tn + a, 3 * to + a, 3 * n + to])
    for i in range(2, n):                       # curvature, 3 rows per centre
        for a in range(3):
            span([3 * (i - 2) + a, 3 * (i - 1) + a, 3 * i + a])
    for a in range(3):                          # position gauge
        span([a])
    span([3 * n])                               # yaw gauge
    nres = cursor[0]
    S = sp.csr_matrix((np.ones(len(rows)), (rows, cols)), shape=(nres, 4 * n))

    x0 = np.concatenate([pre.ravel(), th0])
    sol = least_squares(fun, x0, method="trf", jac_sparsity=sp.csr_matrix(S),
                        xtol=1e-9, ftol=1e-9, gtol=1e-9, max_nfev=maxnfev)
    return sol.x[:3 * n].reshape(n, 3)


def track_len(pts):
    return float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset")
    ap.add_argument("result_dir")
    ap.add_argument("--lam", type=float, default=16.0)
    ap.add_argument("--omega", type=float, default=100.0)
    args = ap.parse_args()

    rdir = os.path.join(ROOT, args.dataset, args.result_dir)
    pre = load_xyz(os.path.join(rdir, "exp_trajectory_preS2.txt"))
    m = sio.loadmat(os.path.join(rdir, "loop_constraint_events.mat"))
    ev = np.atleast_2d(m["NLM_LOOP_EVENTS"])
    gt = load_xyz(os.path.join(rdir, "ground_truth_backup.txt"))

    post = solve(pre, ev, lam=args.lam, omega=args.omega)
    np.savetxt(os.path.join(rdir, "exp_trajectory_pgo.txt"), post,
               delimiter=",", header="x,y,z", comments="")

    sim3, s = umeyama(post, gt, scale=True)
    se3, _ = umeyama(post, gt, scale=False)
    print("%-34s events=%d  track=%.2f  sim3=%.2f  se3=%.2f  scale=%.3f"
          % (args.result_dir, len(ev), track_len(post), sim3, se3, s))
    return 0


if __name__ == "__main__":
    sys.exit(main())
