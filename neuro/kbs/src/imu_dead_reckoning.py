#!/usr/bin/env python3
"""imu_dead_reckoning.py -- pure inertial dead reckoning on the released IMU logs.

Integrates the aligned IMU stream with no visual, depth or map input: gyroscope
only for attitude, accelerometer only for translation, gravity removed. The
result is the drift bound the paper quotes for the frozen-vertical argument,
i.e. what the same inertial signal delivers when nothing observes it.

The first record of every aligned_imu.txt is a device-initialisation artefact
(acceleration thousands of m/s^2) and is dropped by the magnitude filter.

Usage
    python3 neuro/kbs/src/imu_dead_reckoning.py --root <bundle>/datasets
    python3 neuro/kbs/src/imu_dead_reckoning.py --root <bundle>/datasets --seq Town05Data_IMU_Fusion
"""
import argparse
import os

import numpy as np

G = 9.81
DEFAULT_SEQ = ["Town05Data_IMU_Fusion", "Town03Data_IMU_Fusion",
               "Town07Data_IMU_Fusion", "Town10HDData_IMU_Fusion"]


def load_imu(path):
    d = np.loadtxt(path, delimiter=",", skiprows=1)
    ts, acc, gyr = d[:, 0], d[:, 1:4], d[:, 4:7]
    ok = np.linalg.norm(acc, axis=1) < 100.0
    ok &= np.abs(gyr).max(axis=1) < 50.0
    ts, acc, gyr = ts[ok], acc[ok], gyr[ok]
    keep = np.concatenate([[True], np.diff(ts) > 0])
    return ts[keep], acc[keep], gyr[keep]


def load_gt(path, radian=True):
    d = np.loadtxt(path, delimiter=",", skiprows=1)
    ts, p = d[:, 0], d[:, 1:4]
    rpy = d[:, 4:7]
    if not radian:
        rpy = np.radians(rpy)
    return ts, p, rpy


def rpy_to_R(r, p, y):
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def so3_exp(w, dt):
    th = np.linalg.norm(w) * dt
    if th < 1e-12:
        return np.eye(3)
    k = w / np.linalg.norm(w)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)


def dead_reckon(ts, acc, gyr, R0, v0, p0):
    n = len(ts)
    P = np.zeros((n, 3))
    V = np.zeros((n, 3))
    R = R0.copy()
    v = v0.copy()
    p = p0.copy()
    P[0], V[0] = p, v
    gw = np.array([0.0, 0.0, -G])
    for k in range(1, n):
        dt = ts[k] - ts[k - 1]
        if dt <= 0 or dt > 0.5:
            P[k], V[k] = p, v
            continue
        w_mid = 0.5 * (gyr[k] + gyr[k - 1])
        R = R @ so3_exp(w_mid, dt)
        f_mid = 0.5 * (acc[k] + acc[k - 1])
        a_w = R @ f_mid + gw
        v = v + a_w * dt
        p = p + v * dt
        P[k], V[k] = p, v
    return P, V, R


def eval_one(root, seq):
    sub = os.path.join(root, seq)
    ts, acc, gyr = load_imu(os.path.join(sub, "aligned_imu.txt"))
    gt_ts, gt_p, gt_rpy = load_gt(os.path.join(sub, "ground_truth.txt"))

    r0, p0_, y0 = gt_rpy[0]
    R0 = rpy_to_R(r0, p0_, y0)
    # initial velocity from the first finite difference of the reference
    k = min(5, len(gt_ts) - 1)
    v0 = (gt_p[k] - gt_p[0]) / max(gt_ts[k] - gt_ts[0], 1e-9)

    P, V, R = dead_reckon(ts, acc, gyr, R0, v0, gt_p[0])

    # compare on the reference timeline
    gi = np.interp(gt_ts, ts, np.arange(len(ts)))
    Pi = np.stack([np.interp(gi, np.arange(len(P)), P[:, j]) for j in range(3)], axis=1)
    err = np.linalg.norm(Pi - gt_p, axis=1)
    dur = gt_ts[-1] - gt_ts[0]
    marks = {}
    for t in (10, 30, 60, 120, 250):
        k = int(np.searchsorted(gt_ts - gt_ts[0], t))
        k = min(k, len(gt_ts) - 1)
        marks["err_at_%ds_m" % t] = round(float(err[k]), 2 if err[k] < 10 else 1)
    return {
        "sequence": seq,
        "duration_s": round(float(dur), 1),
        "imu_hz": round(float(1.0 / np.median(np.diff(ts))), 1),
        "gt_frames": int(len(gt_ts)),
        "final_err_m": round(float(err[-1]), 1),
        "rmse_m": round(float(np.sqrt((err ** 2).mean())), 1),
        "max_err_m": round(float(err.max()), 1),
        "route_m": round(float(np.linalg.norm(np.diff(gt_p, axis=0), axis=1).sum()), 1),
        **marks,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--seq", default=None)
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    seqs = [args.seq] if args.seq else [s for s in DEFAULT_SEQ
                                        if os.path.isdir(os.path.join(args.root, s))]
    rows = []
    for s in seqs:
        r = eval_one(args.root, s)
        rows.append(r)
        print("%-26s %6.1fs %5.1fHz final=%10.1fm  rmse=%10.1fm  10s=%7.2f 30s=%8.2f 60s=%9.2f 120s=%10.2f"
              % (r["sequence"], r["duration_s"], r["imu_hz"], r["final_err_m"], r["rmse_m"],
                 r["err_at_10s_m"], r["err_at_30s_m"], r["err_at_60s_m"], r["err_at_120s_m"]))
    if args.json:
        import json
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(rows, fh, indent=2)
            fh.write("\n")
        print("written", args.json)


if __name__ == "__main__":
    main()
