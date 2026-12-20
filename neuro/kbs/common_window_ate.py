#!/usr/bin/env python3
"""Re-score the 120 s same-route mono-inertial comparison on one common grid.

All four trajectories are put on the same 20 Hz camera timestamps inside the
overlap of their coverage, then aligned to the same ground truth with the same
two estimators (Umeyama similarity, Kabsch rigid).  This is the number the
manuscript asserts but does not print.

Trajectory sources are the archived .mat files, not the plotting cache in
cmp_fix_plot_data.npz, because that cache is pre-scaled and does not reproduce
the published rows.
"""
import json

import numpy as np
import scipy.io as sio

BASE = r"D:\NLM_2026"
ORB = BASE + r"\orb3_data"
MAT = (r"D:\openhutb\carla-pedestrians\neuro\data\01_NeuroSLAM_Datasets"
       r"\Town03RecapData_IMU_Fusion\slam_results_t03_recap_fix\trajectories.mat")

times = np.loadtxt(BASE + r"\carla_sync_stereo\times.txt")
m = sio.loadmat(MAT, struct_as_record=True)
gt = np.asarray(m["gt_data"].ravel()[0]["pos"], float)
nlm = np.asarray(m["exp_trajectory"], float)
ekf = np.asarray(m["fusion_data"].ravel()[0]["pos"], float)
vo = np.asarray(m["pure_visual_traj"], float)

ov = np.loadtxt(ORB + r"\ov_full_tum.txt")
t_ov, p_ov = ov[:, 0], ov[:, 1:4].copy()
p_ov[:, 1] *= -1.0                      # CARLA left-handed y -> right-handed

# denser GT (IMU rate) only for the as-published OpenVINS reproduction, which
# scored against this file rather than against the 20 Hz camera stamps
gtd = np.loadtxt(ORB + r"\gt_tum_yflip.txt")

n = len(times)
assert len(gt) == len(nlm) == len(ekf) == len(vo) == n == 2399


def sim3(X, Y):
    mx, my = X.mean(0), Y.mean(0)
    Xc, Yc = X - mx, Y - my
    C = Yc.T @ Xc / len(X)
    U, S, Vt = np.linalg.svd(C)
    D = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[2, 2] = -1
    R = U @ D @ Vt
    s = np.trace(np.diag(S) @ D) / ((Xc ** 2).sum() / len(X))
    A = (s * (R @ X.T)).T + (my - s * R @ mx)
    return A, float(s)


def se3(X, Y):
    Xc, Yc = X - X.mean(0), Y - Y.mean(0)
    U, S, Vt = np.linalg.svd(Yc.T @ Xc)
    d = np.linalg.det(Vt.T @ U.T)
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return X @ R + (Y.mean(0) - (X @ R).mean(0))


def metrics(A, Y):
    e = np.linalg.norm(A - Y, axis=1)
    L = float(np.linalg.norm(np.diff(Y, axis=0), axis=1).sum())
    return {
        "ate_rmse_m": float(np.sqrt((e ** 2).mean())),
        "ate_mean_m": float(e.mean()),
        "ate_max_m": float(e.max()),
        "ate_p95_m": float(np.percentile(e, 95)),
        "terminal_error_m": float(e[-1]),
        "ate_over_length_pct": float(100 * np.sqrt((e ** 2).mean()) / L),
    }


def score(traj, ref, kind):
    A, s = sim3(traj, ref) if kind == "sim3" else (se3(traj, ref), 1.0)
    out = {"scale": s} if kind == "sim3" else {}
    out.update(metrics(A, ref))
    return out


# --- reproduction check: each method on its own published scoring set -------
print("== as published (each on its own sample set) ==")
ref = {}
for name, traj, ref_traj in (("NeuroLocMap", nlm, gt), ("EKF_frontend", ekf, gt),
                             ("PureVO", vo, gt),
                             ("OpenVINS", p_ov, np.column_stack(
                                 [np.interp(t_ov, gtd[:, 0], gtd[:, i]) for i in range(1, 4)]))):
    sim = score(traj, ref_traj, "sim3")
    rig = score(traj, ref_traj, "se3")
    ref[name] = {"sim3": sim, "se3": rig, "samples": int(len(traj))}
    print("  %-12s n=%4d  Sim(3) %6.2f  SE(3) %6.2f" %
          (name, len(traj), sim["ate_rmse_m"], rig["ate_rmse_m"]))

# --- common grid -----------------------------------------------------------
lo, hi = max(times[0], t_ov[0]), min(times[-1], t_ov[-1])
mask = (times >= lo) & (times <= hi)
tc = times[mask]
gt_c = gt[mask]
traj = {
    "NeuroLocMap": nlm[mask],
    "EKF_frontend": ekf[mask],
    "PureVO": vo[mask],
    "OpenVINS": np.column_stack([np.interp(tc, t_ov, p_ov[:, i]) for i in range(3)]),
}
print("\n== common grid == %.3f-%.3f s, %d stamps, GT %.1f m ==" %
      (lo, hi, len(tc), np.linalg.norm(np.diff(gt_c, axis=0), axis=1).sum()))

out = {
    "protocol": {
        "common_window_s": [float(lo), float(hi)],
        "samples": int(len(tc)),
        "rate_hz": float((len(tc) - 1) / (hi - lo)),
        "gt_length_m": float(np.linalg.norm(np.diff(gt_c, axis=0), axis=1).sum()),
        "alignment": "Umeyama similarity (Sim3) and Kabsch rigid (SE3), full-trajectory fit",
        "note": "OpenVINS interpolated linearly onto the camera stamps inside the overlap",
    },
    "common": {},
    "as_published": ref,
}
print("%-12s  %-26s  %-26s" % ("method", "Sim(3) RMSE / mean / max", "SE(3) RMSE / mean / max"))
for name, tr in traj.items():
    sim = score(tr, gt_c, "sim3")
    rig = score(tr, gt_c, "se3")
    out["common"][name] = {"sim3": sim, "se3": rig,
                           "path_length_m": float(np.linalg.norm(np.diff(tr, axis=0), axis=1).sum())}
    print("%-12s  %6.2f / %6.2f / %7.2f       %6.2f / %6.2f / %7.2f" %
          (name, sim["ate_rmse_m"], sim["ate_mean_m"], sim["ate_max_m"],
           rig["ate_rmse_m"], rig["ate_mean_m"], rig["ate_max_m"]))

for kind in ("sim3", "se3"):
    a = out["common"]["NeuroLocMap"][kind]["ate_rmse_m"]
    b = out["common"]["EKF_frontend"][kind]["ate_rmse_m"]
    print("NLM - EKF, common grid, %s: %+.2f m (%+.2f%%)" % (kind.upper(), a - b, 100 * (a - b) / b))

with open(ORB + r"\common_window_ate.json", "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2, ensure_ascii=False)
print("\nwritten common_window_ate.json")
