#!/usr/bin/env python3
"""terrain_stats.py -- ground-truth planarity of every evaluated route.

Produces the numbers of Table 4 (tab:terrain): for each sequence, the extremes
of the ground-truth roll and pitch over the whole route and the vertical
excursion of the reference trajectory.

The vertical excursion is reported in two different senses and they are not
interchangeable. delta_z_m is the range, max(z) - min(z), which counts only the
two endpoints of the route; vertical_path_m is the accumulated path,
sum |z[t+1] - z[t]|, which counts every step and is therefore larger whenever a
route descends and climbs again. The planarity discussion in the experiments
section quotes the path when it apportions a stretch of route to the vertical
motion, and the range when it describes the excursion of the whole sequence.

Two conventions have to be handled. The CARLA logs carry roll and pitch in
radians (columns 5 and 6 of ground_truth.txt), while the KITTI conversions
written by convert_kitti_to_neuroslam.py carry them in degrees under the same
column names, so the two families are converted differently below. The KITTI
angles are also unwrapped in the raw file, hence the wrap into [-180, 180)
before taking an absolute maximum.

Usage
    python3 neuro/kbs/src/terrain_stats.py --root <bundle>/datasets
    python3 neuro/kbs/src/terrain_stats.py --root <bundle>/datasets --json terrain.json

The root is the directory that holds one sub-directory per sequence
(Town05Data_IMU_Fusion, ..., KITTI07Data_IMU_Fusion, Town01Turnaround_IMU_Fusion).
The ground truth is not part of the released repository; it ships in the
minimal asset bundle described under Data availability.
"""
import argparse
import json
import os

import numpy as np

SEQUENCES = [
    "Town05Data_IMU_Fusion",
    "Town03Data_IMU_Fusion",
    "Town07Data_IMU_Fusion",
    "Town10HDData_IMU_Fusion",
    "KITTI07Data_IMU_Fusion",
]


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def read_gt(path):
    """Return (x, y, z, roll_deg, pitch_deg) from a ground_truth.txt."""
    d = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if d.shape[1] < 7:
        raise ValueError("%s: expected at least 7 columns, got %d" % (path, d.shape[1]))
    xyz = d[:, 1:4]
    roll, pitch = d[:, 4], d[:, 5]
    return xyz, roll, pitch


def sequence_stats(root, seq):
    path = os.path.join(root, seq, "ground_truth.txt")
    if not os.path.exists(path):
        return None
    xyz, roll, pitch = read_gt(path)
    if seq.startswith("KITTI"):
        # already degrees, possibly unwrapped
        roll_deg, pitch_deg = wrap_deg(roll), wrap_deg(pitch)
    else:
        # radians in the CARLA logs
        roll_deg, pitch_deg = np.degrees(roll), np.degrees(pitch)
    z = xyz[:, 2]
    step = np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()
    tilt = np.maximum(np.abs(roll_deg), np.abs(pitch_deg))
    return {
        "sequence": seq,
        "frames": int(len(z)),
        "route_length_m": round(float(step), 1),
        "max_abs_roll_deg": round(float(np.abs(roll_deg).max()), 2),
        "max_abs_pitch_deg": round(float(np.abs(pitch_deg).max()), 2),
        "delta_z_m": round(float(z.max() - z.min()), 2),
        "vertical_path_m": round(float(np.abs(np.diff(z)).sum()), 2),
        "z_min_m": round(float(z.min()), 3),
        "z_max_m": round(float(z.max()), 3),
        "p50_tilt_deg": round(float(np.percentile(tilt, 50)), 2),
        "p95_tilt_deg": round(float(np.percentile(tilt, 95)), 2),
        "p99_tilt_deg": round(float(np.percentile(tilt, 99)), 2),
        "frac_above_5deg": round(float((tilt > 5.0).mean()), 4),
        "mean_grade_deg": round(float(np.degrees(np.arctan((z.max() - z.min()) / max(step, 1e-9)))), 2),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True,
                    help="directory holding one sub-directory per sequence")
    ap.add_argument("--json", default=None, help="write the table to this JSON file")
    args = ap.parse_args()

    rows, missing = [], []
    for seq in SEQUENCES:
        s = sequence_stats(args.root, seq)
        if s is None:
            missing.append(seq)
        else:
            rows.append(s)

    print("%-26s %7s %8s %8s %8s %7s %7s %9s" % ("sequence", "max|roll|", "max|pitch|", "dz(m)", "len(m)", "p99", ">5deg", "grade"))
    for r in rows:
        print("%-26s %8.2f %9.2f %8.2f %8.1f %7.2f %7.3f %9.2f"
              % (r["sequence"], r["max_abs_roll_deg"], r["max_abs_pitch_deg"],
                 r["delta_z_m"], r["route_length_m"], r["p99_tilt_deg"],
                 r["frac_above_5deg"], r["mean_grade_deg"]))
    if missing:
        print("missing ground truth for: %s" % ", ".join(missing))

    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump({"root": os.path.abspath(args.root), "rows": rows,
                       "missing": missing}, fh, indent=2)
            fh.write("\n")
        print("written %s" % args.json)


if __name__ == "__main__":
    main()
