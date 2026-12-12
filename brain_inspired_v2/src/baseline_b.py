#!/usr/bin/env python3
"""SO(3) and causal quality-weight reference for the frozen A/B protocol.

This module consumes only arrays and explicit observation records. It has no
file-reading, dataset selection, ground-truth or evaluation entry point.
"""
import math

import numpy as np

VISUAL_FIELDS = ("temporal_matches", "pnp_correspondences", "pnp_inliers", "inlier_ratio")
IMU_FIELDS = {"t_end_s", "score", "available"}
METHODS = ("V", "gyro_only", "A", "B")
WEIGHT_POLICY_FIELDS = {"visual_quality", "imu_quality", "weight", "numerics"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def checked_rotation(value, tolerance):
    r = np.asarray(value, dtype=float)
    require(r.shape == (3, 3) and np.isfinite(r).all(), "Malformed rotation")
    require(np.max(np.abs(r.T @ r - np.eye(3))) <= tolerance and
            abs(float(np.linalg.det(r)) - 1) <= tolerance, "Input not in SO(3)")
    return r


def visual_relative(rotations, tolerance):
    values = [checked_rotation(value, tolerance) for value in rotations]
    return [left.T @ right for left, right in zip(values, values[1:])]


def exp_so3(vector):
    x, y, z = vector
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    theta = float(np.linalg.norm(vector))
    return np.eye(3) + np.sinc(theta / np.pi) * skew + .5 * np.sinc(theta / (2 * np.pi))**2 * (skew @ skew)


def log_so3(delta, pi_guard):
    sine_axis = .5 * np.array([delta[2, 1]-delta[1, 2], delta[0, 2]-delta[2, 0], delta[1, 0]-delta[0, 1]])
    sine = float(np.linalg.norm(sine_axis))
    cosine = float(np.clip((np.trace(delta)-1)/2, -1, 1))
    theta = math.atan2(sine, cosine)
    require(math.pi-theta > pi_guard, "Relative rotation too close to pi")
    return sine_axis if sine < 1e-12 else (theta/sine)*sine_axis


def blend(visual, gyro, alpha, pi_guard):
    require(0 <= alpha <= 1, "Gyro weight outside [0,1]")
    if alpha == 0:
        return visual
    if alpha == 1:
        return gyro
    return visual @ exp_so3(alpha * log_so3(visual.T @ gyro, pi_guard))


def visual_quality(record, policy):
    if record is None:
        return None
    require(set(record) == set(VISUAL_FIELDS), "Visual quality schema mismatch")
    if any(record[key] is None for key in VISUAL_FIELDS):
        return None
    m, n, k, r = (float(record[f]) for f in VISUAL_FIELDS)
    if not all(map(math.isfinite, (m, n, k, r))):
        return None
    require(all(x.is_integer() for x in (m, n, k)) and 0 <= k <= n <= m and 0 <= r <= 1,
            "Inconsistent visual counts or inlier fraction")
    if not n:
        return None
    require(math.isclose(r, k/n, rel_tol=0, abs_tol=policy["ratio_consistency_abs_tolerance"]),
            "Persisted inlier fraction mismatches counts")
    components = []
    for key, value in zip(VISUAL_FIELDS, (m,n,k,r)):
        lo, hi = policy["ranges"][key]
        components.append(float(np.clip((value-lo)/(hi-lo), 0, 1)))
    return max(policy["floor"], math.fsum(components)/len(components))


def imu_quality_series(windows, policy, grid_tolerance):
    rough = False
    enter, recover = 0, 0
    outputs = []
    grid_step = policy["score_window_s"]
    for index, record in enumerate(windows,1):
        require(set(record) == IMU_FIELDS and type(record["available"]) is bool, "IMU quality schema mismatch")
        end = float(record["t_end_s"])
        planned_end = policy["score_grid_start_s"] + index*grid_step
        require(math.isclose(end, planned_end, abs_tol=grid_tolerance, rel_tol=0), "Nonconsecutive IMU quality grid")
        score = record["score"]
        if not record["available"] or score is None or not math.isfinite(float(score)):
            rough, enter, recover = False, 0, 0
            outputs.append((end, None, None, "unavailable"))
            continue
        score = float(score)
        require(score >= 0, "Negative IMU residual score")
        if rough:
            recover = recover+1 if score <= policy["exit_score_at_most"] else 0
            if recover >= policy["exit_windows"]:
                rough, enter, recover = False, 0, 0
        else:
            enter = enter+1 if score >= policy["entry_score_at_least"] else 0
            if enter >= policy["entry_windows"]:
                rough, enter, recover = True, 0, 0
        if rough:
            threshold = policy["entry_score_at_least"]
            value = policy["rough_scale"] * (threshold / max(score, threshold))**2
            q = float(np.clip(value, policy["rough_min"], policy["rough_max"]))
        else:
            q = policy["clear_quality"]
        outputs.append((end, score, q, "rough" if rough else "clear"))
    return outputs


def compose_paths(first_rotation, xyz, visual_deltas, gyro_deltas, timestamps,
                  visual_observations, imu_observations, cfg):
    require(set(cfg) == WEIGHT_POLICY_FIELDS, "Unexpected weight policy fields")
    times = np.asarray(timestamps, dtype=float)
    positions = np.asarray(xyz)
    n = len(times)
    require(times.ndim == 1 and n >= 2 and np.isfinite(times).all() and np.all(np.diff(times)>0),
            "Invalid camera clock")
    require(positions.shape==(n,3) and np.isfinite(positions).all(), "Visual XYZ is missing or malformed")
    require(len(visual_deltas)==len(gyro_deltas)==len(visual_observations)==n-1, "Interval count mismatch")
    numerics = cfg["numerics"]
    tolerance = numerics["rotation_abs_tolerance"]
    pi_guard = numerics["log_pi_guard_rad"]
    initial = checked_rotation(first_rotation, tolerance)
    wp = cfg["weight"]
    ip = cfg["imu_quality"]
    gyro_quality = imu_quality_series(imu_observations, ip, numerics["grid_abs_tolerance_s"])
    next_quality = 0
    current_quality = None
    previous_alpha = wp["initial"]
    rotations = {name: np.empty((n,3,3)) for name in METHODS}
    for sequence in rotations.values():
        sequence[0] = initial
    trace = []
    for i, camera_end in enumerate(times[1:]):
        # t_end is the time the last score window became available. Use no
        # sample from an unfinished window to set its camera-step weight.
        while next_quality < len(gyro_quality) and gyro_quality[next_quality][0] <= camera_end:
            current_quality = gyro_quality[next_quality]
            next_quality += 1
        q_end, score, q_g, hysteresis = current_quality or (None, None, None, "unavailable")
        if q_end is not None and camera_end - q_end >= ip["score_window_s"]:
            q_end, score, q_g, hysteresis = None, None, None, "unavailable"
        q_v = visual_quality(visual_observations[i], cfg["visual_quality"])
        visual = None if visual_deltas[i] is None else checked_rotation(visual_deltas[i], tolerance)
        gyro = None if gyro_deltas[i] is None else checked_rotation(gyro_deltas[i], tolerance)
        require(visual is not None or gyro is not None, "Both rotation inputs unavailable; stop")
        fixed = wp["fixed"]
        target = None
        if visual is None or gyro is None:
            forced = 1. if visual is None else 0.
            effective = dict.fromkeys(METHODS, forced)
            reason = "gyro_only_fallback" if visual is None else "visual_only_fallback"
            previous_alpha = wp["initial"]
        else:
            if q_v is None or q_g is None:
                previous_alpha = wp["missing_quality"]
                reason = "fixed_missing_quality"
            else:
                target = float(np.clip(q_g/(q_g+q_v), wp["min_when_both_usable"], wp["max_when_both_usable"]))
                beta = wp["ema_beta"]
                previous_alpha = previous_alpha + beta*(target-previous_alpha)
                reason = "adaptive_quality"
            effective = {"V":0., "gyro_only":1., "A":fixed, "B":previous_alpha}

        for name, alpha in effective.items():
            if visual is None or gyro is None:
                step = gyro if visual is None else visual
            else:
                step = blend(visual, gyro, alpha, pi_guard)
            rotations[name][i+1] = rotations[name][i] @ step
        trace.append(dict(step=i+1, t_start_s=float(times[i]), t_end_s=float(camera_end),
            imu_quality_end_s=q_end, imu_score=score, imu_state=hysteresis, q_v=q_v, q_g=q_g,
            alpha_B_target=target, alpha_A=effective["A"], alpha_B=effective["B"], reason=reason))
    for values in rotations.values():
        for value in values:
            checked_rotation(value, tolerance)
    outputs = {name: {"rotations": values, "xyz": positions.copy()} for name, values in rotations.items()}
    return outputs, trace
