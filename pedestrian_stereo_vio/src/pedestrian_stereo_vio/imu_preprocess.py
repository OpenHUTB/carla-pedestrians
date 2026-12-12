"""Frozen midpoint gyro integration and time coverage; no truth or file IO."""
import math
import numpy as np


def exp_so3(vector):
    x, y, z = vector
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    theta = np.linalg.norm(vector)
    return np.eye(3) + np.sinc(theta / np.pi) * skew + .5 * np.sinc(theta / (2 * np.pi))**2 * (skew @ skew)

def integrate_window(times, gyro, start, end, span):
    lo, hi = span
    t = times[lo:hi+1]
    w = gyro[lo:hi+1]
    interior = t[(t > start) & (t < end)]
    grid = np.concatenate(([start], interior, [end]))
    rates = np.column_stack([np.interp(grid, t, w[:, axis]) for axis in range(3)])
    delta = np.eye(3)
    for dt, left, right in zip(np.diff(grid), rates, rates[1:]):
        delta = delta @ exp_so3(dt * (left + right) / 2.)
    return delta, len(grid) - 1


def window_bounds(times, start, end, max_gap):
    if not math.isfinite(start) or not math.isfinite(end) or start >= end:
        return None, 'invalid_camera_interval'
    a = int(np.searchsorted(times, start, side='right')) - 1
    b = int(np.searchsorted(times, end, side='left'))
    if a < 0 or b >= len(times):
        return None, 'unbracketed_camera_interval'
    if np.any(np.diff(times[a:b + 1]) > max_gap):
        return None, 'imu_gap_exceeds_frozen_limit'
    return (a, b), None
