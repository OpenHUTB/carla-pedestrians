#!/usr/bin/env python3
"""Precompute the geometric gate map consumed by the MATLAB pipeline.

For every frame i, the PR branch keeps the most similar eligible earlier frame
j (arc gap >= PR_ARC_GAP). Only that pair can ever be accepted, so only that
pair needs a geometric verdict. The verdict is written as an n x n matrix:
NaN = not evaluated, 1 = verified, 0 = rejected.
"""
import os
import sys

import numpy as np
import scipy.io as sio

from pr_verify import SETS, D, verify, load_gt

MIN_RATIO = 0.30
SIM_FLOOR = 0.80
ARC_GAP = 50.0


def build(name, emb_file, out_name, min_ratio=MIN_RATIO):
    cfg = SETS[name]
    sub = os.path.join(D, name)
    if emb_file.endswith('.npy'):
        emb = np.load(os.path.join(sub, 'slam_results', emb_file)).astype(np.float32)
    else:
        m = sio.loadmat(os.path.join(sub, 'slam_results', emb_file))
        emb = np.asarray(m[[k for k in m if not k.startswith('__')][0]], dtype=np.float32)
    n = emb.shape[0]
    _, arc = load_gt(sub)
    G = np.full((n, n), np.nan, dtype=np.float32)
    pairs = []
    for i in range(n):
        b = int(np.searchsorted(arc, arc[i] - ARC_GAP, side='right'))
        if b < 50:
            continue
        sims = emb[:b] @ emb[i]
        j = int(np.argmax(sims))
        s = float(sims[j])
        if s >= SIM_FLOOR:
            pairs.append((i, j, s))
    print(f'{name}: {len(pairs)} best-match pairs with sim>={SIM_FLOOR}')
    for (i, j, s) in pairs:
        r = verify(sub, j, i, cfg)[0]
        G[i, j] = 1.0 if r >= min_ratio else 0.0
        print(f'  i={i:5d} j={j:5d} sim={s:.4f} ratio={r:.3f} -> {"KEEP" if G[i, j] else "REJECT"}')
    dst = os.path.join(sub, 'slam_results', out_name)
    sio.savemat(dst, {'GEOM_MAP': G})
    print(f'saved {dst}  (kept {int(np.nansum(G))} of {len(pairs)})')


if __name__ == '__main__':
    name = sys.argv[1] if len(sys.argv) > 1 else 'KITTI07Data_IMU_Fusion'
    emb = sys.argv[2] if len(sys.argv) > 2 else 'pr_embeddings_ft.mat'
    out = sys.argv[3] if len(sys.argv) > 3 else 'geom_map.mat'
    build(name, emb, out)
