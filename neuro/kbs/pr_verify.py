#!/usr/bin/env python3
"""Geometric verification for loop candidates (KBS P1).

Recipe fixed to the one reported in the manuscript (Sec. "Gate Sensitivity"):
ORB with 3000 features per frame, the 400 strongest raw matches (no ratio
test -- with a ratio test the match set shrinks to ~15 points and RANSAC then
fits almost anything, which is why the reported denominators are 400),
fundamental matrix with a 3-pixel RANSAC threshold. Inlier ratio = inliers/400.
"""
import os
import sys

import cv2
import numpy as np

D = '../data/01_NeuroSLAM_Datasets'
SETS = {
    'Town05Data_IMU_Fusion_orig': dict(pad=4, base=1),
    'Town03Data_IMU_Fusion': dict(pad=4, base=1),
    'Town07Data_IMU_Fusion': dict(pad=4, base=1),
    'Town10HDData_IMU_Fusion': dict(pad=4, base=1),
    'KITTI07Data_IMU_Fusion': dict(pad=6, base=0),
    'KITTI09Data_IMU_Fusion': dict(pad=6, base=0),
}

N_FEATURES = 3000
N_MATCH = 400
RANSAC_PX = 3.0
MIN_RATIO = 0.30

_orb = cv2.ORB_create(nfeatures=N_FEATURES)
_CACHE = {}


def _img_path(sub, i, cfg):
    return os.path.join(sub, f"{cfg['base'] + i:0{cfg['pad']}d}.png")


def feats(sub, i, cfg):
    key = (sub, i)
    if key not in _CACHE:
        g = cv2.imread(_img_path(sub, i, cfg), cv2.IMREAD_GRAYSCALE)
        if g is None:
            _CACHE[key] = (None, None)
        else:
            _CACHE[key] = _orb.detectAndCompute(g, None)
    return _CACHE[key]


def verify(sub, j, i, cfg):
    """Return (ratio, n_inliers, n_used). ratio is 0.0 when undecidable."""
    kpj, desj = feats(sub, j, cfg)
    kpi, desi = feats(sub, i, cfg)
    if desj is None or desi is None or len(desj) < 30 or len(desi) < 30:
        return 0.0, 0, 0
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    mm = bf.match(desj, desi)
    if len(mm) < 8:
        return 0.0, 0, len(mm)
    mm = sorted(mm, key=lambda m: m.distance)[:N_MATCH]
    pj = np.float32([kpj[m.queryIdx].pt for m in mm])
    pi = np.float32([kpi[m.trainIdx].pt for m in mm])
    F, mask = cv2.findFundamentalMat(pj, pi, cv2.FM_RANSAC, RANSAC_PX, 0.999)
    if F is None or mask is None:
        return 0.0, 0, len(mm)
    n_in = int(mask.sum())
    return n_in / len(mm), n_in, len(mm)


def load_gt(sub):
    with open(os.path.join(sub, 'ground_truth.txt')) as f:
        f.readline()
        a = np.loadtxt(f, delimiter=',', usecols=(1, 2, 3))
    arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(a, axis=0), axis=1))])
    return a, arc


def merge_pairs(pairs, gap=30):
    ev = []
    for j, i in sorted(pairs):
        if ev and i - ev[-1][1] <= gap and j - ev[-1][0] <= gap:
            ev[-1] = (min(ev[-1][0], j), i)
        else:
            ev.append((j, i))
    return ev


def oracle_events(p, arc, R=5.0, darc=50.0, gap=30):
    N = len(p)
    pairs = []
    BLK = 500
    for s in range(0, N, BLK):
        ii = np.arange(s, min(s + BLK, N))
        for j0 in range(0, s, BLK):
            jj = np.arange(j0, min(j0 + BLK, s))
            dd = np.linalg.norm(p[ii, None, :] - p[None, jj, :], axis=2)
            da = arc[ii, None] - arc[None, jj]
            m = (dd < R) & (da > darc)
            r, c = np.nonzero(m)
            pairs += list(zip(jj[c].tolist(), ii[r].tolist()))
    pairs.sort()
    ev = []
    for j, i in pairs:
        if ev and i - ev[-1][1] <= gap and j - ev[-1][0] <= gap:
            ev[-1] = (min(ev[-1][0], j), i)
        else:
            ev.append((j, i))
    return ev


def is_oracle(j, i, oracle, p, tol=10.0):
    return any(np.linalg.norm(p[i] - p[io]) < tol and
               np.linalg.norm(p[j] - p[jo]) < tol for (jo, io) in oracle)


def show(name, pairs, tag=''):
    cfg = SETS[name]
    sub = os.path.join(D, name)
    p, arc = load_gt(sub)
    oracle = oracle_events(p, arc)
    print(f'=== {name} {tag} oracle={len(oracle)} ===')
    print(f'{"j":>5} {"i":>5} {"ratio":>7} {"in/used":>10} {"res_m":>8} {"darc":>7}  oracle')
    for (j, i) in pairs:
        ratio, n_in, n_used = verify(sub, j, i, cfg)
        res = float(np.linalg.norm(p[i] - p[j]))
        print(f'{j:5d} {i:5d} {ratio:7.3f} {n_in:4d}/{n_used:<5d} {res:8.2f} '
              f'{arc[i] - arc[j]:7.1f}  {"TRUE" if is_oracle(j, i, oracle, p) else ""}')


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'check'
    if mode == 'check':
        # The four edges named in the manuscript, written 1-based there -> 0-based here.
        show('KITTI07Data_IMU_Fusion',
             [(6, 1064), (1, 1047), (147, 1100), (188, 953)], tag='manuscript edges')
    elif mode == 'sweep':
        sweep(sys.argv[2] if len(sys.argv) > 2 else 'KITTI07Data_IMU_Fusion')
    else:
        show(mode, [(int(a), int(b)) for a, b in
                    (x.split(':') for x in sys.argv[2:])])


def candidates(sub, tau_lo=0.88, darc=50.0):
    """Best earlier neighbour per frame, merged into one representative per event."""
    emb = np.load(os.path.join(sub, 'slam_results', 'pr_dinov2s.npy'))
    p, arc = load_gt(sub)
    S = emb @ emb.T
    raw = []
    for i in range(len(p)):
        b = int(np.searchsorted(arc, arc[i] - darc, side='right'))
        if b < 50:
            continue
        j = int(np.argmax(S[i, :b]))
        s = float(S[i, j])
        if s >= tau_lo:
            raw.append((j, i, s))
    best = {}
    for (j0, i0) in merge_pairs([(j, i) for (j, i, s) in raw]):
        c = [x for x in raw if abs(x[1] - i0) <= 30 and abs(x[0] - j0) <= 30]
        if c:
            j, i, s = max(c, key=lambda x: x[2])
            best[(j, i)] = s
    return [(j, i, s) for (j, i), s in best.items()], p, arc


def sweep(name, taus=(0.90, 0.92, 0.94, 0.96), min_ratio=MIN_RATIO):
    cfg = SETS[name]
    sub = os.path.join(D, name)
    cands, p, arc = candidates(sub)
    oracle = oracle_events(p, arc)
    print(f'=== {name}  candidates={len(cands)}  oracle={len(oracle)}  '
          f'(candidate-level, no persistence/orientation filter) ===')
    print(f'{"tau":>5} {"acc":>4} {"geom":>5} {"TP":>3} {"FP":>3} {"P%":>6} {"R%":>6}')
    cache = {}
    for tau in taus:
        acc = [(j, i, s) for (j, i, s) in cands if s >= tau]
        kept = []
        for (j, i, s) in acc:
            if (j, i) not in cache:
                cache[(j, i)] = verify(sub, j, i, cfg)[0]
            if cache[(j, i)] >= min_ratio:
                kept.append((j, i, s))
        tp = sum(1 for (j, i, s) in kept if is_oracle(j, i, oracle, p))
        fp = len(kept) - tp
        prec = tp / len(kept) * 100 if kept else float('nan')
        rec = tp / len(oracle) * 100 if oracle else float('nan')
        print(f'{tau:5.2f} {len(acc):4d} {len(kept):5d} {tp:3d} {fp:3d} {prec:6.1f} {rec:6.1f}')
    print('  -- edges at tau=0.92 --')
    for (j, i, s) in sorted([c for c in acc if c[2] >= 0.92], key=lambda x: -x[2]):
        r = cache.get((j, i), float('nan'))
        res = float(np.linalg.norm(p[i] - p[j]))
        print(f'   ({j},{i}) sim={s:.3f} ratio={r:.3f} res={res:.1f}m '
              f'{"TRUE" if is_oracle(j, i, oracle, p) else "false"}')


if __name__ == '__main__':
    main()
