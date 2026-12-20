#!/usr/bin/env python3
"""P4-A probe (v3): patch-level agreement of every loop candidate the gate sees.

Candidates are the full population the embedding proposes on the two real
sequences at any threshold in 0.90-0.96 (KITTI 07: four edges, KITTI 09: one).
For each edge we report the pooled cosine that the deployed gate thresholds
next to two patch-level statistics:

  frac_gt_09 -- share of the 28 x 37 patch pairs whose cosine exceeds 0.9
  p90        -- 90th percentile of the same patch cosines

plus a 28-row profile (row 0 sky .. row 27 road) so the disagreement can be
located vertically.
"""
import os
import json

import cv2
import numpy as np
import torch
from transformers import AutoModel

os.environ.setdefault('HF_ENDPOINT', 'https://hf-mirror.com')
os.environ.setdefault('HF_HUB_OFFLINE', '1')

D = '../data/01_NeuroSLAM_Datasets'
HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, 'p4_patch_feats.npz')
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)

SETS = {
    'KITTI07Data_IMU_Fusion': dict(pad=6, base=0),
    'KITTI09Data_IMU_Fusion': dict(pad=6, base=0),
}

EDGES = [
    ('KITTI07Data_IMU_Fusion', 1065, 7, 'true', 1.0, 0.973),
    ('KITTI07Data_IMU_Fusion', 1048, 2, 'borderline', 4.5, 0.947),
    ('KITTI07Data_IMU_Fusion', 1101, 148, 'false', 73.8, 0.920),
    ('KITTI07Data_IMU_Fusion', 954, 189, 'false', 116.6, 0.914),
    ('KITTI09Data_IMU_Fusion', 1582, 9, 'true-heldout', 68.4, 0.982),
]


def key(setname, i):
    return f'{setname}:{i}'


def load_frame(setname, i):
    cfg = SETS[setname]
    p = os.path.join(D, setname, f"{cfg['base'] + i:0{cfg['pad']}d}.png")
    img = cv2.imread(p, cv2.IMREAD_COLOR)
    if img is None:
        raise SystemExit(f'missing frame {p}')
    img = cv2.resize(img, (518, 392), interpolation=cv2.INTER_AREA)
    rgb = img[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
    return (rgb - MEAN[:, None, None]) / STD[:, None, None]


def patch_feats():
    need = sorted({key(e[0], e[1] - 1) for e in EDGES} | {key(e[0], e[2] - 1) for e in EDGES})
    z = np.load(CACHE) if os.path.exists(CACHE) else None
    have = {k: z[k] for k in z.files} if z is not None else {}
    todo = [k for k in need if k not in have]
    if todo:
        model = AutoModel.from_pretrained('facebook/dinov2-small').eval()
        for p_ in model.parameters():
            p_.requires_grad_(False)
        for k in todo:
            setname, i = k.split(':')
            with torch.no_grad():
                h = model(torch.from_numpy(load_frame(setname, int(i)))[None]).last_hidden_state[0]
            have[k] = h[1:].numpy().reshape(28, 37, -1).astype(np.float32)
            print('encoded', k, flush=True)
        np.savez_compressed(CACHE, **have)
    return {k: have[k].astype(np.float32) for k in need}


def unit(a):
    a = a.astype(np.float32)
    return a / (np.linalg.norm(a) + 1e-12)


def main():
    feats = patch_feats()
    rows = []
    for setname, t1, j1, kind, resid, sim in EDGES:
        A = feats[key(setname, t1 - 1)]
        B = feats[key(setname, j1 - 1)]
        An = A / (np.linalg.norm(A, axis=-1, keepdims=True) + 1e-12)
        Bn = B / (np.linalg.norm(B, axis=-1, keepdims=True) + 1e-12)
        patch = (An * Bn).sum(-1)
        row = [float(unit(A[r].mean(0)) @ unit(B[r].mean(0))) for r in range(28)]
        rec = dict(seq=setname.split('Data')[0], t=t1, j=j1, kind=kind, residual_m=resid,
                   sim_reported=sim,
                   global_pool=float(unit(A.mean((0, 1))) @ unit(B.mean((0, 1)))),
                   patch_mean=float(patch.mean()),
                   patch_p90=float(np.percentile(patch, 90)),
                   frac_gt_09=float((patch > 0.9).mean()),
                   row_profile=row)
        rows.append(rec)
        print(f"{rec['seq']:>8s} {kind:13s} {t1}->{j1}  pooled {rec['global_pool']:.3f} "
              f"(reported {sim:.3f})  pmean {rec['patch_mean']:.3f}  p90 {rec['patch_p90']:.3f}  "
              f">0.9 {rec['frac_gt_09']*100:5.1f}%", flush=True)

    with open(os.path.join(HERE, 'p4_patch_probe.json'), 'w') as fh:
        json.dump(rows, fh, indent=1)

    print('\nrow profile (0=sky .. 27=road), every other row')
    print(f"{'edge':20s}" + ''.join(f'{i:6d}' for i in range(0, 28, 2)))
    for r in rows:
        tag = f"{r['seq'][-2:]}:{r['t']}->{r['j']}"
        print(f"{tag:20s}" + ''.join(f"{r['row_profile'][i]:6.3f}" for i in range(0, 28, 2)))
    print('\nwrote p4_patch_probe.json')


if __name__ == '__main__':
    main()
