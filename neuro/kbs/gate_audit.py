#!/usr/bin/env python3
"""P3 / Table A: one auditable record per loop candidate.

Every candidate the deployed gate ever proposes on the two real sequences is
written out with the fields the paper's memory-layer interface promises:

  sim            pooled DINOv2-S cosine that the similarity gate thresholds
  inlier_ratio   ORB inlier share from the geometric check (pr_verify recipe)
  residual_m     geometric residual of the pair against ground truth
  yaw_diff_deg   heading difference of the pair
  frame_gap      separation in frames
  patch_gt_09    share of the 28x37 patch pairs above 0.9 (the P4 statistic)
  verdict        accept / reject(geom) at the reported working point

Output: gate_audit.json, meant to travel with the submission as the artifact
behind Table A.
"""
import os
import json

import numpy as np
import cv2
import torch
from transformers import AutoModel

import pr_verify

os.environ.setdefault('HF_ENDPOINT', 'https://hf-mirror.com')
os.environ.setdefault('HF_HUB_OFFLINE', '1')

D = '../data/01_NeuroSLAM_Datasets'
HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(HERE, 'p4_patch_feats.npz')
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)
TAU = 0.94
MIN_RATIO = 0.30

# (set, t, j, tau it first appears at, note) -- 1-based frames as in the paper.
EDGES = [
    ('KITTI07Data_IMU_Fusion', 1065, 7, 0.94, 'main-run edge, start-region revisit'),
    ('KITTI07Data_IMU_Fusion', 1048, 2, 0.92, 'borderline edge, near-revisit of the start'),
    ('KITTI07Data_IMU_Fusion', 1101, 148, 0.92, 'wrong stretch of road'),
    ('KITTI07Data_IMU_Fusion', 954, 189, 0.90, 'wrong stretch of road'),
    ('KITTI07Data_IMU_Fusion', 1043, 7, 0.90, 'start-region revisit kept by geometry'),
    ('KITTI07Data_IMU_Fusion', 1094, 149, 0.90, 'wrong stretch of road'),
    ('KITTI09Data_IMU_Fusion', 1582, 9, 0.94, 'held-out sequence, single accepted edge'),
]


def patch_feats(need):
    z = np.load(CACHE) if os.path.exists(CACHE) else None
    have = {k: z[k] for k in z.files} if z is not None else {}
    todo = [k for k in need if k not in have]
    if todo:
        model = AutoModel.from_pretrained('facebook/dinov2-small').eval()
        for p_ in model.parameters():
            p_.requires_grad_(False)
        for k in todo:
            setname, i = k.split(':')
            cfg = pr_verify.SETS[setname]
            p = os.path.join(D, setname, f"{cfg['base'] + int(i):0{cfg['pad']}d}.png")
            img = cv2.imread(p, cv2.IMREAD_COLOR)
            img = cv2.resize(img, (518, 392), interpolation=cv2.INTER_AREA)
            rgb = img[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
            x = ((rgb - MEAN[:, None, None]) / STD[:, None, None])[None]
            with torch.no_grad():
                h = model(torch.from_numpy(x)).last_hidden_state[0]
            have[k] = h[1:].numpy().reshape(28, 37, -1).astype(np.float32)
            print('encoded', k, flush=True)
        np.savez_compressed(CACHE, **have)
    return {k: have[k] for k in need}


def main():
    keys = {f'{e[0]}:{e[1] - 1}' for e in EDGES} | {f'{e[0]}:{e[2] - 1}' for e in EDGES}
    feats = patch_feats(sorted(keys))

    records = []
    for setname, t1, j1, tau0, note in EDGES:
        cfg = pr_verify.SETS[setname]
        sub = os.path.join(D, setname)
        p, arc = pr_verify.load_gt(sub)
        t, j = t1 - 1, j1 - 1

        ratio, n_in, n_used = pr_verify.verify(sub, j, t, cfg)

        emb_path = os.path.join(sub, 'slam_results',
                                'pr_dinov2s_ft.npy' if setname.startswith('KITTI07') else 'pr_dinov2s.npy')
        emb = np.load(emb_path)
        a = emb[t].astype(np.float64)
        b = emb[j].astype(np.float64)
        sim = float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)))

        A = feats[f'{setname}:{t}']
        B = feats[f'{setname}:{j}']
        An = A / (np.linalg.norm(A, axis=-1, keepdims=True) + 1e-12)
        Bn = B / (np.linalg.norm(B, axis=-1, keepdims=True) + 1e-12)
        patch = (An * Bn).sum(-1)

        gt = np.loadtxt(os.path.join(sub, 'ground_truth.txt'), delimiter=',', skiprows=1)[:, 1:]
        dyaw = float(np.degrees(np.arctan2(np.sin(gt[t, 5] - gt[j, 5]), np.cos(gt[t, 5] - gt[j, 5]))))

        rec = dict(
            seq=setname.split('Data')[0], t=t1, j=j1, first_tau=tau0, note=note,
            sim=round(sim, 3),
            inlier_ratio=round(float(ratio), 3),
            n_inliers=int(n_in), n_used=int(n_used),
            residual_m=round(float(np.linalg.norm(p[t] - p[j])), 2),
            yaw_diff_deg=round(dyaw, 1),
            frame_gap=int(t1 - j1),
            arc_gap_m=round(float(arc[t] - arc[j]), 1),
            patch_gt_09=round(float((patch > 0.9).mean()), 3),
        )
        rec['verdict'] = 'accept' if rec['inlier_ratio'] >= MIN_RATIO else 'reject(geom)'
        records.append(rec)
        print(f"{rec['seq']:>8s} {t1:5d}->{j1:<5d} sim {rec['sim']:.3f}  "
              f"geom {rec['inlier_ratio']:.3f} ({n_in}/{n_used})  res {rec['residual_m']:6.1f}  "
              f"yaw {rec['yaw_diff_deg']:6.1f}  gap {rec['frame_gap']:5d}  "
              f"patch>0.9 {rec['patch_gt_09']*100:5.1f}%  {rec['verdict']}", flush=True)

    out = os.path.join(HERE, 'gate_audit.json')
    with open(out, 'w') as fh:
        json.dump(dict(thresholds=dict(sim=TAU, inlier_ratio=MIN_RATIO), records=records), fh, indent=1)
    print('\nwrote', out)


if __name__ == '__main__':
    main()
