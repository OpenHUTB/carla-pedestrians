#!/usr/bin/env python3
"""P4-A probe: region-wise cosine on the DINOv2-S patch grid (KBS, advisor request).

For each candidate loop edge (frame t matched to frame j) we take the patch
tokens of both frames (28 x 37 grid, 384-d), split the grid into three
horizontal bands, and report the cosine of the band means next to the cosine of
the globally pooled descriptor that the deployed gate actually thresholds.

Bands follow the plan: rows 0-7 sky/roofline, 8-19 facade/structure,
20-27 road/foreground.
"""
import os
import sys
import json

import cv2
import numpy as np
import torch
from transformers import AutoModel

os.environ.setdefault('HF_ENDPOINT', 'https://hf-mirror.com')
os.environ.setdefault('HF_HUB_OFFLINE', '1')

D = '../data/01_NeuroSLAM_Datasets/KITTI07Data_IMU_Fusion'
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)
BANDS = [('top', 0, 8), ('mid', 8, 20), ('bot', 20, 28)]

# 1-based frame ids as they appear in the manuscript; converted to 0-based below.
EDGES = [
    (1065, 7, 'true', 1.0),
    (1048, 2, 'borderline', 4.5),
    (1101, 148, 'false', 73.8),
    (954, 189, 'false', 116.6),
]


def load_frame(i):
    p = os.path.join(D, f'{i:06d}.png')
    img = cv2.imread(p, cv2.IMREAD_COLOR)
    if img is None:
        raise SystemExit(f'missing frame {p}')
    img = cv2.resize(img, (518, 392), interpolation=cv2.INTER_AREA)
    rgb = img[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
    return (rgb - MEAN[:, None, None]) / STD[:, None, None]


def main():
    model = AutoModel.from_pretrained('facebook/dinov2-small').eval()
    for p_ in model.parameters():
        p_.requires_grad_(False)

    frames = sorted({i - 1 for e in EDGES for i in e[:2]})
    feats = {}
    for f in frames:
        x = torch.from_numpy(load_frame(f))[None]
        with torch.no_grad():
            h = model(x).last_hidden_state[0]
        tok = h[1:].numpy()                      # drop CLS
        if tok.shape[0] != 28 * 37:
            raise SystemExit(f'unexpected token count {tok.shape}')
        tok = tok.reshape(28, 37, -1)
        feats[f] = tok
        print(f'frame {f}: {tok.shape}', flush=True)

    def cos(a, b):
        a = a.ravel().astype(np.float64)
        b = b.ravel().astype(np.float64)
        return float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)))

    rows = []
    for t1, j1, kind, resid in EDGES:
        t, j = t1 - 1, j1 - 1
        A, B = feats[t], feats[j]
        rec = dict(t=t1, j=j1, kind=kind, residual_m=resid,
                   global_pool=cos(A.mean(0).mean(0), B.mean(0).mean(0)))
        for name, r0, r1 in BANDS:
            rec[name] = cos(A[r0:r1].mean(0).mean(0), B[r0:r1].mean(0).mean(0))
        rec['mid_minus_global'] = rec['mid'] - rec['global_pool']
        rows.append(rec)
        print(f"{kind:10s} {t1}->{j1}  global {rec['global_pool']:.3f}  "
              f"top {rec['top']:.3f}  mid {rec['mid']:.3f}  bot {rec['bot']:.3f}", flush=True)

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'p4_patch_probe.json')
    with open(out, 'w') as fh:
        json.dump(rows, fh, indent=1)
    print('wrote', out)


if __name__ == '__main__':
    main()
