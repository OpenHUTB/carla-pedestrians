#!/usr/bin/env python3
"""Figure: where a loop candidate's similarity comes from (KBS, P4).

(a) vertical profile of the row-mean token cosine, row 0 at the top of the frame
    to row 27 at the bottom;
(b) the 28 x 37 patch cosine map for one true and one false edge on a shared
    colour scale, with the share of patch pairs above 0.9 in each title.

Reads the cached patch features written by ../p4_patch_probe2.py.
"""
import json
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
KBS = os.path.dirname(HERE)
CACHE = os.path.join(KBS, 'p4_patch_feats.npz')

plt.rcParams.update({
    'font.family': 'serif',
    'font.serif': ['Times New Roman', 'DejaVu Serif'],
    'mathtext.fontset': 'stix',
    'font.size': 7,
    'axes.linewidth': 0.6,
    'xtick.major.width': 0.5,
    'ytick.major.width': 0.5,
})

SERIES = [
    ('KITTI07Data_IMU_Fusion', 1065, 7, 'true revisit, 07', '#1a6b3c', '-', 1.5),
    ('KITTI09Data_IMU_Fusion', 1582, 9, 'true revisit, 09 (held out)', '#2f7fb5', '-', 1.2),
    ('KITTI07Data_IMU_Fusion', 1048, 2, 'near revisit, 4.5 m', '#c98a12', '--', 1.0),
    ('KITTI07Data_IMU_Fusion', 1101, 148, 'false edge, 73.8 m', '#a3231f', '-', 1.0),
    ('KITTI07Data_IMU_Fusion', 954, 189, 'false edge, 116.6 m', '#7a2b6b', ':', 1.1),
]


def unit(a):
    a = a.astype(np.float32)
    return a / (np.linalg.norm(a) + 1e-12)


def patch_map(A, B):
    An = A / (np.linalg.norm(A, axis=-1, keepdims=True) + 1e-12)
    Bn = B / (np.linalg.norm(B, axis=-1, keepdims=True) + 1e-12)
    return (An * Bn).sum(-1)


def row_profile(A, B):
    return np.array([float(unit(A[r].mean(0)) @ unit(B[r].mean(0))) for r in range(A.shape[0])])


def main():
    z = np.load(CACHE)

    fig = plt.figure(figsize=(5.42, 2.80))
    gs = fig.add_gridspec(2, 3, width_ratios=[1.25, 1.0, 0.035],
                          height_ratios=[1.0, 1.0],
                          left=0.085, right=0.935, top=0.90, bottom=0.265,
                          wspace=0.26, hspace=0.42)

    ax = fig.add_subplot(gs[:, 0])
    ax.axvspan(-0.8, 7.5, color='0.93', lw=0)
    ax.axvspan(19.5, 27.8, color='0.93', lw=0)
    ax.text(3.4, 0.727, 'sky / roofline', ha='center', va='bottom', fontsize=5.4, color='0.4')
    ax.text(23.6, 0.727, 'road', ha='center', va='bottom', fontsize=5.4, color='0.4')

    for setname, t, j, label, color, ls, lw in SERIES:
        prof = row_profile(z[f'{setname}:{t - 1}'], z[f'{setname}:{j - 1}'])
        ax.plot(np.arange(28), prof, ls=ls, lw=lw, color=color, label=label,
                marker='o', ms=1.3, mfc=color, mec='none')
    ax.set_xlim(-0.8, 27.8)
    ax.set_ylim(0.72, 1.005)
    ax.set_yticks([0.75, 0.80, 0.85, 0.90, 0.95, 1.00])
    ax.set_xlabel('patch row  (0 = top of frame, 27 = bottom)', fontsize=6.5)
    ax.set_ylabel('cosine of row-mean token', fontsize=6.5)
    ax.tick_params(labelsize=6, length=2)
    
    ax.text(-0.03, 1.05, '(a)', transform=ax.transAxes, fontsize=7.5, fontweight='bold')

    pairs = [('true  1065$\\to$7', 1065, 7), ('false  1101$\\to$148', 1101, 148)]
    maps = [patch_map(z[f'KITTI07Data_IMU_Fusion:{t - 1}'],
                      z[f'KITTI07Data_IMU_Fusion:{j - 1}']) for _, t, j in pairs]
    vmin, vmax = 0.3, 1.0
    im = None
    for k, ((label, t, j), P) in enumerate(zip(pairs, maps)):
        axb = fig.add_subplot(gs[k, 1])
        im = axb.imshow(P, cmap='viridis', vmin=vmin, vmax=vmax, aspect='auto',
                        interpolation='nearest')
        axb.set_title(f'{label}   {float((P > 0.9).mean()) * 100:.0f}\\% of patches $>0.9$',
                      fontsize=5.6, pad=2.5)
        axb.set_xticks([0, 18, 36])
        axb.set_xticklabels(['0', '18', '36'], fontsize=5.5)
        axb.set_yticks([0, 13, 27])
        axb.set_yticklabels(['0', '13', '27'], fontsize=5.5)
        axb.tick_params(length=1.8, width=0.5, pad=1.5)
        axb.set_ylabel('patch row', fontsize=6)
    handles, labels = ax.get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=3, fontsize=5.2, frameon=False,
               handlelength=1.5, columnspacing=1.6, bbox_to_anchor=(0.5, 0.004))
    cax = fig.add_subplot(gs[:, 2])
    cb = fig.colorbar(im, cax=cax)
    cb.ax.tick_params(labelsize=5.2, length=1.8, width=0.5, pad=1.5)
    cb.set_label('patch cosine', fontsize=5.8, labelpad=2)
    fig.text(0.545, 0.955, '(b)', fontsize=7.5, fontweight='bold')

    out = os.path.join(KBS, 'fig', 'patch_agreement.pdf')
    fig.savefig(out, dpi=400)
    fig.savefig(out.replace('.pdf', '.png'), dpi=220)
    print('wrote', out)

    rows = json.load(open(os.path.join(KBS, 'p4_patch_probe.json')))
    for r in rows:
        print(f"{r['seq']} {r['t']}->{r['j']}: pooled {r['global_pool']:.3f} "
              f"frac>0.9 {r['frac_gt_09']*100:.1f}% p90 {r['patch_p90']:.3f}")


if __name__ == '__main__':
    main()
