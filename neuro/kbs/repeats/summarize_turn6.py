# -*- coding: utf-8 -*-
"""闭环折返 n=6 汇总 + 配对检验（Wilcoxon signed-rank）。

用法: python summarize_turn6.py
输出: turn_closed_loop_metrics_n6.csv + 控制台表格
"""
import os

import numpy as np
import pandas as pd
import scipy.io as sio
from scipy.stats import wilcoxon

ROOT = os.environ.get('NLM_REPEAT_ROOT', os.path.dirname(os.path.abspath(__file__)))
SKIP = 400
ANCHOR = 500
TAGS = [f'turn_s{i}' for i in range(1, 7)]


def fit(est, gt, scale=True):
    ec, gc = est - est.mean(0), gt - gt.mean(0)
    U, S, Vt = np.linalg.svd(gc.T @ ec)
    d = np.linalg.det(Vt.T @ U.T)
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    s = (S @ np.array([1, 1, d])) / (ec ** 2).sum() if scale else 1.0
    return s, R, gt.mean(0) - s * (est.mean(0) @ R)


def metrics(est, gt):
    n = min(len(est), len(gt))
    est, gt = np.asarray(est[:n], float), np.asarray(gt[:n], float)
    a = min(ANCHOR, n)
    s, R, t = fit(est[:a], gt[:a])
    ea = s * (est @ R) + t
    err = np.linalg.norm(ea - gt, axis=1)
    s3, R3, t3 = fit(est[:a], gt[:a], False)
    ea3 = est @ R3 + t3
    err3 = np.linalg.norm(ea3 - gt, axis=1)
    return dict(anc_term=float(err[-1]), anc_rmse=float(np.sqrt((err ** 2).mean())),
                anc_med=float(np.median(err)), anc_p90=float(np.percentile(err, 90)),
                anc_max=float(err.max()), se3_term=float(err3[-1]),
                se3_rmse=float(np.sqrt((err3 ** 2).mean())), s=float(s))


def path_len(a):
    return float(np.linalg.norm(np.diff(a, axis=0), axis=1).sum())


rows = []
for tag in TAGS:
    src = os.path.join(ROOT, 'turn_runs', tag)
    dst = os.path.join(ROOT, 'nlm_data', tag)
    res = os.path.join(dst, 'slam_results_scale_nlm')
    gt = pd.read_csv(os.path.join(src, 'ground_truth.txt'))[['pos_x', 'pos_y', 'pos_z']].values[SKIP:]
    L = path_len(gt)
    items = []
    p = os.path.join(src, 'fusion_pose.txt')
    if os.path.exists(p):
        items.append(('EKF', pd.read_csv(p)[['pos_x', 'pos_y', 'pos_z']].values[SKIP:]))
    p = os.path.join(dst, 'fusion_pose.txt')
    if os.path.exists(p):
        items.append(('EKF+scale', pd.read_csv(p)[['pos_x', 'pos_y', 'pos_z']].values[SKIP:]))
    p = os.path.join(res, 'traj_s2off.mat')
    if os.path.exists(p):
        items.append(('NLM(S2off)', np.array(sio.loadmat(p)['exp_trajectory'], float)[SKIP:]))
    p = os.path.join(res, 'traj_s2on.mat')
    if os.path.exists(p):
        items.append(('NLM(S2on)', np.array(sio.loadmat(p)['exp_trajectory'], float)[SKIP:]))
    for name, est in items:
        m = metrics(est, gt)
        m.update(tag=tag, method=name, gt_path=L, drift_pct=100.0 * m['anc_term'] / L)
        rows.append(m)

df = pd.DataFrame(rows)
cols = ['tag', 'method', 'gt_path', 'anc_term', 'drift_pct', 'anc_rmse', 'anc_med',
        'anc_p90', 'anc_max', 'se3_term', 'se3_rmse', 's']
df = df[cols]
out = os.path.join(ROOT, 'turn_closed_loop_metrics_n6.csv')
df.to_csv(out, index=False, encoding='utf-8-sig')
pd.set_option('display.width', 220)
print(df.to_string(index=False, float_format=lambda x: f'{x:.2f}'))

n = len(TAGS)
print(f'\n=== 汇总 (mean ± sd, n={n}) ===')
g = df.groupby('method').agg(
    term_mean=('anc_term', 'mean'), term_std=('anc_term', 'std'),
    term_med=('anc_term', 'median'),
    rmse_mean=('anc_rmse', 'mean'), rmse_std=('anc_rmse', 'std'),
    drift_mean=('drift_pct', 'mean'), drift_std=('drift_pct', 'std'),
    se3_mean=('se3_term', 'mean'), se3_std=('se3_term', 'std'))
print(g.round(2).to_string())

piv = df.pivot(index='tag', columns='method', values='anc_term')
print('\n=== 配对 (逐次, 终端锚定误差 m) ===')
print(piv.round(2).to_string())

for a, b in [('EKF', 'NLM(S2on)'), ('EKF+scale', 'NLM(S2on)'), ('EKF+scale', 'NLM(S2off)')]:
    if a in piv and b in piv:
        d = (piv[b] - piv[a]).dropna()
        try:
            st = wilcoxon(d.values, alternative='less')
            p = st.pvalue
        except Exception:
            p = float('nan')
        print(f'\n{b} vs {a}: 差值 mean {d.mean():+.2f} ± {d.std(ddof=1):.2f} m '
              f'(每回次 {", ".join(f"{v:+.1f}" for v in d)}); '
              f'更好 {int((d < 0).sum())}/{len(d)}; Wilcoxon one-sided p={p:.4g}')

if 'EKF' in piv and 'NLM(S2on)' in piv:
    rec = (piv['EKF'] / piv['NLM(S2on)']).dropna()
    print(f'\n闭环恢复倍数 EKF/NLM(S2on): ' + ', '.join(f'{v:.1f}x' for v in rec) +
          f'  (中位 {rec.median():.1f}x, 范围 {rec.min():.1f}-{rec.max():.1f}x)')
print('\nsaved', out)
