#!/usr/bin/env python3
"""tau_sensitivity.py -- how the loop-closure acceptance threshold moves the event set.

The threshold tau of Section 3.8 is one of the hand-set constants, so the paper
owes a sensitivity check. This script answers the part that can be answered from
the released artifacts alone: it re-thresholds the stored, already-fine-tuned
place-recognition features (pr_dinov2s_ft.npy) and reports, for each tau, how
many loop events are accepted, how many of them match a ground-truth revisit,
and how large the ground-truth displacement of an accepted pair is. The final
trajectory error also depends on the relaxation step, which lives in the MATLAB
reference; the event set is what tau controls.

The event-merging and matching rules are copied verbatim from pr_eval_finetuned.py
(oracle_events / merge_pairs / match_events) so the numbers are comparable with
the ones the paper quotes at tau = 0.94.

Usage
    python3 neuro/kbs/src/tau_sensitivity.py --root <bundle>/datasets
"""
import argparse
import json
import os

import numpy as np

DARC = 50.0
TAUS = [0.88, 0.90, 0.92, 0.94, 0.96, 0.98]
SEQ = ["Town05Data_IMU_Fusion", "Town03Data_IMU_Fusion",
       "Town07Data_IMU_Fusion", "Town10HDData_IMU_Fusion"]


def load_gt(sub):
    with open(os.path.join(sub, "ground_truth.txt")) as f:
        f.readline()
        a = np.loadtxt(f, delimiter=",", usecols=(1, 2, 3))
    arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(a, axis=0), axis=1))])
    return a, arc


def oracle_events(p, arc, R=5.0, D_arc=DARC, merge_gap=30):
    N = len(p)
    pairs = []
    BLK = 500
    for s in range(0, N, BLK):
        ii = np.arange(s, min(s + BLK, N))
        for j0 in range(0, s, BLK):
            jj = np.arange(j0, min(j0 + BLK, s))
            d = np.linalg.norm(p[ii, None, :] - p[None, jj, :], axis=2)
            da = arc[ii][:, None] - arc[jj][None, :]
            m = (d < R) & (da > D_arc)
            r, c = np.nonzero(m)
            pairs += list(zip(jj[c].tolist(), ii[r].tolist()))
    pairs.sort()
    ev = []
    for j, i in pairs:
        if ev and i - ev[-1][1] <= merge_gap and j - ev[-1][0] <= merge_gap:
            ev[-1] = (min(ev[-1][0], j), i)
        else:
            ev.append((j, i))
    return ev


def merge_pairs(pairs, merge_gap=30):
    pairs = sorted(pairs)
    ev = []
    for j, i in pairs:
        if ev and i - ev[-1][1] <= merge_gap and j - ev[-1][0] <= merge_gap:
            ev[-1] = (min(ev[-1][0], j), i)
        else:
            ev.append((j, i))
    return ev


def match_events(cand, oracle, p, tol=10.0):
    tp, used = 0, set()
    for (j, i) in cand:
        for m_, (jo, io) in enumerate(oracle):
            if m_ in used:
                continue
            if np.linalg.norm(p[i] - p[io]) < tol and np.linalg.norm(p[j] - p[jo]) < tol:
                tp += 1
                used.add(m_)
                break
    return tp


def run_seq(sub):
    emb = np.load(os.path.join(sub, "slam_results", "pr_dinov2s_ft.npy")).astype(np.float32)
    p, arc = load_gt(sub)
    oracle = oracle_events(p, arc)
    N = len(p)
    S = emb @ emb.T
    cands = []
    for i in range(N):
        b = int(np.searchsorted(arc, arc[i] - DARC, side="right"))
        if b < 50:
            continue
        row = S[i, :b]
        j = int(np.argmax(row))
        s = float(row[j])
        if s > 0.3:
            cands.append((j, i, s))
    out = []
    for tau in TAUS:
        ev = merge_pairs([(j, i) for (j, i, s) in cands if s >= tau])
        tp = match_events(ev, oracle, p)
        dist = [float(np.linalg.norm(p[i] - p[j])) for (j, i) in ev]
        out.append({
            "tau": tau,
            "events": len(ev),
            "tp": tp,
            "fp": len(ev) - tp,
            "median_gt_gap_m": round(float(np.median(dist)), 2) if dist else None,
            "max_gt_gap_m": round(float(np.max(dist)), 1) if dist else None,
        })
    return {"sequence": os.path.basename(sub), "oracle_events": len(oracle),
            "candidates": len(cands), "rows": out}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    allout = []
    for s in SEQ:
        sub = os.path.join(args.root, s)
        if not os.path.exists(os.path.join(sub, "slam_results", "pr_dinov2s_ft.npy")):
            print("skip (no features):", s)
            continue
        r = run_seq(sub)
        allout.append(r)
        print("=== %s  oracle=%d candidates=%d ===" % (r["sequence"], r["oracle_events"], r["candidates"]))
        print("  tau   events  TP   FP   median|dGT|  max|dGT|")
        for row in r["rows"]:
            print("  %.2f  %6d  %3d  %3d   %8.2f   %7.1f"
                  % (row["tau"], row["events"], row["tp"], row["fp"],
                     row["median_gt_gap_m"] or -1, row["max_gt_gap_m"] or -1))
    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(allout, fh, indent=2)
            fh.write("\n")
        print("written", args.json)


if __name__ == "__main__":
    main()
