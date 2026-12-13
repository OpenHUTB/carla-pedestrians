#!/usr/bin/env python3
"""Audit the loop-gate records quoted in Section 3.9.

Reads gate_audit.json, checks that the stored similarity and inlier share
separate the accepted candidates from the geometry rejections, and reports
the stored size of a record and the time to replay one decision.

Run from neuro/kbs:  python record_audit.py
"""

import json
import statistics
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
RECORDS = HERE / "gate_audit.json"
INLIER_FLOOR = 0.30
FRAME_GAP_MIN = 300
REPEATS = 200000


def replay(rec):
    """Apply the gate terms that the stored record carries."""
    ok = (
        rec["sim"] >= rec["first_tau"]
        and rec["inlier_ratio"] >= INLIER_FLOOR
        and rec["frame_gap"] >= FRAME_GAP_MIN
    )
    return "accept" if ok else "reject(geom)"


def main():
    data = json.loads(RECORDS.read_text(encoding="utf-8"))
    recs = data["records"]

    verdicts = [r["verdict"] for r in recs]
    accepted = sum(1 for v in verdicts if v == "accept")
    rejected = len(verdicts) - accepted
    reproduced = sum(1 for r in recs if replay(r) == r["verdict"])

    sizes = [len(json.dumps(r, separators=(",", ":")).encode()) for r in recs]

    t0 = time.perf_counter()
    for i in range(REPEATS):
        replay(recs[i % len(recs)])
    us = (time.perf_counter() - t0) / REPEATS * 1e6

    print(f"records            {len(recs)}")
    print(f"accepted/rejected  {accepted}/{rejected}")
    print(f"verdicts reproduced {reproduced}/{len(recs)}")
    print(f"fields per record  {len(recs[0])}")
    print(f"bytes per record   mean {statistics.mean(sizes):.1f} "
          f"(min {min(sizes)}, max {max(sizes)})")
    print(f"replay time        {us:.2f} us/decision (Python)")


if __name__ == "__main__":
    main()
