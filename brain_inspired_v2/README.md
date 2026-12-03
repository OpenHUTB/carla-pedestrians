# Brain-inspired V2: independent short-duration IMU protection extension

This is a new, separately uploadable module. It does not replace or import the sibling package. src/baseline_b.py is a byte-identical copy of the unchanged old-B algorithm. V2 retains the old visual quality and base weight calculation, and adds raw-gyro local-median residual / abnormal-ratio protection only. It does not substitute a new visual quality mapping.

Two consecutive score windows enter and recover. Protective EMA beta0.25, maximum correction0.25, gyro weight bounds[0.1,0.9]. Normal output directly copies B alpha, relative/cumulative rotations and baseline EMA state. Recovery EMA is a separate state; final reanchoring can introduce a boundary discontinuity. No visual XYZ is re-estimated.

With Python3.12 and NumPy2.2.6, from this directory:

```bash
python -B -m unittest discover -s tests -v
```

The portable suite contains24 self-contained synthetic tests. The source package's25 tests included one12-case saved-prototype regression; its raw-array fixtures and generated test trajectories are intentionally excluded. Historical source results are labeled in experiments/. Current portable results are TEST_RESULT.json and TEST_LOG.txt. No algorithm or frozen config was changed for packaging.

Truth-free API: src.v2_fusion.compose_v2 consumes body-relative visual/gyro increments, actual timestamps, unchanged B quality observations, raw gyro and explicitly frozen thresholds. See DESIGN_V2.md. Camera/body conversion and midpoint integration are caller-side frozen adapters, not recomputed here. No ground truth or source-generation bias enters the algorithm.

Important limitations: V2 is not a general replacement for B. turn/damped oscillation degraded in validation; the hold/recovery sweep produced no acceptable candidate. Keep these negative results in experiments/HISTORICAL_RESULTS.json. Synthetic shocks do not establish real wearable performance or independent-human generalization. Raw data, truth and full experiment outputs are not submitted. Fixed visual XYZ means no extra ATE/position gain.

Per-scene thresholds are validation-specific, not an instruction to reuse thresholds on unseen sensors. No dependencies are installed by the package. LICENSE is the inherited provenance-pending notice, not a new redistribution grant.
