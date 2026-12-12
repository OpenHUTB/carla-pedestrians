# Limitations and negative evidence

Implementation readiness is not an accuracy PASS. Prototype status remains IMU_PROTECTION_V2_NOT_ACCEPTED. turn/damped oscillation worsened from B0.3192695164deg to protected0.3226014965deg. The nine hold/recovery parameter combinations yielded V2_PARAMETER_SWEEP_NO_PASS. These failures remain retained in experiments/HISTORICAL_RESULTS.json and all original locations.

NORMAL thresholds are calibrated and tested on the same three seed0 trajectories. They do not establish held-out specificity, independent human-motion generalization, or real wearable IMU performance. The injected shocks, decaying oscillation and pulse noise are bounded synthetic data. Normal high-frequency physical motion may resemble sensor degradation. Median adaptation can leave plateau gaps or end protection before a weak decayed tail.

Protective EMA recovery is a distinct non-normal state. On final recovery the algorithm copies B absolute rotation, so inactive equivalence does not imply adjacent-frame continuity. Logs retain both commanded and realized increments and reanchoring discrepancy. No smoothing is added to conceal it. Current work targets rotation only, keeps visual XYZ, and claims no extra position/ATE benefit, bias estimation, acceleration fusion or complete deployable VIO/NLM system. No truth enters algorithm decisions.
