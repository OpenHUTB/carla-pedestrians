# V2 implementation: old B plus short-duration IMU protection

This is a protection extension, not a replacement for B. `src/baseline_b.py` is a byte-identical copy of the actual frozen old-B implementation. Its visual quality, causal IMU quality, gate, alpha ratio, EMA and fallback formulas are unchanged.

## Detector
Raw gyro only, right-handed IMU axes, rad/s. A causal51sample per-axis median yields residual norm.20valid residuals yield abnormal_count/20, evaluated every5samples. Two consecutive ratios above threshold enter protection; two normal score windows recover. Per-scene point threshold and ratio threshold are frozen NORMAL-only prototype values, never fitted online or to truth. Calibration is in-sample; a new sensor/scene requires a separate preregistered normal calibration, not borrowed thresholds.

## Protective state
EMA correction c <- c +0.25*(target-c), target0.25 during a raw anomaly and0 during recovery. Recovery decays until c<=1e-4 then clears to exact0. Effective gyro alpha is clip(alpha_B-c,0.1,0.9) while baseline quality and both sensors are available. Old fallback remains exact and receives no extra correction. `gate_state`, `mode=protecting/recovering/normal_copy`, residual, abnormal_ratio, alpha_B, alpha_V2, trigger/recovery times/reasons and distinct baseline/protective EMA states are logged.

## Exact baseline contract
In normal_copy mode, copy B alpha, B precomputed relative rotation, B current cumulative rotation and B EMA state. Do not run a new fusion or accumulate a new rotation. Single-sensor fallback alpha may be0/1 while old internal EMA resets0.5; both states are logged correctly. Active rotations are RH body-relative, applied by right multiplication with old B SO3 blend. XYZ is always the unchanged supplied visual XYZ. No new visual quality replaces old B.

## Interface and tests
`src.v2_fusion.compose_v2` consumes the same truth-free old-B observation arrays plus raw IMU times/gyro and frozen detector thresholds. Visual/gyro increments must already be RH body-relative, with the old actual-time integration/rig adapter; no repeated optical conversion or new integration is performed here. `protect_baseline` can consume independently frozen B arrays. It never reads files or truth. `save_result` refuses existing outputs.

Portable package test entry: `python -B -m unittest discover -s tests -v`. It runs24 self-contained synthetic tests. Raw saved-prototype fixtures are omitted; historical25-test/12-case source evidence remains under experiments/. TEST_LOG.txt and TEST_RESULT.json describe this copied package's current checks. No truth or real frontend is used by these tests.
