# Pedestrian stereo / gyro quality-weighted rotation experiments

This is the separately uploadable copy of the previous release. The implementation and compact result tables/figures are retained; original data and private deployment paths are omitted. See provenance/ for original release documentation and digests, and SOURCE_FUNCTION_PROVENANCE.json for actual source functions.

B uses temporal/PnP visual support q_v and causal high-frequency gyro quality q_g. Target gyro weight is clip(q_g/(q_g+q_v),0.1,0.9), EMA beta0.25. IMU gate entry/recovery thresholds are2.5/2.0 with two completed windows. Rotation disagreement is used only in SO(3) interpolation, not to select weights.

Reported improvements primarily concern rotation. All methods retain the frozen visual XYZ; identical ATE is not additional position accuracy. Seed repeats represent the same route's noise/RNG repetitions, not independent human trajectories. Prior IMU-degradation failures and fast-oscillation counterexamples remain limitations. Raw PNG, full IMU/truth, state arrays, full runs and retry logs are not included.

Use Python3.12 and requirements.txt (no automatic installation). From this directory:

```bash
python -B -m unittest discover -s tests -v
python -B scripts/check_release.py --require-manifest
```

The scripts/ entries accept explicit paths through CLI arguments. Algorithms never receive evaluation truth; evaluation requires frozen input/output hashes first. This module has no import dependency on the sibling brain_inspired_v2 directory. See RELEASE_CHECK_REPORT.md for checks of this copied package.

LICENSE retains the original provenance-pending notice. This bundle does not grant a new license; technical readiness is distinct from authorization for public redistribution.
