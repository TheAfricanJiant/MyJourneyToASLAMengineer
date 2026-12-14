# P11 — Least squares: calibrate my robot's odometry

**Theory:** L14 (`slam14`), `imm3215.pdf` (Madsen et al., non-linear LS: Gauss-Newton, Levenberg-Marquardt), `imm3274.pdf` (Matrix Cookbook). Sheet 9 (`odom_calib_framework`).
**Builds on:** P01, P07 (bags with ground truth). **Feeds into:** P12 (same machinery), P13.

## Build
- `robolab/optim/least_squares.py`: generic Gauss-Newton (+ LM damping) with numeric or analytic Jacobians.
- Sheet 9 calibration in Octave, then in Python.
- Apply it to **your TurtleBot bags**: deliberately mis-set the wheel radius/separation in simulation,
  estimate the correction from ground truth, re-run the P07 benchmark → does your EKF improve?

## Done when
- [ ] Calibration recovers injected errors to within a few %
- [ ] Before/after APE for your P07 filter

[← P10](../p10_fastslam/README.md) · [Roadmap](../../README.md) · [Next: P12 →](../p12_graph_slam/README.md)
