# Build: Least squares: calibrate my robot's odometry

**Theory:** L14 (`slam14`), `imm3215.pdf` (Madsen et al., non-linear LS: Gauss-Newton, Levenberg-Marquardt), `imm3274.pdf` (Matrix Cookbook). Sheet 9 (`odom_calib_framework`).
**Builds on:** step 01, step 07 (bags with ground truth). **Feeds into:** step 12 (same machinery), step 13.

## Build
- `robolab/optim/least_squares.py`: generic Gauss-Newton (+ LM damping) with numeric or analytic Jacobians.
- Sheet 9 calibration in Octave, then in Python.
- Apply it to **your TurtleBot bags**: deliberately mis-set the wheel radius/separation in simulation,
  estimate the correction from ground truth, re-run the step 07 benchmark → does your EKF improve?

## Done when
- [ ] Calibration recovers injected errors to within a few %
- [ ] Before/after APE for your step 07 filter

[← Back to the checklist](../README.md)
