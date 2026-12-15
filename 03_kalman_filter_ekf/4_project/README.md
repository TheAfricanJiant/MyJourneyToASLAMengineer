# Build: EKF localization with known landmarks

**Theory:** L4 (`slam04`), PR ch. 3.2–3.3, 7.4; `murphy-gaussians.pdf`. Sheet 3 (derive the Jacobians on paper first!).
**Builds on:** step 01, step 02. **Replaces:** the heuristic `7_dead_reckoning_heuristic_belief.py` from the archive, now done properly. **Feeds into:** step 03 (Gazebo), step 04, step 05, step 07.

## Build
- Warm-up: linear **Kalman filter** for a 1D constant-velocity target. Check that the predict and update equations match the slides.
- `robolab/filters/ekf.py`: EKF with state `[x, y, θ]`, odometry motion model, range-bearing measurement model.
  - Write the Jacobians G (motion) and H (measurement) yourself and **verify them numerically** with finite differences (a test in `tests/`).
- `robolab/metrics.py` (reused all the way to step 13):
  - RMSE position/heading vs ground truth
  - **NEES** (normalized estimation error squared) + 95 % chi² bounds
  - NIS on innovations

## Experiments
- Sweep motion-noise and sensor-noise mis-tuning (×0.1, ×1, ×10): how do RMSE and NEES react?
- Remove landmarks for a stretch: watch the covariance grow, then shrink when they come back.

## Done when
- [ ] Finite-difference Jacobian test passes
- [ ] With correct tuning, average NEES ≈ 3 (state dim) and stays inside the chi² bounds
- [ ] Plot: true vs estimated path with covariance ellipses

[← Back to the checklist](../README.md)
