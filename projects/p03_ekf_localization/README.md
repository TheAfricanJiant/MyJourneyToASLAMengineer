# P03 — EKF localization with known landmarks

**Theory:** L4 (`slam04`), PR ch. 3.2–3.3, 7.4; `murphy-gaussians.pdf`. Sheet 3 (derive the Jacobians on paper first!).
**Builds on:** P01, P02. **Replaces:** the heuristic `7_dead_reckoning_heuristic_belief.py` from the archive, now done properly. **Feeds into:** P03b, P04, P05, P07.

## Build
- Warm-up: linear **Kalman filter** for a 1D constant-velocity target. Check that the predict and update equations match the slides.
- `robolab/filters/ekf.py`: EKF with state `[x, y, θ]`, odometry motion model, range-bearing measurement model.
  - Write the Jacobians G (motion) and H (measurement) yourself and **verify them numerically** with finite differences (a test in `tests/`).
- `robolab/metrics.py` (reused all the way to P13):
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

[← P02](../p02_simulator_bayes/README.md) · [Roadmap](../../README.md) · [Next: P03b →](../p03b_ekf_on_gazebo_bags/README.md)
