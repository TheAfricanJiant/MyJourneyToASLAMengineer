# P05 — Unscented transform, UKF localization, UKF SLAM

**Theory:** L6 (`slam06`), PR ch. 3.4, `julier_uhlmann_ukf.pdf`. Sheets 5 and 6.
**Builds on:** P03, P04 (same models, no Jacobians). **Feeds into:** P06, P07.

## Build
- `robolab/filters/unscented.py`: sigma points (λ, α, β, κ), weights, unscented transform.
  - Careful: averaging **angles** in the sigma points needs atan2 of mean sin/cos, not a plain mean.
- `robolab/filters/ukf.py`: UKF localization, with the same interface as your EKF so they're swappable.
- UKF SLAM (sheet 6) in Python, reusing P04 data handling.

## Experiments
- Push a Gaussian through polar→cartesian: compare Monte Carlo (truth), linearization (EKF) and UT. Plot all three.
- EKF vs UKF on the simulator with **large heading uncertainty** and low-rate landmarks: RMSE, NEES and runtime.

## Done when
- [ ] UT vs linearization vs Monte Carlo plot
- [ ] EKF vs UKF results table (same seed, same data)

[← P04](../p04_ekf_slam/README.md) · [Roadmap](../../README.md) · [Next: P06 →](../p06_information_filter/README.md)
