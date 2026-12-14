# P06 — Information filter + Kalman-family comparison

**Theory:** L7 EIF (`slam07`), L8 SEIF (`slam08`, `Eustice05iros.pdf`), L9 wrap-up (`slam09`). PR ch. 3.5, 12.
**Builds on:** P03–P05. **Feeds into:** P07 (you choose which filter goes to ROS), P12 (information form = graph SLAM).

## Build
- `robolab/filters/eif.py`: extended information filter for localization (Ω, ξ form).
- Show numerically that EIF ≡ EKF on the same data (up to precision).
- For EKF SLAM state: plot the **information matrix** Ω and observe its near-sparsity vs the dense covariance.

## Write-up (the theory check)
In `notes/L09_kf_family.md`: a table of KF / EKF / UKF / EIF / SEIF: assumptions, cost of
prediction vs correction, when each one wins, failure modes. Fill it with *your own measured numbers* from P03–P06.

## Done when
- [ ] EIF == EKF test passes
- [ ] Information-matrix sparsity plot
- [ ] Comparison table written. **Gate:** you can now explain every line of `robot_localization`'s EKF.

[← P05](../p05_ukf/README.md) · [Roadmap](../../README.md) · [Next: ⭐ P07 →](../p07_ros2_filter_benchmark/README.md)
