# Build: Information filter + Kalman-family comparison

**Theory:** L7 EIF (`slam07`), L8 SEIF (`slam08`, `Eustice05iros.pdf`), L9 wrap-up (`slam09`). PR ch. 3.5, 12.
**Builds on:** step 03–step 05. **Feeds into:** step 07 (you choose which filter goes to ROS), step 12 (information form = graph SLAM).

## Build
- `robolab/filters/eif.py`: extended information filter for localization (Ω, ξ form).
- Show numerically that EIF ≡ EKF on the same data (up to precision).
- For EKF SLAM state: plot the **information matrix** Ω and observe its near-sparsity vs the dense covariance.

## Write-up (the theory check)
In `2_solutions/`: a table of KF / EKF / UKF / EIF / SEIF: assumptions, cost of
prediction vs correction, when each one wins, failure modes. Fill it with *your own measured numbers* from step 03–step 06.

## Done when
- [ ] EIF == EKF test passes
- [ ] Information-matrix sparsity plot
- [ ] Comparison table written. **Gate:** you can now explain every line of `robot_localization`'s EKF.

[← Back to the checklist](../README.md)
