# P10 — FastSLAM (landmarks, then grids)

**Theory:** L12 (`slam12`), L13 grid-based FastSLAM (`slam13`), PR ch. 13. Sheet 8 (`fastslam_framework`).
**Builds on:** P04 (per-landmark EKF), P09 (particle filter), P08 (grids). **Feeds into:** P13 (comparison baseline).

## Build
- FastSLAM 1.0 in Python: each particle has a pose + small 2×2 EKF per landmark.
- Run on the same course data as P04 and compare with your EKF SLAM.
- Stretch: grid-based FastSLAM (the idea behind gmapping) on Gazebo laser data.

## Done when
- [ ] Sheet 8 plots, then the Python port
- [ ] EKF SLAM vs FastSLAM: accuracy & runtime vs number of landmarks (FastSLAM is O(M log N))

[← P09](../p09_particle_filter_mcl/README.md) · [Roadmap](../../README.md) · [Next: P11 →](../p11_least_squares_calibration/README.md)
