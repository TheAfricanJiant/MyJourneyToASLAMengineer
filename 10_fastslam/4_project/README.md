# Build: FastSLAM (landmarks, then grids)

**Theory:** L12 (`slam12`), L13 grid-based FastSLAM (`slam13`), PR ch. 13. Sheet 8 (`fastslam_framework`).
**Builds on:** step 04 (per-landmark EKF), step 09 (particle filter), step 08 (grids). **Feeds into:** step 13 (comparison baseline).

## Build
- FastSLAM 1.0 in Python: each particle has a pose + small 2×2 EKF per landmark.
- Run on the same course data as step 04 and compare with your EKF SLAM.
- Stretch: grid-based FastSLAM (the idea behind gmapping) on Gazebo laser data.

## Done when
- [ ] Sheet 8 plots, then the Python port
- [ ] EKF SLAM vs FastSLAM: accuracy & runtime vs number of landmarks (FastSLAM is O(M log N))

[← Back to the checklist](../README.md)
