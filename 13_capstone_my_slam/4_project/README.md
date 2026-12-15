# Build: ⭐ Capstone: my own 2D SLAM + localization stack on ROS 2

**Theory:** L18 robust methods (`slam18`, `olson13ijrr.pdf`), L20 front-ends (`slam20`) + everything before.
**Builds on:** step 07 (odometry fusion + harness), step 08 (grids), step 09 (MCL), step 11 (calibration), step 12 (backend).

## The system
```
wheel odom + IMU ──► my EKF/UKF (step 07) ──► odom → base_link
laser scans ──► front-end: scan matching (ICP) + loop-closure detection (L20)
                       └──► pose graph ──► robust backend (step 12 + L18 kernels) ──► map → odom
optimized poses + scans ──► occupancy grid (step 08) ──► saved map ──► my MCL (step 09) for relocalization
```

## Build
- ICP scan matcher (point-to-point, then point-to-line) for odometry edges.
- Loop closure candidates by distance + scan-matching verification.
- Robust kernels (Huber / Cauchy / max-mixtures) so false loop closures don't wreck the map.
- ROS 2 nodes + one launch file; Gazebo world with loops.

## Benchmark (step 07 harness)
vs `slam_toolbox` (mapping) and `nav2_amcl` (localization): trajectory APE/RPE, map quality
(compare to the Gazebo world), CPU, behaviour with injected false loop closures.

## Stretch
- Port the hot paths to C++ (`rclcpp`) and compare speed.
- Run it on real hardware.

[← Back to the checklist](../README.md)
