# ⭐ P13 — Capstone: my own 2D SLAM + localization stack on ROS 2

**Theory:** L18 robust methods (`slam18`, `olson13ijrr.pdf`), L20 front-ends (`slam20`) + everything before.
**Builds on:** P07 (odometry fusion + harness), P08 (grids), P09 (MCL), P11 (calibration), P12 (backend).

## The system
```
wheel odom + IMU ──► my EKF/UKF (P07) ──► odom → base_link
laser scans ──► front-end: scan matching (ICP) + loop-closure detection (L20)
                       └──► pose graph ──► robust backend (P12 + L18 kernels) ──► map → odom
optimized poses + scans ──► occupancy grid (P08) ──► saved map ──► my MCL (P09) for relocalization
```

## Build
- ICP scan matcher (point-to-point, then point-to-line) for odometry edges.
- Loop closure candidates by distance + scan-matching verification.
- Robust kernels (Huber / Cauchy / max-mixtures) so false loop closures don't wreck the map.
- ROS 2 nodes + one launch file; Gazebo world with loops.

## Benchmark (P07 harness)
vs `slam_toolbox` (mapping) and `nav2_amcl` (localization): trajectory APE/RPE, map quality
(compare to the Gazebo world), CPU, behaviour with injected false loop closures.

## Stretch
- Port the hot paths to C++ (`rclcpp`) and compare speed.
- Run it on real hardware.

[← P12](../p12_graph_slam/README.md) · [Roadmap](../../README.md)
