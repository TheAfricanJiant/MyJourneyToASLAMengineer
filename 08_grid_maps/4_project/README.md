# Build: Occupancy grid mapping (course data → Gazebo)

**Theory:** L10 (`slam10`), PR ch. 9. Sheet 7 (`gridmaps_framework`).
**Builds on:** step 01, step 07 (poses from your filter). **Feeds into:** step 09 (map to localize in), step 10, step 13.

## Build
- `robolab/mapping/grid.py`: log-odds occupancy grid, inverse sensor model, Bresenham ray casting.
- Run on `csail.log` from the framework (compare against `gridmap_0.1.png`).
- In ROS: subscribe `/scan` + a pose source, publish `nav_msgs/OccupancyGrid`, view in RViz.

## Experiments
- Map using ground-truth poses vs your step 07 filter vs raw odometry: see how drift ruins a map (this is the motivation for SLAM).
- Resolution and log-odds parameter effects.

## Done when
- [ ] CSAIL map reproduced
- [ ] Three Gazebo maps (GT / filter / odom) side by side

[← Back to the checklist](../README.md)
