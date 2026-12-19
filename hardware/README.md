# Hardware projects

Physical robots and sensors where the algorithms from this repo get used for real.
Each project gets its own folder here (or its own repo, linked below) with: the hardware
(BOM, wiring, photos), the firmware/ROS 2 interface, which algorithms from the steps it uses, and results.

| Project | What | Uses | Link |
|---|---|---|---|
| ArIa-Roomba | Roomba-based mobile robot | odometry, (planned) EKF/MCL/SLAM | https://github.com/TheAfricanJiant/ArIa-Roomba |

## Template for a new hardware project
```
hardware/<project_name>/
  README.md      goal, photos, BOM, wiring, results
  firmware/      MCU code
  ros2/          launch files / configs (or packages in ../../ros2_ws/src/)
  data/          small sample logs (big bags stay local)
```
Real-sensor checklist: measure the noise covariances yourself (log at rest, compute variance),
calibrate odometry (step 11), check timestamps and frames before blaming the filter.

[← Roadmap](../README.md)
