# Course exercise sheets (Octave)

Copy a framework from `../course_robot_mapping_ws13/03_exercise_code/<name>_framework/` to `sheetNN_<topic>/`,
then run from its `octave/` folder (all paths are relative), e.g.

```bash
cd sheet04_ekf_slam/octave && octave --no-gui ekf_slam.m
```

| Sheet | Topic | Framework | Type |
|---|---|---|---|
| 1 | Octave basics | `octave_tutorial_framework` | code |
| 2 | Bayes filter | – | paper (+ small code) |
| 3 | Bayes filter & EKF, Jacobians | – | **paper only** |
| 4 | EKF SLAM | `ekf_slam_framework` → `sheet04_ekf_slam/` ✅ copied | code |
| 5 | Unscented transform | `unscented_transform_framework` | code |
| 6 | UKF SLAM | `ukf_slam_framework` | code |
| 7 | Occupancy grid maps | `gridmaps_framework` | code |
| 8 | FastSLAM | `fastslam_framework` | code |
| 9 | LS odometry calibration | `odom_calib_framework` | code |
| 10 | Graph-based SLAM | `lsslam_framework` | code |
| – | Particle filter (L11, no sheet) | `pf_framework` | code |

The `TODO` markers in the stubs are the exercise itself: replace them with your solution.

[← Roadmap](../README.md)
