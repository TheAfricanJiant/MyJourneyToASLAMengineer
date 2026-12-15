# My Journey to SLAM Engineer

From Kalman filters to my own SLAM system on ROS 2.

**Now: [01 · Homogeneous coordinates](01_homogeneous_coordinates/README.md)**

![Roadmap](roadmap.png)

## Steps

Open a step and tick its list from top to bottom. 👉 now, ⬜ to do, ✅ done.

| | Step | Goal |
|---|---|---|
| 👉 | [01 · Homogeneous coordinates](01_homogeneous_coordinates/README.md) | Write any robot pose as a matrix, and move between frames by multiplying. |
| ⬜ | [02 · Bayes filter](02_bayes_filter/README.md) | Understand predict and correct: the idea behind every filter in this course. |
| ⬜ | [03 · Kalman filter & EKF](03_kalman_filter_ekf/README.md) | Build a real Kalman filter, then see it work on Gazebo data. |
| ⬜ | [04 · EKF SLAM](04_ekf_slam/README.md) | Estimate the robot and the map at the same time. |
| ⬜ | [05 · Unscented Kalman filter](05_unscented_kf/README.md) | Handle nonlinear models without Jacobians. |
| ⬜ | [06 · Information filter](06_information_filter/README.md) | See the Kalman filter from its other side, and compare the whole family. |
| ⬜ | [07 · ⭐ ROS 2: my filter vs robot_localization](07_ros2_my_filter_vs_robot_localization/README.md) | Put my filter in a ROS 2 node and measure it against the standard package. |
| ⬜ | [08 · Grid maps](08_grid_maps/README.md) | Turn laser scans into a map. |
| ⬜ | [09 · ⭐ Particle filter](09_particle_filter/README.md) | Localize on a map, even when the start is unknown. |
| ⬜ | [10 · FastSLAM](10_fastslam/README.md) | Do SLAM with particles, each carrying its own map. |
| ⬜ | [11 · Least squares](11_least_squares/README.md) | Find the best answer from many noisy measurements. |
| ⬜ | [12 · Graph SLAM](12_graph_slam/README.md) | Build the method modern SLAM systems use. |
| ⬜ | [13 · ⭐ Capstone: my own SLAM](13_capstone_my_slam/README.md) | Join every step into one ROS 2 SLAM system. |

## Inside every step

| Folder | What goes there |
|---|---|
| `1_study/` | Slides, exercise sheet, papers |
| `2_solutions/` | Photos of my handwritten work |
| `3_code/` | Octave exercises from the course |
| `4_project/` | What I build, with results |

A step only has the folders it needs. My shared Python code will live in `robolab/`, and real robots in [hardware](hardware/README.md).

## About

By [Tambu Precious](https://www.linkedin.com/in/tambu-precious-29bb67217), with support from the [Hardware Innovation Community Buea](https://hwivc.org).

Course: [Robot Mapping, Cyrill Stachniss](http://ais.informatik.uni-freiburg.de/teaching/ws13/mapping/) · [Videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_) · Book: *Probabilistic Robotics*.

The course PDFs (`1_study/`) stay on my computer. Get them from the course page.
