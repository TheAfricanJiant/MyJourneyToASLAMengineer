# My Journey to SLAM Engineer

This repository documents my journey to becoming a SLAM (Simultaneous Localization and Mapping) engineer:
from the Bayes filter and Kalman filters to my own localization and SLAM stack on ROS 2,
benchmarked against the standard tools (`robot_localization`, Nav2 AMCL, `slam_toolbox`) and finally run on real hardware.

## About

This project is developed with support from the [Hardware Innovation Community Buea](https://hwivc.org)

### Goal
Become an engineer who can put state estimation into the real world. I started with an "implementation only,
skip the math" mindset ([first pass](archive/00_bayes_filter_first_pass/README.md)) and learned that the math *is* the
engineering: it decides how much to trust each sensor. So now every step is **theory → course exercise → my own project**,
and every project builds on the previous one.

### Author
- LinkedIn: [Tambu Precious](https://www.linkedin.com/in/tambu-precious-29bb67217)

## Learning resources

- **Course:** Robot Mapping, Cyrill Stachniss, Uni Freiburg WS 2013/14: <http://ais.informatik.uni-freiburg.de/teaching/ws13/mapping/>
- **Videos:** [YouTube playlist](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_)
- **Book:** Thrun, Burgard, Fox, *Probabilistic Robotics* (PR)
- Course slides, sheets, Octave frameworks and papers go in `course_robot_mapping_ws13/` (**not committed**; download them from the course page).
  Its README has the lecture → sheet → code map.

## How I study each step

1. **Theory:** watch the lecture, read the slides and readings, then write `notes/Lxx_<topic>.md` in my own words: key equations, one derivation by hand, the assumptions, open questions.
2. **Exercise:** the course sheet (paper, or Octave in `exercises/sheetNN_<topic>/`).
3. **Project:** rebuild it in Python inside `robolab/`, on my simulator or on ROS 2 / Gazebo data, with measurable "done when" criteria.

## Repository layout

| Path | What |
|---|---|
| `notes/` | Theory notes, one file per lecture |
| `exercises/` | Course exercise sheets (Octave) |
| `projects/pNN_topic/` | Project briefs, experiments, results, plots |
| `robolab/` | *(from P01)* my Python package: geometry, simulator, filters, SLAM, metrics. Grows with every project |
| `ros2_ws/` | *(from P07)* ROS 2 Jazzy workspace with my nodes |
| `hardware/` | Real-robot projects that use all of this ([ArIa-Roomba](https://github.com/TheAfricanJiant/ArIa-Roomba), more to come) |
| `archive/` | Earlier work kept for the record |
| `misc/` | Side experiments not on the SLAM path |

Setup: `python3 -m venv .venv && source .venv/bin/activate && pip install -r requirements.txt` · Octave ≥ 8 · ROS 2 Jazzy + Gazebo (Ubuntu 24.04).

## Roadmap

📖 theory · ✏️ course sheet · 🛠 project · ⭐ milestone

### Part A — Foundations
- [x] 📖 L0–L1 Course intro, what SLAM is
- [x] 📖 L2 Homogeneous coordinates
- [ ] ✏️ Sheet 1 — Octave basics
- [ ] 🛠 **[P01 Geometry toolkit](projects/p01_geometry_toolkit/README.md)**
- [x] 📖 L3 Bayes filter, motion & sensor models (PR ch. 2, 5, 6): first pass done → [archive](archive/00_bayes_filter_first_pass/README.md)
- [ ] ✏️ Sheet 2 — Bayes filter
- [ ] 🛠 **[P02 Simulator + Bayes filter](projects/p02_simulator_bayes/README.md)**: partly done in the archive

### Part B — The Kalman filter family
- [x] 📖 L4 Kalman filter & EKF (PR ch. 3.2–3.3)
- [ ] ✏️ Sheet 3 — Bayes filter & EKF, Jacobians (paper)
- [ ] 🛠 **[P03 EKF localization](projects/p03_ekf_localization/README.md)**
- [ ] 🛠 **[P03b My EKF on Gazebo rosbags](projects/p03b_ekf_on_gazebo_bags/README.md)**: first contact with ROS 2
- [ ] 📖 L5 EKF SLAM (PR ch. 10)
- [ ] ✏️ Sheet 4 — EKF SLAM → `exercises/sheet04_ekf_slam/`
- [ ] 🛠 **[P04 EKF SLAM in Python](projects/p04_ekf_slam/README.md)**
- [ ] 📖 L6 Unscented KF (PR ch. 3.4)
- [ ] ✏️ Sheet 5 — Unscented transform · Sheet 6 — UKF SLAM
- [ ] 🛠 **[P05 UKF localization + SLAM](projects/p05_ukf/README.md)**
- [ ] 📖 L7 EIF · L8 Sparse EIF SLAM · L9 KF family wrap-up (PR ch. 3.5, 12)
- [ ] 🛠 **[P06 Information filter + KF family comparison](projects/p06_information_filter/README.md)**
- [ ] ⭐ **[P07 ROS 2: my EKF/UKF vs `robot_localization`](projects/p07_ros2_filter_benchmark/README.md)**

### Part C — Maps and particle filters
- [ ] 📖 L10 Grid maps (PR ch. 9) · ✏️ Sheet 7
- [ ] 🛠 **[P08 Occupancy mapping in Gazebo](projects/p08_occupancy_mapping/README.md)**
- [ ] 📖 L11 Particle filter & MCL (PR ch. 4.3, 8.3)
- [ ] ⭐ **[P09 My MCL vs Nav2 AMCL](projects/p09_particle_filter_mcl/README.md)**
- [ ] 📖 L12–13 FastSLAM (PR ch. 13) · ✏️ Sheet 8
- [ ] 🛠 **[P10 FastSLAM](projects/p10_fastslam/README.md)**

### Part D — Least squares & graph SLAM
- [ ] 📖 L14 Least squares · ✏️ Sheet 9
- [ ] 🛠 **[P11 Calibrate my robot's odometry](projects/p11_least_squares_calibration/README.md)**
- [ ] 📖 L15–17 Graph-based SLAM (PR ch. 11) · ✏️ Sheet 10
- [ ] 🛠 **[P12 Graph SLAM backend](projects/p12_graph_slam/README.md)**
- [ ] 📖 L18 Robust methods · L20 Front-ends
- [ ] ⭐ **[P13 Capstone: my own 2D SLAM + localization stack vs `slam_toolbox`](projects/p13_capstone_slam_stack/README.md)**, then on [hardware](hardware/README.md)

### How far for what?
- **My filter vs `robot_localization`:** Part B (through L9 + P06), then P07.
- **Localization on a map (what AMCL does):** + L10–L11.
- **A full SLAM system:** the whole course; graph SLAM (Part D) is what modern systems use.

## How the projects connect

```
archive (first pass) ─┐
P01 geometry ──► P02 simulator ──► P03 EKF ──► P03b EKF on Gazebo bags ─────────────┐
                     │               └──► P04 EKF SLAM ──► P05 UKF ──► P06 EIF       │
                     │                                                  ▼            ▼
                     │                                   ⭐ P07 ROS 2 benchmark (my filters vs robot_localization)
                     └──► P08 grid maps ──► ⭐ P09 MCL vs AMCL ◄────────────────────┤
                                   └──► P10 FastSLAM                                 │
                     P11 LS calibration ──► P12 graph SLAM ──► ⭐ P13 capstone stack ──► hardware/
```

**Why my own Python simulator before Gazebo?** In my simulator I know the exact truth and the true noise, which
is the only way to tell a math bug from a tuning problem (NEES needs the true noise). Landmarks come for free,
and there are no frames, TF or timing issues. Gazebo enters at P03b as a data source and is the main test bed from P07 on.

# Practicals

## Using ROS 2
Starts at [P03b](projects/p03b_ekf_on_gazebo_bags/README.md) (Gazebo bags) and [P07](projects/p07_ros2_filter_benchmark/README.md) (live nodes).

## Real-life implementation
See [hardware/](hardware/README.md), starting with my Roomba: <https://github.com/TheAfricanJiant/ArIa-Roomba>
