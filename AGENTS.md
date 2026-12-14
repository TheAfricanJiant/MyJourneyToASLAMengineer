# AGENTS.md

Self-study of Cyrill Stachniss's **Robot Mapping** course (Kalman family → particle filters → graph SLAM),
turned into a chain of linked projects ending in a ROS 2 localization + SLAM stack benchmarked against
`robot_localization`, Nav2 AMCL and `slam_toolbox`. No CI.

**Source of truth:** `README.md` (roadmap, progress checkboxes, layout). Course reference index:
`course_robot_mapping_ws13/README.md`. Project briefs: `projects/pNN_*/README.md`.

## Working style
Learning project: the student writes the code. Explain, give steps, review, and check theory.
Don't write solutions (exercise `TODO`s, `robolab/` filters, ROS nodes) unless explicitly asked.

## Layout
- Git repo (remote: github.com/hwivc/MyJourneyToASLAMengineer). Commit/push only when the user asks.
- `course_robot_mapping_ws13/` — reference, **read-only**, gitignored (slides, sheets, Octave frameworks, papers).
- `archive/` — earlier work (first pass at L3), kept as-is. `hardware/` — real-robot projects. `misc/` — off-path experiments.
- `notes/` — theory notes per lecture. `exercises/sheetNN_topic/` — Octave sheet solutions.
- `projects/pNN_topic/` — briefs + experiments. `robolab/` (from P01) — shared Python package.
  `ros2_ws/` (from P07) — ROS 2 Jazzy workspace.

## Running Octave exercises
Octave 8.4 is installed. Run from inside the sheet's `octave/` dir (paths are relative):
```bash
cd exercises/sheet04_ekf_slam/octave && octave --no-gui ekf_slam.m
```
- `showGui = false` (default) writes `../plots/ekf_NNN.png`; plots are the deliverable.
- In `ekf_slam.m` only change `showGui` / timestep range; don't reorder prediction → correction → plot.

## Conventions that are easy to get wrong
- Octave EKF-SLAM state `mu` is `2N+3 x 1`: landmark `j` (1-based) at `mu(2*j+2)`, `mu(2*j+3)`.
  In Python (0-based array and 0-based landmark `j`) that is `mu[2*j+3]`, `mu[2*j+4]`.
- Unobserved landmarks start at `INF` covariance; initialize on first observation.
- Normalize bearings after every subtraction and after updating theta; average angles via atan2(sin, cos) in the UKF.
- Course sheet numbers ≠ lecture numbers (e.g. EKF SLAM code is sheet 4, lecture 5).
