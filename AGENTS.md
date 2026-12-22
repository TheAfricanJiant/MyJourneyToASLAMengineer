# AGENTS.md

Self-study of Stachniss's Robot Mapping course, ending in the student's own ROS 2 SLAM stack.
`README.md` is the hub. Remote: github.com/hwivc/MyJourneyToASLAMengineer. Commit/push only when asked.

## Working style
- The student writes the code and the math. Explain, review, give hints; no solutions unless asked.
- Keep it simple: ONE folder per topic, short READMEs, pictures over text. Don't add new top-level folders or long docs.
- Flow in each step: study → handwritten photos in `2_solutions/` → Octave → project. Review the photos there.
- ROS 2 + Gazebo from step 01, one basic URDF, sensors added only when a step needs them. No separate Python simulator. The student already knows ROS.
- When asked to change the docs, change only the docs: don't build packages or run simulations.
- Never download anything over 50 MB.
- Each step gets `2_solutions/solutionsNN.md`: every question, its answer (handwritten-style blue-pen page for the hand questions, labelled "made with Claude"), then the code with file, line and test. The student pastes the code. Link all of it from the step README, and tick a box once the work is checked.
- Progress: tick the step README's boxes; move 👉 / ✅ in the main README table and the "Now" link.

## Layout: `NN_topic/`
- `1_study/` PDFs (gitignored) · `2_solutions/` photos · `3_code/` Octave framework · `4_project/` brief + results
- Projects: `4_project/projectNN.md` (short step-by-step guide tied to the lecture), `wsNN_solution/` (finished and tested, written by Claude), `wsNN/` (the student builds here). Package is always `my_robot`; each step starts from the previous step's package. Source only one workspace.
- `02_bayes_filter/3_code/` is the student's May 2026 first pass (Python). Scripts 1 to 6 are correct; script 7's noise was guessed. Later steps build on it.
- Perfect Gazebo data gets known noise from a small node (`/odom` → `/odom_noisy`), so filters can be tested.
- Steps 03 to 06 share one recording, `run1` (a local copy is in `ws03_solution/run1`, gitignored). Steps 03 to 06 add files to the same package; step 07 is a trimmed package with IMU, `robot_localization` and the TurtleBot3.
- Steps 09, 11, 12 and 13 share one house recording, `drive1` (local copy in `08_grid_maps/4_project/ws08_solution/drive1`, gitignored, made with `slip 0.1`). Step 10 uses `run1`. Step 13 also drives the Leo Rover (`robot:=leo`, needs `ros-jazzy-leo-description`). Step 14 turns the CSAIL log into a recording with added odometry drift.
- The house must not look the same from two places, or the particle filter can't work. Its walls are in `house.py` and `worlds/house.sdf` (steps 08 to 14): change both, in every step.
- Run one Gazebo at a time when measuring: an overloaded computer loses messages and changes the results.
- `hardware/` real robots
- Untouched course originals (read-only backup): `../study_Kalman/course_robot_mapping_ws13/`

## Octave
Version 8.4. Run from inside the `octave/` folder, since paths are relative:
`cd 04_ekf_slam/3_code/octave && octave --no-gui ekf_slam.m`. Plots go to `../plots/`.
Don't reorder the prediction → correction → plot calls in the main scripts.

## Easy to get wrong
- EKF SLAM `mu` is `2N+3 x 1`: landmark `j` (1-based) at `mu(2*j+2)`, `mu(2*j+3)`. Python, 0-based `j`: `mu[2*j+3]`, `mu[2*j+4]`.
- Unobserved landmarks start at `INF` covariance; initialize on first observation.
- Normalize bearings after every subtraction and after updating theta; average angles with atan2.
- Sheet 7 covers both grid maps (step 08) and the particle filter (step 09).
