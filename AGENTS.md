# AGENTS.md

Self-study of Stachniss's Robot Mapping course, ending in the student's own ROS 2 SLAM stack.
`README.md` is the hub. Remote: github.com/hwivc/MyJourneyToASLAMengineer. Commit/push only when asked.

## Working style
- The student writes the code and the math. Explain, review, give hints; no solutions unless asked.
- Keep it simple: ONE folder per topic, short READMEs, pictures over text. Don't add new top-level folders or long docs.
- Flow in each step: study → handwritten photos in `2_solutions/` → Octave → project. Review the photos there.
- Progress: tick the step README's boxes; move 👉 / ✅ in the main README table and the "Now" link.

## Layout: `NN_topic/`
- `1_study/` PDFs (gitignored) · `2_solutions/` photos · `3_code/` Octave framework · `4_project/` brief + results
- `robolab/` (from step 01) shared Python package · `ros2_ws/` (from step 07) · `hardware/` real robots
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
