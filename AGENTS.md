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
- Steps 15 to 23 come after the course: C++, Nav2, 3D, cameras, physical AI. Only Gazebo or public data: **no real robot in this repo** (it gets its own repo). For now each has only a README and a brief; write `solutionsNN.md` and `projectNN.md` when the student reaches it.
- `roadmap.png` is drawn by `misc/make_roadmap.py`: change the step list or `DONE` there and run it.
- **GitHub shows only finished steps.** Unfinished step folders are listed in `.gitignore` and are not linked from the main README. `wsNN/` (the student's own workspace) is always ignored. When the student finishes a step:
  1. Delete its line in `.gitignore`.
  2. Mark it ✅ in the main README (and 👉 on the next step). Set `DONE` in `misc/make_roadmap.py` and redraw.
  3. Add it under "My projects" (just above About): 2 to 3 lines of summary with numbers, and a GIF.
  4. Make the GIF with a short `misc/filmNN.py` on top of `misc/film.py` (camera in a copy of the world, bag, played through the student's node, ffmpeg; under about 1 MB). Pick the layout that explains the step: 01 is side by side, 02 stacks the camera over the belief with the same x axis. Camera heights that are multiples of 8 avoid broken pixel rows.
- Links to unfinished steps stay in the .md files on disk. `misc/hide_unfinished.py` is a git clean filter (`.gitattributes`) that makes them plain text on GitHub. A new clone needs it once: `git config filter.unfinished.clean "python3 misc/hide_unfinished.py %f"`.
- Plots in the projects are live windows (`LIVE` in `pose_tracker.py`): move existing lines, don't redraw, so no sensor message is dropped.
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

## Code the student reads

- Nodes have no plotting code. All drawing sits in `my_robot/plots.py`, a helper the node imports (`PathPlot`, `BeliefPlot`, ...).
- Every project guide has a "Build it by hand" arrow chart made from the imports. After changing a guide's `Create` lines or a package's imports, run `python3 misc/make_build_order.py`.
