# 01 · Homogeneous coordinates

Write any robot pose as a matrix, and move between frames by multiplying.

[🗺 Roadmap](../README.md) · [02 →](../02_bayes_filter/README.md)

**📘 Solutions: [solutions01.md](2_solutions/solutions01.md)** (all questions and answers)

## 1. Study

- [ ] Watch lecture 2 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam02-homegenous.pdf) (focus on slides 12–20)
- [ ] [Sheet 1](1_study/sheet01.pdf)
- [ ] [Octave cheatsheet](1_study/octave_cheatsheet.pdf)
- [ ] [Optional: course intro](1_study/slam01-intro.pdf)

## 2. Solve by hand

Every question has a handwritten-style answer in [solutions01.md](2_solutions/solutions01.md).

- [x] Why can't a 2×2 matrix do a translation? What does the extra 1 fix? · [answer](2_solutions/solutions01.md#q1-the-extra-1)
- [x] Derive the inverse of T using only R and t · [answer](2_solutions/solutions01.md#q2-the-inverse)
- [x] "Move 1 m, then turn 90°" vs "turn 90°, then move 1 m": sketch both, multiply both · [answer](2_solutions/solutions01.md#q3-order-matters)
- [x] Sheet 1, exercise 3(b): relative pose from p1 to p2 · [answer](2_solutions/solutions01.md#exercise-3b-relative-pose)
- [x] Sheet 1, exercise 3(c): find the landmark · [answer](2_solutions/solutions01.md#exercise-3c-the-landmark)

## 3. Code

**Exercise 2: odometry** · [solution](2_solutions/solutions01.md#exercise-2-odometry-model)

- [x] Edit [motion_command.m](3_code/octave/motion_command.m), lines 7 to 9
- [x] Test 20 steps: edit [main.m](3_code/octave/main.m), line 25
- [x] Run all 330 steps and make the [video](3_code/plots/odom.mp4)

**Exercise 3(a): pose to matrix and back** · [solution](2_solutions/solutions01.md#exercise-3a-v2t-and-t2v)

- [ ] Edit [v2t.m](3_code/octave/v2t.m), line 6
- [ ] Edit [t2v.m](3_code/octave/t2v.m), line 6
- [ ] Run [chain_test.m](3_code/octave/chain_test.m): four chained transforms

Run it from the main folder:

```bash
cd 01_homogeneous_coordinates/3_code/octave && octave --no-gui main.m
```

## 4. Build

![My robot drives a square; my matrices follow it live](4_project/images/square.gif)

**🤖 Project guide: [project01.md](4_project/project01.md)** · [finished version](4_project/ws01_solution/src/my_robot)

🧭 Build it by hand: [which files to write, in which order](4_project/project01.md#build-it-by-hand-which-files-in-which-order) (arrow chart)

- [ ] Copy the robot and see it in Gazebo (steps 1 and 2)
- [ ] Write `geometry.py` and pass the test (step 3)
- [ ] Write `pose_tracker.py` (step 4)
- [ ] Drive the square and compare with the true path (step 5)

## Done when

- [ ] I can write T and its inverse without notes
- [ ] I can convert a point robot → world and world → robot
