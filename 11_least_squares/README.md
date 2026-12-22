# 11 · Least squares

Find the best answer from many noisy measurements.

[← 10](../10_fastslam/README.md) · [🗺 Roadmap](../README.md) · [12 →](../12_graph_slam/README.md)

## 1. Study

- [ ] Watch lecture 14 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam14-least-squares.pdf)
- [ ] [Sheet 9](1_study/sheet09.pdf)
- [ ] [Nonlinear least squares](1_study/imm3215.pdf) (optional)
- [ ] [Matrix Cookbook](1_study/imm3274.pdf) (look-up)

## 2. Solve by hand

**📖 [Solutions 11](2_solutions/solutions11.md)**: questions, drawings and answers.

- [ ] Derive the normal equations H·Δx = −b
- [ ] Do one Gauss-Newton step by hand on a 1D problem

## 3. Code

Work in `3_code/octave/`. **The code, with file and line: [Solutions 11](2_solutions/solutions11.md#sheet-9-the-code).**

- [ ] Fill in `ls_calibrate_odometry.m`, `apply_odometry_correction.m`, `compute_trajectory.m`

Run it from the main folder:

```bash
cd 11_least_squares/3_code/octave && octave --no-gui LSCalibrateOdometry.m
```

## 4. Build

![Path before and after the calibration](4_project/images/calibrate.png)

**🤖 Project guide: [project11.md](4_project/project11.md)** · [finished version](4_project/ws11_solution/src/my_robot)

- [ ] Copy the robot (step 1)
- [ ] Write `least_squares.py` (step 2) and `wheels.py` (step 3), and pass the tests
- [ ] Calibrate the wheels (step 4)

## Done when

- [ ] My plot matches the figure in sheet 9
