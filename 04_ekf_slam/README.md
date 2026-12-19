# 04 · EKF SLAM

Estimate the robot and the map at the same time.

[← 03](../03_kalman_filter_ekf/README.md) · [🗺 Roadmap](../README.md) · [05 →](../05_unscented_kf/README.md)

## 1. Study

- [ ] Watch lecture 5 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam05-ekf-slam.pdf)
- [ ] [Sheet 4](1_study/sheet04.pdf)

## 2. Solve by hand

**📖 [Solutions 04](2_solutions/solutions04.md)**: questions, drawings and answers.

- [ ] Draw the state vector and covariance for 2 landmarks, with sizes
- [ ] Work out how a newly seen landmark is initialized
- [ ] Why landmarks become correlated

## 3. Code

Work in `3_code/octave/`. Help: [the code, with line numbers](2_solutions/solutions04.md#sheet-4-the-code).

- [ ] Fill in `prediction_step.m`
- [ ] Fill in `correction_step.m`

Run it from the main folder:

```bash
cd 04_ekf_slam/3_code/octave && octave --no-gui ekf_slam.m
```

## 4. Build

![My map before and after closing the loop](4_project/images/slam.png)

**🤖 Project guide: [project04.md](4_project/project04.md)** · [finished version](4_project/ws04_solution/src/my_robot)

- [ ] Write `ekf_slam.py` and pass the tests (steps 1 and 2)
- [ ] Python and Octave give the same answer (step 3)
- [ ] Close the loop in Gazebo (step 4)

## Done when

- [ ] The plots look like the figure in sheet 4
- [ ] I can explain why landmarks become correlated
