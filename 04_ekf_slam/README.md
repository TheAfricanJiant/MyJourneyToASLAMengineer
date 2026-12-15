# 04 · EKF SLAM

Estimate the robot and the map at the same time.

[← 03](../03_kalman_filter_ekf/README.md) · [🗺 Roadmap](../README.md) · [05 →](../05_unscented_kf/README.md)

## 1. Study

- [ ] Watch lecture 5 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam05-ekf-slam.pdf)
- [ ] [Sheet 4](1_study/sheet04.pdf)

## 2. Solve by hand

Put your photos in `2_solutions/`.

- [ ] Draw the state vector and covariance for 2 landmarks, with sizes
- [ ] Work out how a newly seen landmark is initialized

## 3. Code

Work in `3_code/octave/`.

- [ ] Fill in `prediction_step.m`
- [ ] Fill in `correction_step.m`

Run it from the main folder:

```bash
cd 04_ekf_slam/3_code/octave && octave --no-gui ekf_slam.m
```

## 4. Build

- [ ] Port EKF SLAM to Python and compare with Octave
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] The plots look like the figure in sheet 4
- [ ] I can explain why landmarks become correlated
