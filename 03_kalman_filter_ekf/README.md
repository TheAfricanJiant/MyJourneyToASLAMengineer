# 03 · Kalman filter & EKF

Build a real Kalman filter, then see it work on Gazebo data.

[← 02](../02_bayes_filter/README.md) · [🗺 Roadmap](../README.md) · [04 →](../04_ekf_slam/README.md)

## 1. Study

- [ ] Watch lecture 4 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam04-ekf.pdf)
- [ ] [Sheet 3](1_study/sheet03.pdf)
- [ ] [Gaussians (Murphy)](1_study/murphy-gaussians.pdf)

## 2. Solve by hand

Put your photos in `2_solutions/`.

- [ ] Sheet 3, exercise 1: every EKF symbol, its meaning and its size
- [ ] Sheet 3, exercise 2(a): Jacobian of the motion
- [ ] Sheet 3, exercise 2(b): Jacobian of the sensor

## 4. Build

- [ ] EKF localization in Python, then [run it on Gazebo data](4_project/gazebo_bags.md)
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] My Jacobians match a numerical check
- [ ] I can explain what the Kalman gain does
