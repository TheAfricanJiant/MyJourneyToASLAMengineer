# 03 · Kalman filter & EKF

Build a real Kalman filter, then see it work on Gazebo data.

[← 02](../02_bayes_filter/README.md) · [🗺 Roadmap](../README.md) · [04 →](../04_ekf_slam/README.md)

## 1. Study

- [ ] Watch lecture 4 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam04-ekf.pdf)
- [ ] [Sheet 3](1_study/sheet03.pdf)
- [ ] [Gaussians (Murphy)](1_study/murphy-gaussians.pdf)

## 2. Solve by hand

**📖 [Solutions 03](2_solutions/solutions03.md)**: questions, drawings and answers.

- [ ] Sheet 3, exercise 1: every EKF symbol, its meaning and its size
- [ ] Sheet 3, exercise 2(a): Jacobian of the motion
- [ ] Sheet 3, exercise 2(b): Jacobian of the sensor
- [ ] What the Kalman gain does, with numbers

## 4. Build

![My robot among the pillars](4_project/images/robot.png)

**🤖 Project guide: [project03.md](4_project/project03.md)** · [finished version](4_project/ws03_solution/src/my_robot)

- [ ] Copy the robot (step 1)
- [ ] Write `models.py` and `ekf.py`, and pass the tests (steps 2 and 3)
- [ ] Drive, and compare the EKF with the odometry (step 4)
- [ ] Keep the recording `run1` for steps 05 and 06

## Done when

- [ ] My Jacobians match a numerical check
- [ ] I can explain what the Kalman gain does
