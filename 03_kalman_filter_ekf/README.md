# 03 · Kalman filter & EKF

Gaussians in code, a plain Kalman filter, then the EKF on Gazebo data.

[← 02](../02_bayes_filter/README.md) · [🗺 Roadmap](../README.md) · 04 →

## 1. Study

- [ ] Watch lecture 4 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam04-ekf.pdf)
- [ ] [Sheet 3](1_study/sheet03.pdf)
- [ ] [Gaussians (Murphy)](1_study/murphy-gaussians.pdf): only sections 2.13 and 2.10. I code them in project step 2

## 2. Solve by hand

**📖 [Solutions 03](2_solutions/solutions03.md)**: questions, drawings and answers.

- [ ] Sheet 3, exercise 1: every EKF symbol, its meaning and its size
- [ ] Sheet 3, exercise 2(a): Jacobian of the motion
- [ ] Sheet 3, exercise 2(b): Jacobian of the sensor
- [ ] What the Kalman gain does, with numbers

## 4. Build

![Left: Gazebo from above. Right: what my EKF thinks](4_project/images/pillars.gif)

**🤖 Project guide: [project03.md](4_project/project03.md)** · [finished version](4_project/ws03_solution/src/my_robot)

🧭 Build it by hand: [which files to write, in which order](4_project/project03.md#build-it-by-hand-which-files-in-which-order) (arrow chart)

🧠 Need to know: [the three Gaussian moves](4_project/project03.md#step-2-gaussians-in-code) (animations) · [why the plain Kalman filter breaks in a turn](4_project/project03.md#step-3-a-plain-kalman-filter-first) (animation) · [what the Jacobian G is for](4_project/project03.md#step-4-write-the-models) (animation) · [slide 35 line by line: predict grows, correct shrinks](4_project/project03.md#step-5-write-the-ekf) (animation)

- [ ] Copy the robot (step 1)
- [ ] Write `gaussians.py`, pass the tests, watch the three animations (step 2)
- [ ] Write `kalman_filter.py`, see it break in a turn (step 3)
- [ ] Write `models.py` and `ekf.py`, and pass the tests (steps 4 and 5)
- [ ] Drive, and compare the EKF with the odometry (step 6)
- [ ] Keep the recording `run1` for steps 05 and 06

## Done when

- [ ] I can say what multiply, transform and condition each do in a filter
- [ ] I can say why the plain Kalman filter breaks in a turn, and what the EKF swaps
- [ ] My Jacobians match a numerical check
- [ ] I can explain what the Kalman gain does
