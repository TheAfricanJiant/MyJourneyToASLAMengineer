# 05 · Unscented Kalman filter

Handle nonlinear models without Jacobians.

[← 04](../04_ekf_slam/README.md) · [🗺 Roadmap](../README.md) · [06 →](../06_information_filter/README.md)

## 1. Study

- [ ] Watch lecture 6 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam06-ukf.pdf)
- [ ] [Sheet 5](1_study/sheet05.pdf)
- [ ] [Sheet 6](1_study/sheet06.pdf)
- [ ] [UKF paper](1_study/julier_uhlmann_ukf.pdf)

## 2. Solve by hand

**📖 [Solutions 05](2_solutions/solutions05.md)**: questions, drawings and answers.

- [ ] Compute the sigma points and weights by hand for a 1D Gaussian
- [ ] Explain why angles need `atan2` to be averaged

## 3. Code

Work in the two folders inside `3_code/`. Help: [the code, with line numbers](2_solutions/solutions05.md#sheet-5-the-unscented-transform).

- [ ] Sheet 5: `compute_sigma_points.m`, `recover_gaussian.m`
- [ ] Sheet 6: `prediction_step.m`, `correction_step.m`

Run it from the main folder:

```bash
(cd 05_unscented_kf/3_code/unscented_transform/octave && octave --no-gui main.m)
(cd 05_unscented_kf/3_code/ukf_slam/octave && octave --no-gui ukf_slam.m)
```

## 4. Build

![EKF and unscented transform against the truth](4_project/images/unscented.png)

**🤖 Project guide: [project05.md](4_project/project05.md)** · [finished version](4_project/ws05_solution/src/my_robot)

- [ ] Write `unscented.py` and `ukf.py`, and pass the tests (steps 1 to 3)
- [ ] See the UKF beat the EKF on one uncertain landmark (step 4)
- [ ] Compare both on the same recording (step 5)

## Done when

- [ ] I can say when a UKF beats an EKF, with my own numbers
