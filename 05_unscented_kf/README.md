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

Put your photos in `2_solutions/`.

- [ ] Compute the sigma points and weights by hand for a 1D Gaussian
- [ ] Explain why angles need `atan2` to be averaged

## 3. Code

Work in the two folders inside `3_code/`.

- [ ] Sheet 5: `compute_sigma_points.m`, `recover_gaussian.m`
- [ ] Sheet 6: `prediction_step.m`, `correction_step.m`

Run it from the main folder:

```bash
(cd 05_unscented_kf/3_code/unscented_transform/octave && octave --no-gui main.m)
(cd 05_unscented_kf/3_code/ukf_slam/octave && octave --no-gui ukf_slam.m)
```

## 4. Build

- [ ] UKF in Python, compared with my EKF
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] I can say when a UKF beats an EKF, with my own numbers
