# 06 · Information filter

See the Kalman filter from its other side, and compare the whole family.

[← 05](../05_unscented_kf/README.md) · [🗺 Roadmap](../README.md) · [07 →](../07_ros2_my_filter_vs_robot_localization/README.md)

## 1. Study

- [ ] Watch lecture 7, 8 and 9 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides: EIF](1_study/slam07-eif.pdf)
- [ ] [Slides: sparse EIF](1_study/slam08-seif-slam.pdf)
- [ ] [Slides: summary](1_study/slam09-kf-wrapup.pdf)
- [ ] [SEIF paper](1_study/Eustice05iros.pdf) (optional)

## 2. Solve by hand

Put your photos in `2_solutions/`.

- [ ] Convert a small Gaussian (μ, Σ) to (ξ, Ω) and back
- [ ] Make a one-page table: KF, EKF, UKF, EIF, SEIF

## 4. Build

- [ ] Information filter in Python, checked against my EKF
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] My EIF and EKF give the same answer
