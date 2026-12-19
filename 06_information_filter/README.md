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

**📖 [Solutions 06](2_solutions/solutions06.md)**: questions, drawings and answers.

- [ ] Convert a small Gaussian (μ, Σ) to (ξ, Ω) and back
- [ ] Why correcting is just adding
- [ ] Make a one-page table: KF, EKF, UKF, EIF, SEIF

## 4. Build

![Covariance and information matrix of SLAM](4_project/images/matrices.png)

**🤖 Project guide: [project06.md](4_project/project06.md)** · [finished version](4_project/ws06_solution/src/my_robot)

- [ ] Write `eif.py` and pass the tests (steps 1 and 2)
- [ ] Run the whole family on one recording (step 3)

## Done when

- [ ] My EIF and EKF give the same answer
