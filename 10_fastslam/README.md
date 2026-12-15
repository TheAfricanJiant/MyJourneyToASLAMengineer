# 10 · FastSLAM

Do SLAM with particles, each carrying its own map.

[← 09](../09_particle_filter/README.md) · [🗺 Roadmap](../README.md) · [11 →](../11_least_squares/README.md)

## 1. Study

- [ ] Watch lecture 12 and 13 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides: FastSLAM](1_study/slam12-fastslam.pdf)
- [ ] [Slides: grid-based](1_study/slam13-gridfastslam.pdf)
- [ ] [Sheet 8](1_study/sheet08.pdf)

## 2. Solve by hand

Put your photos in `2_solutions/`.

- [ ] Explain why landmarks are independent once the path is known
- [ ] Write the weight of one particle for one measurement

## 3. Code

Work in `3_code/octave/`.

- [ ] Fill in `correction_step.m`

Run it from the main folder:

```bash
cd 10_fastslam/3_code/octave && octave --no-gui fastslam.m
```

## 4. Build

- [ ] FastSLAM in Python, compared with my EKF SLAM
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] I have accuracy and speed numbers for both
