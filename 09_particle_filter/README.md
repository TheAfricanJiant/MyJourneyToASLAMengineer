# 09 · ⭐ Particle filter

Localize on a map, even when the start is unknown.

[← 08](../08_grid_maps/README.md) · [🗺 Roadmap](../README.md) · [10 →](../10_fastslam/README.md)

## 1. Study

- [ ] Watch lecture 11 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam11-particle-filter.pdf)
- [ ] [Sheet 7](1_study/sheet07.pdf) (particle filter part)

## 2. Solve by hand

Put your photos in `2_solutions/`.

- [ ] Sheet 7: particle filter vs EKF
- [ ] Sheet 7: advantages of low-variance resampling
- [ ] Resample 5 weighted particles by hand

## 3. Code

Work in `3_code/octave/`.

- [ ] Fill in `prediction_step.m`
- [ ] Fill in `resample.m`

Run it from the main folder:

```bash
(cd 09_particle_filter/3_code/octave && octave --no-gui motion.m)
(cd 09_particle_filter/3_code/octave && octave --no-gui resampling.m)
```

## 4. Build

- [ ] My localization vs Nav2 AMCL
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] My robot recovers after being "kidnapped"
