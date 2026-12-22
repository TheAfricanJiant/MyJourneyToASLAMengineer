# 09 · ⭐ Particle filter

Localize on a map, even when the start is unknown.

[← 08](../08_grid_maps/README.md) · [🗺 Roadmap](../README.md) · [10 →](../10_fastslam/README.md)

## 1. Study

- [ ] Watch lecture 11 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam11-particle-filter.pdf)
- [ ] [Sheet 7](1_study/sheet07.pdf) (particle filter part)

## 2. Solve by hand

**📖 [Solutions 09](2_solutions/solutions09.md)**: questions, drawings and answers.

- [ ] Sheet 7: particle filter vs EKF
- [ ] Sheet 7: advantages of low-variance resampling
- [ ] Resample 5 weighted particles by hand

## 3. Code

Work in `3_code/octave/`. **The code, with file and line: [Solutions 09](2_solutions/solutions09.md#sheet-7-the-code).**

- [ ] Fill in `prediction_step.m`
- [ ] Fill in `resample.m`

Run it from the main folder:

```bash
(cd 09_particle_filter/3_code/octave && octave --no-gui motion.m)
(cd 09_particle_filter/3_code/octave && octave --no-gui resampling.m)
```

## 4. Build

![Particles find the robot](4_project/images/localize.png)

**🤖 Project guide: [project09.md](4_project/project09.md)** · [finished version](4_project/ws09_solution/src/my_robot)

- [ ] Copy the robot (step 1)
- [ ] Write `particle_filter.py` and pass the tests (step 2)
- [ ] Find the robot from an unknown start (step 3)
- [ ] Watch the particles in RViz (step 4)
- [ ] Compare with AMCL (step 5)

## Done when

- [ ] My robot recovers after being "kidnapped"
