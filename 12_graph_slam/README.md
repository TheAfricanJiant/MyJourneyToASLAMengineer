# 12 · Graph SLAM

Build the method modern SLAM systems use.

[← 11](../11_least_squares/README.md) · [🗺 Roadmap](../README.md) · [13 →](../13_capstone_my_slam/README.md)

## 1. Study

- [ ] Watch lecture 15, 16 and 17 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides: graph SLAM](1_study/slam15-ls-slam.pdf)
- [ ] [Slides: blackboard](1_study/slam15-ls-slam-blackboard.pdf)
- [ ] [Slides: hierarchical](1_study/slam16-hierarchical.pdf)
- [ ] [Slides: landmarks](1_study/slam17-ls-landmarks.pdf)
- [ ] [Sheet 10](1_study/sheet10.pdf)

## 2. Solve by hand

Put your photos in `2_solutions/`.

- [ ] Derive the pose-pose Jacobians (sheet 10 hint)
- [ ] Derive the pose-landmark Jacobians
- [ ] Explain why the first pose must be fixed

## 3. Code

Work in `3_code/octave/`.

- [ ] Task 1: `compute_global_error.m` and the two `linearize_..._constraint.m` files
- [ ] Task 2: `linearize_and_solve.m`, `lsSLAM.m`

Run it from the main folder:

```bash
cd 12_graph_slam/3_code/octave && octave --no-gui lsSLAM.m
```

## 4. Build

- [ ] My own graph optimizer, then close a loop with my robot
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] My final errors are close to the table in sheet 10
