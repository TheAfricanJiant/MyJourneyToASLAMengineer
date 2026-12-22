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

**📖 [Solutions 12](2_solutions/solutions12.md)**: questions, drawings and answers.

- [ ] Derive the pose-pose Jacobians (sheet 10 hint)
- [ ] Derive the pose-landmark Jacobians
- [ ] Explain why the first pose must be fixed

## 3. Code

Work in `3_code/octave/`. **The code, with file and line: [Solutions 12](2_solutions/solutions12.md#sheet-10-the-code).**

- [ ] Task 1: `compute_global_error.m` and the two `linearize_..._constraint.m` files
- [ ] Task 2: `linearize_and_solve.m`, `lsSLAM.m`

Run it from the main folder:

```bash
cd 12_graph_slam/3_code/octave && octave --no-gui lsSLAM.m
```

## 4. Build

![My drive before and after closing the loops](4_project/images/close_loop.png)

**🤖 Project guide: [project12.md](4_project/project12.md)** · [finished version](4_project/ws12_solution/src/my_robot)

- [ ] Copy the robot (step 1)
- [ ] Write `pose_graph.py` and pass the tests (step 2)
- [ ] Run it on the course data (step 3)
- [ ] Close the loops in my own drive (step 4)

## Done when

- [ ] My final errors are close to the table in sheet 10
