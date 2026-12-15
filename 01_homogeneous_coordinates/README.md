# 01 · Homogeneous coordinates

Write any robot pose as a matrix, and move between frames by multiplying.

[🗺 Roadmap](../README.md) · [02 →](../02_bayes_filter/README.md)

## 1. Study

- [ ] Watch lecture 2 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam02-homegenous.pdf) (focus on slides 12–20)
- [ ] [Sheet 1](1_study/sheet01.pdf)
- [ ] [Octave cheatsheet](1_study/octave_cheatsheet.pdf)
- [ ] [Optional: course intro](1_study/slam01-intro.pdf)

## 2. Solve by hand

Put your photos in `2_solutions/`.

- [ ] Why can't a 2×2 matrix do a translation? What does the extra 1 fix?
- [ ] Derive the inverse of T using only R and t
- [ ] "Move 1 m, then turn 90°" vs "turn 90°, then move 1 m": sketch both, multiply both
- [ ] Sheet 1, exercise 3(b): relative pose from p1 to p2
- [ ] Sheet 1, exercise 3(c): find the landmark

## 3. Code

Work in `3_code/octave/`.

- [ ] Fill in `motion_command.m` (exercise 2)
- [ ] Write `v2t.m` and `t2v.m`, then chain four transforms (exercise 3a)

Run it from the main folder:

```bash
cd 01_homogeneous_coordinates/3_code/octave && octave --no-gui main.m
```

## 4. Build

- [ ] Python geometry toolkit that every later step imports
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] I can write T and its inverse without notes
- [ ] I can convert a point robot → world and world → robot
