# Solutions 01 · Homogeneous coordinates

Questions and reference solutions for step 01. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [Q1](#q1-the-extra-1) · [Q2](#q2-the-inverse) · [Q3](#q3-order-matters) · [3(b)](#exercise-3b-relative-pose) · [3(c)](#exercise-3c-the-landmark)

**Code:** [Exercise 2](#exercise-2-odometry-model) · [Exercise 3(a)](#exercise-3a-v2t-and-t2v)

## Solved by hand

### Q1 The extra 1

**Question:** Why can't a 2×2 matrix do a translation? What does the extra 1 fix?

**Answer:** A 2×2 matrix always leaves the origin where it is. The extra 1 multiplies the translation, so it gets added.

![Handwritten solution to question 1](q1_why_the_extra_1.png)

### Q2 The inverse

**Question:** Derive the inverse of T using only R and t.

**Answer:** The rotation part is Rᵀ and the translation part is −Rᵀt.

![Handwritten solution to question 2](q2_inverse.png)

### Q3 Order matters

**Question:** Compare "move 1 m, then turn 90°" with "turn 90°, then move 1 m".

**Answer:** The first ends at (1, 0), the second at (0, 1). Both face 90°.

![Handwritten solution to question 3](q3_order_matters.png)

### Exercise 3(b) Relative pose

**Question:** Given two robot poses p1 and p2, how do you get the relative transformation from p1 to p2?

**Answer:** T₁₂ = T₁⁻¹ · T₂

![Handwritten solution to exercise 3(b)](q4_exercise_3b.png)

### Exercise 3(c) The landmark

**Question:** The robot is at (1, 1, π/2) and sees a landmark at z = (2, 0) in its own frame. Where is the landmark?

**Answer:** At (1, 3).

![Handwritten solution to exercise 3(c)](q5_exercise_3c.png)

## Exercise 2: odometry model

**Question:** I know where the robot was and how it moved. Where is it now? (No noise.)

### The idea

Each movement `u` has three parts: turn by `r1`, drive `t`, turn by `r2`.

The robot drives after the first turn, so it drives in the direction θ + r1:

```
x_new = x + t · cos(θ + r1)
y_new = y + t · sin(θ + r1)
θ_new = θ + r1 + r2
```

`r2` only changes the heading, because turning on the spot doesn't move the robot.

### What does this line in main.m do?

```octave
x = motion_command(x, data.timestep(t).odometry);
```

Read it from right to left:

| Part | Meaning |
|---|---|
| `data` | Everything read from `sensor_data.dat` |
| `.timestep(t)` | Only step number `t` |
| `.odometry` | Only the movement of that step: `r1`, `t` and `r2` |
| `motion_command(x, ...)` | Takes the old pose `x` and that movement, and calculates the new pose |
| `x =` | Saves the new pose over the old one |

In the loop, the new pose becomes the old pose of the next step. That is how 330 small movements become one path.

Two things are called `t`: in `main.m` it is the step number, and in `u.t` it is the distance driven.

### Why the order matters

x and y need the **old** θ. If θ is updated first, `r1` and `r2` are already inside it, and the robot drives in the wrong direction. Saving the direction first avoids this.

### Check by hand

Start at (1, 2) with θ = 0°. Turn 90°, drive 2 m, turn 90°.

- direction = 0° + 90° = 90°
- x = 1 + 2·cos 90° = **1**
- y = 2 + 2·sin 90° = **4**
- θ = 0° + 90° + 90° = **180°**

If θ is updated first, the direction becomes 180° + 90° = 270°, which gives (1, 0). That is wrong: the robot would drive down instead of up.

### Test

Run these from `3_code/octave/`.

**1. The hand example.** Expect 1, 4 and 3.1416 (180° in radians).

```bash
octave --no-gui --eval "addpath('tools'); u.r1=pi/2; u.t=2; u.r2=pi/2; x = motion_command([1; 2; 0], u)"
```

**2. The first 20 steps.** In `main.m`, line 25, use `for t = 1:20`, then run `octave --no-gui main.m`.

The data has 330 steps and every step saves a picture. 20 steps take a few seconds instead of about a minute, so mistakes show up quickly.

**3. All the steps.** Put line 25 back to `for t = 1:size(data.timestep, 2)` and run it again.

| Run | x | y | θ |
|---|---|---|---|
| 20 steps | 0.9802 | 1.4720 | 1.5481 |
| All 330 steps | 5.0555 | 4.7930 | 1.5643 |

### Result

Red is the robot, black crosses are landmarks, and blue lines go to the landmarks it sees at that moment.

![The robot at step 330](exercise2_last_step.png)

The pictures are saved in `3_code/plots/`. To turn them into a video, run this from `3_code/plots/`:

```bash
ffmpeg -framerate 10 -i odom_%03d.png -pix_fmt yuv420p odom.mp4
```

**🎬 [Watch my video](../3_code/plots/odom.mp4)**

### Code

File: [`3_code/octave/motion_command.m`](../3_code/octave/motion_command.m)

```octave
function [x] = motion_command(x, u)
% Updates the robot pose according to the motion model
% x: 3x1 vector representing the robot pose [x; y; theta]
% u: struct containing odometry reading (r1, t, r2).
% Use u.r1, u.t, and u.r2 to access the rotation and translation values

% Direction of the drive: old heading plus the first turn
direction = x(3) + u.r1;

% Drive: split the distance into its x and y parts
x(1) = x(1) + u.t * cos(direction);
x(2) = x(2) + u.t * sin(direction);

% Final heading: both turns, kept between -pi and pi
x(3) = normalize_angle(x(3) + u.r1 + u.r2);

end
```

Other files: [`main.m`](../3_code/octave/main.m) runs the loop, [`plot_state.m`](../3_code/octave/tools/plot_state.m) draws each picture, and [`normalize_angle.m`](../3_code/octave/tools/normalize_angle.m) wraps the angle.

## Exercise 3(a): v2t and t2v

**Question:** Write `v2t` (pose to matrix) and `t2v` (matrix to pose). Test them by chaining four transformations.

### v2t

File: [`3_code/octave/v2t.m`](../3_code/octave/v2t.m). Replace **line 6** (the `%TODO`) with:

```octave
c = cos(p(3));
s = sin(p(3));
T = [c, -s, p(1);
     s,  c, p(2);
     0,  0, 1];
```

The top-left 2×2 block is the rotation, and the last column is the position. This is the matrix from the sheet.

### t2v

File: [`3_code/octave/t2v.m`](../3_code/octave/t2v.m). Replace **line 6** (the `%TODO`) with:

```octave
p = [T(1,3); T(2,3); atan2(T(2,1), T(1,1))];
```

x and y are in the last column. The first column holds sin θ and cos θ, so `atan2(sin, cos)` gives θ. A plain `atan` can't tell 45° from 225°.

### Test

File: [`3_code/octave/chain_test.m`](../3_code/octave/chain_test.m), ready to run. From `3_code/octave/`:

```bash
octave --no-gui chain_test.m
```

| Test | Expect |
|---|---|
| 1. Pose to matrix and back | 2, -1, 0.5 |
| 2. Four chained transforms | 1, 2, 2.3562 (135°) |
| 3. Exercise 3(b) | 2, 0, 1.5708 (90°) |
| 4. Exercise 3(c) | 1, 3, 1 |

In test 3, the 0 may print as `1.1102e-16`. That is a tiny rounding error, so read it as 0.

The chain in test 2 is: move 1 m, turn 90°, move 2 m, turn 45°. Multiply from left to right, in the order the robot moves.
