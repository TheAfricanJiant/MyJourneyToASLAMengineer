# Solutions 07 · The model behind the comparison

Questions and reference solutions for step 07. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

There is no exercise sheet for this step. This page is the maths behind [project 07](../4_project/project07.md).

## Wheels and IMU together

**Question:** Extend the state with the speeds. What are the Jacobian and the sensor matrices?

![Handwritten model with wheels and IMU](s07_model.png)

## What robot_localization does

It uses the same filter with a bigger state: 15 numbers, because it also works in 3D.

| | My filter | `robot_localization` |
|---|---|---|
| State | x, y, θ, v, ω | x, y, z, 3 angles, 6 speeds, 3 accelerations |
| In 2D | Always | `two_d_mode: true` sets the 3D numbers to zero |
| Motion | Constant speed | Constant acceleration |
| Which sensor measures what | `correct(OMEGA, ...)` | `imu0_config: [false, ... true, ...]` |
| Landmarks or a map | Steps 03 and 04 | No |

So `imu0_config` is the matrix H: each `true` is one row with a 1 in it.
