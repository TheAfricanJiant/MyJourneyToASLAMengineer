# Project 11 · Calibrate my robot's wheels

Somebody typed the wrong wheel sizes into my robot. Gauss-Newton finds the right ones from one drive.

[← Back to the checklist](../README.md)

![Path with the wrong and the calibrated wheels](images/calibrate.png)

## How it uses the lecture

| Lecture 14 | In the project |
|---|---|
| Unknowns x | Radius left, radius right, distance between the wheels |
| Error e | What the wheels say, minus the true motion |
| Jacobian J | `calibration_error` in `wheels.py` |
| H·Δx = −b | `gauss_newton` in `least_squares.py` |

The maths is on [one page](../2_solutions/solutions11.md). Sheet 9 searches a 3 × 3 matrix. Here I search real sizes in millimetres.

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/11_least_squares/4_project
cp -r ws11_solution/src/my_robot ws11/src/
cd ws11/src/my_robot/my_robot && rm least_squares.py wheels.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the solver

Create `least_squares.py` in that folder. Step 12 builds on the same idea:

```python
"""Gauss-Newton: find the x with the smallest total error. Lecture 14. No ROS in here."""
import numpy as np


def gauss_newton(error_and_jacobian, x, iterations=20, small=1e-8):
    """error_and_jacobian(x) gives e (all errors) and J (how e changes when x changes).

    Errors must already be divided by their sigma: then an error of 1 is "normal", and Omega = 1.
    """
    x = np.array(x, float)
    history = []
    for _ in range(iterations):
        e, J = error_and_jacobian(x)
        history.append(e @ e)
        H = J.T @ J
        b = J.T @ e
        dx = np.linalg.solve(H, -b)
        x = x + dx
        if np.abs(dx).max() < small:
            break
    return x, history
```

## Step 3. Write the wheels

Create `wheels.py`:

```python
"""Wheel odometry from the angles of the two wheels, and how to calibrate it. Sheet 9 for a real robot."""
import numpy as np

from my_robot.geometry import t2v, v2t

SIGMA_DRIVE = 0.005  # how well I know the true motion between two scans [m]
SIGMA_TURN = 0.005   # [rad]


def motion(x, turned):
    """x = (radius left, radius right, distance between the wheels).
    turned: how far both wheels turned [rad], N x 2. Returns distance and turn, N x 2."""
    left, right = turned[:, 0] * x[0], turned[:, 1] * x[1]
    return np.array([(left + right) / 2, (right - left) / x[2]]).T


def calibration_error(x, turned, true_motion):
    """For Gauss-Newton: error and Jacobian of every step."""
    e = (motion(x, turned) - true_motion) / [SIGMA_DRIVE, SIGMA_TURN]
    left, right = turned.T
    J_drive = np.array([left / 2, right / 2, 0 * left]).T / SIGMA_DRIVE
    J_turn = np.array([-left / x[2], right / x[2], -(right * x[1] - left * x[0]) / x[2] ** 2]).T / SIGMA_TURN
    return np.hstack([e[:, 0], e[:, 1]]), np.vstack([J_drive, J_turn])


def path(x, turned):
    """Chain all the small motions (compute_trajectory.m)."""
    poses = [np.zeros(3)]
    for distance, turn in motion(x, turned):
        half = v2t([0, 0, turn / 2])  # on an arc: half of the turn, drive, the other half
        poses.append(t2v(v2t(poses[-1]) @ half @ v2t([distance, 0, 0]) @ half))
    return np.array(poses)
```

```bash
cd ~/Documents/MyJourneyToASLAMengineer/11_least_squares/4_project/ws11
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `15 passed`.

## Step 4. Calibrate

The recording `drive1` is from [project 08](../../08_grid_maps/4_project/project08.md). There is one on this computer in `ws08_solution/drive1`. If I made my own, I use `ws08` in the path.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/11_least_squares/4_project/ws11
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run my_robot calibrate ../../../08_grid_maps/4_project/ws08_solution/drive1
```

## Results

| | Radius left | Radius right | Distance between wheels |
|---|---|---|---|
| Wrong | 55.00 mm | 52.00 mm | 330.00 mm |
| **Calibrated** | **49.97 mm** | **49.97 mm** | **287.64 mm** |
| In the URDF | 50.00 mm | 50.00 mm | 280.00 mm |

| | Average path error | At the end |
|---|---|---|
| Wrong wheels | 12.82 m | 25.99 m |
| Calibrated wheels | 0.25 m | 0.40 m |

It learns from the first half of the drive only. The errors are for the whole drive.

**Why not 280 mm?** Probably because the wheels really slip a little when the robot turns. Then the robot behaves as if its wheels were further apart, and for odometry that is the number I need.

## Think about it

1. The total error goes 3949 → 639 → 562 → 562. Why so few steps?
2. On a real robot there is no true pose. What could I use instead? (Sheet 9 uses scan matching.)
