# Project 05 · UKF against EKF

Is a filter without Jacobians better? Both filters get exactly the same recording.

[← Back to the checklist](../README.md)

![Samples, EKF and unscented transform](images/unscented.png)

## How it uses lecture 6 and sheets 5 and 6

| Lecture or sheet | In the project |
|---|---|
| `compute_sigma_points.m` | `sigma_points` |
| Average angles with atan2 | `mean_with_angle` |
| `prediction_step.m`, `correction_step.m` | `ukf.py` |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/05_unscented_kf/4_project
cp -r ws05_solution/src/my_robot ws05/src/
cd ws05/src/my_robot/my_robot && rm unscented.py ukf.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the unscented transform

Create `unscented.py` in that folder:

```python
"""The unscented transform: sheet 5, in Python."""
import numpy as np


def sigma_points(mu, sigma, lam=1.0):
    """The mean, plus and minus one step in every direction. One point per row."""
    n = len(mu)
    spread = np.linalg.cholesky((n + lam) * sigma).T
    points = np.vstack([mu, mu + spread, mu - spread])
    weights = np.full(2 * n + 1, 1 / (2 * (n + lam)))
    weights[0] = lam / (n + lam)
    return points, weights


def mean_with_angle(points, weights, angle):
    """Weighted mean. Column number `angle` is an angle, so average its sin and cos."""
    mean = weights @ points
    mean[angle] = np.arctan2(weights @ np.sin(points[:, angle]), weights @ np.cos(points[:, angle]))
    return mean
```

## Step 3. Write the UKF

Create `ukf.py`:

```python
"""Unscented Kalman filter. Same inputs and outputs as ekf.py, but no Jacobians."""
import numpy as np

from my_robot.ekf import Q
from my_robot.geometry import normalize_angle
from my_robot.models import g, h
from my_robot.motion_model import noise_sizes
from my_robot.unscented import mean_with_angle, sigma_points


def difference(points, mean, angle):
    d = points - mean
    d[:, angle] = [normalize_angle(a) for a in d[:, angle]]
    return d


class UKF:
    def __init__(self, mu=(0, 0, 0), sigma=1e-6 * np.eye(3)):
        self.mu = np.array(mu, dtype=float)
        self.sigma = np.array(sigma, dtype=float)

    def predict(self, motion):
        # Pose and motion are both uncertain, so make points for all six numbers
        both = np.concatenate([self.mu, motion])
        sigma = np.zeros((6, 6))
        sigma[:3, :3] = self.sigma
        sigma[3:, 3:] = np.diag(np.square(noise_sizes(*motion)) + 1e-12)
        points, w = sigma_points(both, sigma)
        moved = np.array([g(p[:3], p[3:]) for p in points])
        self.mu = mean_with_angle(moved, w, angle=2)
        d = difference(moved, self.mu, angle=2)
        self.sigma = d.T @ (w[:, None] * d)

    def correct(self, z, pillar):
        points, w = sigma_points(self.mu, self.sigma)
        expected = np.array([h(p, pillar) for p in points])
        z_mean = mean_with_angle(expected, w, angle=1)
        dz = difference(expected, z_mean, angle=1)
        dx = difference(points, self.mu, angle=2)
        S = dz.T @ (w[:, None] * dz) + Q
        K = dx.T @ (w[:, None] * dz) @ np.linalg.inv(S)  # Kalman gain
        surprise = z - z_mean
        surprise[1] = normalize_angle(surprise[1])
        self.mu = self.mu + K @ surprise
        self.mu[2] = normalize_angle(self.mu[2])
        self.sigma = self.sigma - K @ S @ K.T
        self.sigma = (self.sigma + self.sigma.T) / 2  # keep it symmetric
```

It has the same `predict` and `correct` as `EKF`, so the rest of the code doesn't notice the difference. It uses `g` and `h` from project 03, but no Jacobian.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/05_unscented_kf/4_project/ws05
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `16 passed`.

## Step 4. One very uncertain landmark

No robot needed:

```bash
ros2 run my_robot unscented_demo
```

A landmark is 5 m away, but its direction is uncertain by 0.5 rad (29°). Where is it on average?

| | y |
|---|---|
| Truth (5000 samples) | 4.41 |
| EKF | **5.00** |
| Unscented, only 5 points | **4.41** |

The samples lie on a bow. The EKF draws a straight line through it, so it is 0.6 m off.

## Step 5. The same recording through both

The recording is from [project 03](../../03_kalman_filter_ekf/4_project/project03.md), step 5. If I haven't made one yet, there is one on this computer in `ws03_solution/run1`.

```bash
ros2 run my_robot compare ../../../03_kalman_filter_ekf/4_project/ws03_solution/run1
```

| | EKF | UKF |
|---|---|---|
| Average error | 0.206 m | 0.208 m |
| Inside the 95% ellipse | 97% | 97% |
| Time per step | 0.7 ms | 2.8 ms |
| Error in the first 100 steps, with a bad starting guess (0.5 m, 57°) | 0.055 m | 0.052 m |

## So who wins?

**On this robot, nobody.** The UKF is four times slower and not really more accurate.

The steps are short (10 cm) and the pillars fix the pose all the time. So the uncertainty stays small, and a small piece of a curve is almost a straight line.

The UKF wins when the uncertainty is **big**, as in step 4. It also helps when the Jacobians are hard to derive.

## Think about it

1. In `unscented_demo.py`, change 0.5 rad to 0.05 rad. Does the EKF still lose?
2. Why does `predict` need points for six numbers, not three?
