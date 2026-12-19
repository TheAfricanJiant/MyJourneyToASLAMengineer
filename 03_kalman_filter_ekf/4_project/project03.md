# Project 03 · Find the robot with an EKF

The robot knows where eight pillars are. With noisy wheels and a noisy landmark sensor, it keeps track of its own pose.

[← Back to the checklist](../README.md)

![The robot among the pillars](images/robot.png)

## What is new

- In project 02 the belief was 201 numbers, for one direction only. Now it is a bell curve: 3 numbers for the pose, and a 3×3 matrix for the uncertainty.
- **Landmark sensor:** range, bearing and id of every pillar within 3 m, like the `SENSOR` lines of the course data. A small node calculates it from the true pose and adds noise. The filter never gets the true pose.
- The side sensor of project 02 is gone, because this step doesn't need it.

## How it uses lecture 4 and sheet 3

| Lecture or sheet 3 | In the project |
|---|---|
| Exercise 2(a): G | `jacobian_G` in `models.py` |
| Exercise 2(b): H | `jacobian_H` in `models.py` |
| Predict and correct | `ekf.py`, two short functions |
| The Kalman gain | One line in `correct` |
| The noise from project 02 | `V @ M @ V.T` in `predict` |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/03_kalman_filter_ekf/4_project
cp -r ws03_solution/src/my_robot ws03/src/
cd ws03/src/my_robot/my_robot && rm models.py ekf.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the models

Create `models.py` in that folder:

```python
"""Motion g, sensor h, and their Jacobians. Sheet 3, exercise 2."""
import numpy as np

from my_robot.geometry import normalize_angle


def g(pose, motion):
    """Where am I after turn r1, drive t, turn r2?"""
    x, y, theta = pose
    r1, t, r2 = motion
    return np.array([x + t * np.cos(theta + r1),
                     y + t * np.sin(theta + r1),
                     normalize_angle(theta + r1 + r2)])


def jacobian_G(pose, motion):
    """How the new pose changes when the OLD POSE changes. Exercise 2(a)."""
    a, t = pose[2] + motion[0], motion[1]
    return np.array([[1, 0, -t * np.sin(a)],
                     [0, 1, t * np.cos(a)],
                     [0, 0, 1]])


def jacobian_V(pose, motion):
    """How the new pose changes when the MOTION (r1, t, r2) changes."""
    a, t = pose[2] + motion[0], motion[1]
    return np.array([[-t * np.sin(a), np.cos(a), 0],
                     [t * np.cos(a), np.sin(a), 0],
                     [1, 0, 1]])


def h(pose, pillar):
    """Which range and bearing do I expect for this pillar?"""
    dx, dy = pillar[0] - pose[0], pillar[1] - pose[1]
    return np.array([np.hypot(dx, dy), normalize_angle(np.arctan2(dy, dx) - pose[2])])


def jacobian_H(pose, pillar):
    """How the expected range and bearing change when the pose changes. Exercise 2(b)."""
    dx, dy = pillar[0] - pose[0], pillar[1] - pose[1]
    q = dx ** 2 + dy ** 2
    r = np.sqrt(q)
    return np.array([[-dx / r, -dy / r, 0],
                     [dy / q, -dx / q, -1]])
```

`jacobian_V` is new. The sheet gives the noise of x, y and θ directly. Here the noise is in r1, t and r2, and V translates it to x, y and θ.

## Step 3. Write the EKF

Create `ekf.py`:

```python
"""Extended Kalman filter: where am I, if I know where the pillars are?"""
import numpy as np

from my_robot.geometry import normalize_angle
from my_robot.models import g, h, jacobian_G, jacobian_H, jacobian_V
from my_robot.motion_model import noise_sizes
from my_robot.world import SIGMA_BEARING, SIGMA_RANGE

Q = np.diag([SIGMA_RANGE ** 2, SIGMA_BEARING ** 2])  # sensor noise


class EKF:
    def __init__(self, mu=(0, 0, 0), sigma=1e-6 * np.eye(3)):
        self.mu = np.array(mu, dtype=float)
        self.sigma = np.array(sigma, dtype=float)

    def predict(self, motion):
        G, V = jacobian_G(self.mu, motion), jacobian_V(self.mu, motion)
        M = np.diag(np.square(noise_sizes(*motion)))  # noise of r1, t, r2 from project 02
        self.mu = g(self.mu, motion)
        self.sigma = G @ self.sigma @ G.T + V @ M @ V.T

    def correct(self, z, pillar):
        H = jacobian_H(self.mu, pillar)
        K = self.sigma @ H.T @ np.linalg.inv(H @ self.sigma @ H.T + Q)  # Kalman gain
        surprise = z - h(self.mu, pillar)
        surprise[1] = normalize_angle(surprise[1])
        self.mu = self.mu + K @ surprise
        self.mu[2] = normalize_angle(self.mu[2])
        self.sigma = (np.eye(3) - K @ H) @ self.sigma
```

- `surprise` is what I saw minus what I expected. K decides how much of it I believe.
- The angle needs `normalize_angle` twice: in the surprise, and in θ.

Build and test. The tests check every Jacobian with tiny steps:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/03_kalman_filter_ekf/4_project/ws03
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `9 passed`.

## Step 4. Drive

In each terminal, first run:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/03_kalman_filter_ekf/4_project/ws03
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

| Terminal | Run |
|---|---|
| 1 | `ros2 launch my_robot sim.launch.py` |
| 2 | `ros2 run my_robot localizer` |
| 3 | `ros2 bag record -o run1 /odom_noisy /ground_truth /landmarks` |
| 4 | `ros2 run my_robot drive_path` |

Start terminal 4 last. After about one minute it says `lap done`. Then press **Ctrl+C** in terminals 2 and 3. Terminal 2 saves `ekf.png`. If a red error appears after Ctrl+C but it also says `Saved`, everything is fine.

**Keep `run1`:** steps 05 and 06 use this recording. To record again, delete or rename the old `run1` first.

To see the ellipse live, open `rviz2`, set **Fixed Frame** to `odom`, and add the topic `/filter_pose`.

## Result

| | Average position error |
|---|---|
| Noisy odometry alone | 1.38 m |
| My EKF | **0.21 m** |

The true pose was inside the 95% ellipse 96% of the time, so the filter is honest about its uncertainty.

![The EKF path and its error](images/ekf.png)

From step 100 to 150 the landmark sensor is switched off. The ellipse grows, like in project 02 without a door. At the first pillar it snaps back.

## Think about it

1. In the `Q` line of `ekf.py`, write `0.005` instead of `SIGMA_BEARING`, ten times too small. Is the truth still inside the ellipse?
2. Why does the error of the odometry keep growing, but the error of the EKF doesn't?
3. What if nobody tells the robot where the pillars are?

Question 3 is [SLAM](../../04_ekf_slam/README.md).
