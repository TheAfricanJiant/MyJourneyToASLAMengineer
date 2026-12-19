# Project 04 · Build the map while driving

Same robot and pillars as project 03, but now nobody tells the robot where the pillars are.

[← Back to the checklist](../README.md)

![The map before and after closing the loop](images/slam.png)

Do [sheet 4 in Octave](../2_solutions/solutions04.md#sheet-4-the-code) first. This project is the same filter in Python.

## How it uses lecture 5 and sheet 4

| Lecture or sheet 4 | In the project |
|---|---|
| State: robot and landmarks | `mu` has 3 + 2·8 = 19 numbers |
| `prediction_step.m` | `predict`: only the robot part changes |
| `correction_step.m` | `correct`: new pillars first, then the update |
| Landmark part of H | Minus the robot part |
| Closing the loop | The ellipses shrink when pillar 8 comes back |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/04_ekf_slam/4_project
cp -r ws04_solution/src/my_robot ws04/src/
cd ws04/src/my_robot/my_robot && rm ekf_slam.py
```

**Source only one workspace in a terminal.**

## Step 2. Write EKF SLAM

Create `ekf_slam.py` in that folder:

```python
"""EKF SLAM: the robot AND the pillars are in the state. Sheet 4, in Python.

mu = [x, y, theta, pillar 1 x, pillar 1 y, pillar 2 x, pillar 2 y, ...]
"""
import numpy as np

from my_robot.geometry import normalize_angle
from my_robot.models import g, h, jacobian_G, jacobian_H, jacobian_V
from my_robot.motion_model import noise_sizes
from my_robot.world import SIGMA_BEARING, SIGMA_RANGE

INF = 1000.0  # "I have no idea where this pillar is"


class EKFSlam:
    def __init__(self, pillars, R=None, Q=(SIGMA_RANGE ** 2, SIGMA_BEARING ** 2)):
        """pillars: how many. R: fixed motion noise (sheet 4), or None for the noise of project 02."""
        n = 3 + 2 * pillars
        self.mu = np.zeros(n)
        self.sigma = np.diag([1e-6] * 3 + [INF] * (n - 3))
        self.seen = set()
        self.R, self.Q = R, Q

    def at(self, number):
        """Where pillar `number` (1, 2, ...) is in the state."""
        return slice(1 + 2 * number, 3 + 2 * number)

    def predict(self, motion):
        G = np.eye(len(self.mu))  # pillars don't move
        G[:3, :3] = jacobian_G(self.mu[:3], motion)
        if self.R is None:
            V = jacobian_V(self.mu[:3], motion)
            R = V @ np.diag(np.square(noise_sizes(*motion))) @ V.T
        else:
            R = self.R
        self.mu[:3] = g(self.mu[:3], motion)
        self.sigma = G @ self.sigma @ G.T
        self.sigma[:3, :3] += R

    def correct(self, landmarks):
        """landmarks: list of (number, range, bearing), all from the same moment."""
        if len(landmarks) == 0:
            return
        H, surprise = [], []
        for number, distance, bearing in landmarks:
            number = int(number)
            at = self.at(number)
            if number not in self.seen:  # first time: put it on the map
                a = self.mu[2] + bearing
                self.mu[at] = self.mu[:2] + distance * np.array([np.cos(a), np.sin(a)])
                self.seen.add(number)
            robot_part = jacobian_H(self.mu[:3], self.mu[at])
            Hi = np.zeros((2, len(self.mu)))
            Hi[:, :3] = robot_part
            Hi[:, at] = -robot_part[:, :2]  # moving the pillar is the opposite of moving the robot
            expected = h(self.mu[:3], self.mu[at])
            H.append(Hi)
            surprise += [distance - expected[0], normalize_angle(bearing - expected[1])]
        H = np.vstack(H)
        Q = np.diag(list(self.Q) * len(landmarks))
        K = self.sigma @ H.T @ np.linalg.inv(H @ self.sigma @ H.T + Q)
        self.mu = self.mu + K @ np.array(surprise)
        self.mu[2] = normalize_angle(self.mu[2])
        self.sigma = (np.eye(len(self.mu)) - K @ H) @ self.sigma
```

Compare it with `ekf.py` from project 03. The formulas are the same. Only the matrices are bigger.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/04_ekf_slam/4_project/ws04
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `12 passed`.

## Step 3. Check it against Octave

Run my Python filter on the course data:

```bash
ros2 run my_robot course_data ~/Documents/MyJourneyToASLAMengineer/04_ekf_slam/3_code/data/sensor_data.dat
```

**Expect:** `[5.0224 4.619  1.5421]`, the same as Octave.

## Step 4. Drive

In each terminal, first run:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/04_ekf_slam/4_project/ws04
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

| Terminal | Run |
|---|---|
| 1 | `ros2 launch my_robot sim.launch.py blind:=false` |
| 2 | `ros2 run my_robot slam` |
| 3 | `ros2 run my_robot drive_path` |

Watch terminal 2 for `loop closed`. At the end, press **Ctrl+C** there. It saves `slam.png`. If a red error appears after Ctrl+C but it also says `Saved`, everything is fine.

## Result

In the picture at the top, left is just before the loop closes. The robot (green) thinks it is more than 1 m away from the true path.

Then it sees pillar 8 again, which it knows well from the start. On the right, the robot is back in the right place, and **all** the ellipses are smaller, also for pillars it can't see.

| | This run | Typical (40 simulated runs) |
|---|---|---|
| Average error of the pillars | 0.88 m | 0.42 m |

The map is not perfect. Pillars 4 and 5 are still about 1 m off, and their ellipses are a bit too small. This is a known weakness: the EKF becomes too sure of itself, because its Jacobians are only approximate.

## Think about it

1. Set the blocks between pillars in `sigma` to zero after every step. What happens when the loop closes?
2. What would go wrong if the robot mixed up two pillars?
3. How big is `sigma` with 1000 pillars?

Question 3 is why steps 06, 10 and 12 exist.
