# Project 10 · FastSLAM against my EKF SLAM

The same recording with pillars as in steps 03 to 06. Who makes the better map, and who is faster?

[← Back to the checklist](../README.md)

![Pillars found by EKF SLAM and FastSLAM](images/versus.png)

## How it uses the lecture

| Lecture 12 | In `fastslam.py` |
|---|---|
| Every particle has its own map | `mu` and `sigma`: one small EKF per pillar |
| Sample the motion | `predict` |
| EKF for the pillar | `see` |
| Weight | `log_w`: how surprising was the measurement? |
| Resample only when needed | The `if` in `correct` |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/10_fastslam/4_project
cp -r ws10_solution/src/my_robot ws10/src/
cd ws10/src/my_robot/my_robot && rm fastslam.py
```

**Source only one workspace in a terminal.**

## Step 2. Write FastSLAM

Create `fastslam.py` in that folder:

```python
"""FastSLAM 1.0: every particle has its own path and its own map. Sheet 8, in Python.

All particles are in the same numpy arrays, so there is no loop over the particles.
"""
import numpy as np

from my_robot.geometry import normalize_angle
from my_robot.motion_model import noise_sizes
from my_robot.world import SIGMA_BEARING, SIGMA_RANGE

Q = np.diag([SIGMA_RANGE ** 2, SIGMA_BEARING ** 2])


class FastSLAM:
    def __init__(self, pillars, particles=100, seed=None):
        self.rng = np.random.default_rng(seed)
        self.poses = np.zeros((particles, 3))
        self.log_w = np.zeros(particles)                     # log of the weights: no tiny numbers
        self.mu = np.zeros((particles, pillars + 1, 2))      # one small EKF per pillar (number 1, 2, ...)
        self.sigma = np.zeros((particles, pillars + 1, 2, 2))
        self.seen = set()

    def predict(self, motion):
        """Every particle makes the motion with its own noise."""
        r1, t, r2 = self.rng.normal(motion, noise_sizes(*motion), self.poses.shape).T
        direction = self.poses[:, 2] + r1
        self.poses += np.array([t * np.cos(direction), t * np.sin(direction), r1 + r2]).T
        self.poses[:, 2] = normalize_angle(self.poses[:, 2])

    def correct(self, landmarks):
        for number, distance, bearing in landmarks:
            self.see(int(number), distance, bearing)
        w = np.exp(self.log_w - self.log_w.max())
        w /= w.sum()
        if 1 / np.sum(w ** 2) < len(w) / 2:  # resample only when few particles do all the work
            self.resample(w)

    def see(self, number, distance, bearing):
        if number not in self.seen:  # first time: put it on every map
            a = self.poses[:, 2] + bearing
            self.mu[:, number] = self.poses[:, :2] + distance * np.array([np.cos(a), np.sin(a)]).T
            _, H = self.expected(number)
            H_inv = np.linalg.inv(H)
            self.sigma[:, number] = H_inv @ Q @ H_inv.transpose(0, 2, 1)
            self.seen.add(number)
            return
        expected, H = self.expected(number)
        Ht, sigma = H.transpose(0, 2, 1), self.sigma[:, number]
        S = H @ sigma @ Ht + Q
        K = sigma @ Ht @ np.linalg.inv(S)
        dz = np.array([distance, bearing]) - expected
        dz[:, 1] = normalize_angle(dz[:, 1])
        self.mu[:, number] += (K @ dz[:, :, None])[:, :, 0]
        self.sigma[:, number] = (np.eye(2) - K @ H) @ sigma
        fit = np.sum(dz * np.linalg.solve(S, dz[:, :, None])[:, :, 0], axis=1)
        self.log_w += -0.5 * fit - 0.5 * np.log(np.linalg.det(2 * np.pi * S))

    def expected(self, number):
        """What should every particle see, and the Jacobian for the pillar (measurement_model.m)."""
        dx, dy = (self.mu[:, number] - self.poses[:, :2]).T
        q = dx ** 2 + dy ** 2
        r = np.sqrt(q)
        z = np.array([r, normalize_angle(np.arctan2(dy, dx) - self.poses[:, 2])]).T
        return z, np.array([[dx / r, dy / r], [-dy / q, dx / q]]).transpose(2, 0, 1)

    def resample(self, w):
        """Low variance resampling, the same as in step 09."""
        n = len(w)
        pick = np.minimum(np.searchsorted(np.cumsum(w), (self.rng.random() + np.arange(n)) / n), n - 1)
        self.poses, self.mu, self.sigma = self.poses[pick], self.mu[pick], self.sigma[pick]
        self.log_w = np.zeros(n)

    @property
    def best(self):
        """The particle with the best weight: its path and map belong together."""
        return int(np.argmax(self.log_w))
```

```bash
cd ~/Documents/MyJourneyToASLAMengineer/10_fastslam/4_project/ws10
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `22 passed`.

## Step 3. Compare

The recording is from [project 03](../../03_kalman_filter_ekf/4_project/project03.md), step 5. If I haven't made one yet, there is one on this computer in `ws03_solution/run1`.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/10_fastslam/4_project/ws10
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run my_robot versus ../../../03_kalman_filter_ekf/4_project/ws03_solution/run1
```

## Results

FastSLAM is random, so these are averages of 10 runs:

| | Path error | Map error | Time per step |
|---|---|---|---|
| EKF SLAM (step 04) | 1.37 m | 0.79 m | 0.8 ms |
| FastSLAM, 10 particles | 2.10 m | 1.78 m | 1.6 ms |
| FastSLAM, 100 particles | 1.55 m | 1.37 m | 2.7 ms |
| FastSLAM, 1000 particles | 1.33 m | 0.61 m | 11.1 ms |

In the picture, 10 particles look good. That is one lucky run.

Time per step with many pillars:

| Pillars | EKF SLAM | FastSLAM, 100 particles |
|---|---|---|
| 8 | 1.5 ms | 6.6 ms |
| 100 | 8.2 ms | 5.1 ms |
| 400 | **377.8 ms** | **4.8 ms** |

## Who wins?

- **Few pillars:** EKF SLAM. It is as good, and faster.
- **Many pillars:** FastSLAM. The EKF has one huge matrix, so it gets slow very quickly. FastSLAM only touches the pillars it sees.

## Think about it

1. Why does FastSLAM need more particles for a longer drive?
2. What is lost when a particle dies?
