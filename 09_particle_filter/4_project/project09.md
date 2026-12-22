# Project 09 · ⭐ Find the robot with particles

The robot wakes up somewhere in the house and doesn't know where. 6000 guesses find it. Then I compare with AMCL, the standard ROS package.

[← Back to the checklist](../README.md)

![Particles at three times, and the error](images/localize.png)

## How it uses the lecture

| Lecture 11 | In `particle_filter.py` |
|---|---|
| Particles = many guesses | `random_poses`: anywhere on the map |
| Predict: motion with noise | `predict`, with the motion model of step 03 |
| Weight: does the scan fit? | `weights`, with the likelihood field of step 02 |
| Low variance resampling | `resample` |
| Kidnapped robot | `slow` and `fast` in `correct` |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/09_particle_filter/4_project
cp -r ws09_solution/src/my_robot ws09/src/
cd ws09/src/my_robot/my_robot && rm particle_filter.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the particle filter

Create `particle_filter.py` in that folder:

```python
"""Find the robot on a known map with particles. Sheet 7, in Python. No ROS in here."""
import numpy as np
from scipy.ndimage import distance_transform_edt

from my_robot.motion_model import get_motion, noise_sizes

SIGMA_HIT = 0.2   # how far from a wall a beam may end [m]
P_RANDOM = 0.1    # chance that a beam is nonsense (a person, a new box)
BEAMS = 36        # use every 10th beam: neighbours say almost the same


class ParticleFilter:
    def __init__(self, grid, particles=6000, seed=None):
        self.grid, self.rng = grid, np.random.default_rng(seed)
        # Likelihood field (step 02): how far is every cell from the nearest wall?
        self.distance = distance_transform_edt(grid.probabilities() < 0.65) * grid.cell
        self.free = np.argwhere(grid.probabilities() < 0.25)
        self.poses = self.random_poses(particles)
        self.slow = self.fast = 0.0

    def random_poses(self, n):
        """Anywhere on the map where it is free, looking anywhere."""
        row, column = self.free[self.rng.integers(len(self.free), size=n)].T
        x, y = (self.grid.corner + (np.array([column, row]).T + self.rng.random((n, 2))) * self.grid.cell).T
        return np.array([x, y, self.rng.uniform(-np.pi, np.pi, n)]).T

    def predict(self, old, new):
        """Every particle makes the odometry motion, each with its own noise."""
        n = len(self.poses)
        motion = get_motion(old, new)
        r1, t, r2 = self.rng.normal(motion, noise_sizes(*motion), (n, 3)).T
        direction = self.poses[:, 2] + r1
        self.poses += np.array([t * np.cos(direction), t * np.sin(direction), r1 + r2]).T

    def weights(self, ranges, angles):
        """How well does every particle explain the scan?"""
        use = np.arange(0, len(ranges), max(1, len(ranges) // BEAMS))
        use = use[np.isfinite(ranges[use])]
        a = self.poses[:, 2:] + angles[use]
        ends = self.poses[:, :2, None] + ranges[use] * np.array([np.cos(a), np.sin(a)]).transpose(1, 0, 2)
        column, row = np.floor((ends - self.grid.corner[:, None]) / self.grid.cell).astype(int).transpose(1, 0, 2)
        inside = (row >= 0) & (row < self.distance.shape[0]) & (column >= 0) & (column < self.distance.shape[1])
        d = np.where(inside, self.distance[np.where(inside, row, 0), np.where(inside, column, 0)], 10.0)
        p = (1 - P_RANDOM) * np.exp(-0.5 * (d / SIGMA_HIT) ** 2) + P_RANDOM
        return np.exp(np.log(p).mean(axis=1) * 12)  # beams are not independent: 36 beams count as 12

    def correct(self, ranges, angles):
        w = self.weights(ranges, angles)
        # Kidnapped? Then the scans suddenly fit worse than they used to. Try some new random places
        self.slow += 0.02 * (w.mean() - self.slow) if self.slow else w.mean()
        self.fast += 0.3 * (w.mean() - self.fast) if self.fast else w.mean()
        lost = max(0.0, 1 - self.fast / self.slow)
        self.resample(w / w.sum())
        new = self.rng.random(len(self.poses)) < min(lost, 0.3)
        self.poses[new] = self.random_poses(new.sum())

    def resample(self, w):
        """Low variance resampling: one random start, then equal steps around the wheel."""
        n = len(w)
        arrows = (self.rng.random() + np.arange(n)) / n
        self.poses = self.poses[np.minimum(np.searchsorted(np.cumsum(w), arrows), n - 1)]

    def estimate(self):
        """Mean of the biggest group: the average of two far groups would be in the middle of nowhere."""
        some = self.poses[::len(self.poses) // 30]
        near = [np.hypot(*(self.poses[:, :2] - p[:2]).T) < 0.5 for p in some]
        group = self.poses[near[int(np.argmax([m.sum() for m in near]))]]
        return np.array([*group[:, :2].mean(0), np.arctan2(np.sin(group[:, 2]).mean(), np.cos(group[:, 2]).mean())])
```

```bash
cd ~/Documents/MyJourneyToASLAMengineer/09_particle_filter/4_project/ws09
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `15 passed`.

## Step 3. Find the robot

The recording `drive1` is from [project 08](../../08_grid_maps/4_project/project08.md). There is one on this computer in `ws08_solution/drive1`. If I made my own, I use `ws08` in the path.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/09_particle_filter/4_project/ws09
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run my_robot localize ../../../08_grid_maps/4_project/ws08_solution/drive1 ../../../08_grid_maps/4_project/ws08_solution/house
```

It runs the filter 12 times, so it takes about two minutes.

## Step 4. Watch it in RViz

In each terminal, first run:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/09_particle_filter/4_project/ws09
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

| Terminal | Run |
|---|---|
| 1 | `ros2 run my_robot localizer ../../../08_grid_maps/4_project/ws08_solution/house` |
| 2 | `rviz2` (Fixed Frame: type `map`. Add → By topic → `/particles`) |
| 3 | `ros2 bag play ../../../08_grid_maps/4_project/ws08_solution/drive1` |

The cloud starts everywhere and shrinks to one point.

## Step 5. The same drive through AMCL

```bash
ros2 launch my_robot amcl.launch.py drive:=../../../08_grid_maps/4_project/ws08_solution/drive1 map:=../../../08_grid_maps/4_project/ws08_solution/house.yaml
ros2 run my_robot localize ../../../08_grid_maps/4_project/ws08_solution/drive1 ../../../08_grid_maps/4_project/ws08_solution/house
```

The first command takes 100 seconds and writes `amcl.csv`. The second one now also prints a line for AMCL.

## Results

| | Mine | AMCL |
|---|---|---|
| Found the robot after | 0 s (a lucky start) | 9.0 s |
| Error after that | 2.4 cm | 4.6 cm |
| 10 different starting places | 9 of 10 found within 10 s, half of them in 1 s | not tested |
| Kidnapped | Found again after 5.8 s | not tested |

**Don't believe "0 s" too much.** AMCL also had only one try, and both filters are random. The line with 10 places says more about my filter.

**It can be wrong for a while.** The corridors look almost the same. Sometimes all particles go to the wrong one, until the robot sees something that doesn't fit. Look at the orange line.

## What I learned

- In my first house, opposite corridors looked exactly the same. The filter found the robot from only 5 of 10 places. **No filter can tell two identical places apart**, so I changed the house.
- A softer sensor model (`SIGMA_HIT` 0.2 instead of 0.1) and more particles (6000 instead of 3000) helped: 9 of 10 instead of 5 of 10 in the new house.

## Think about it

1. Try `particles=500`. How often does it find the robot now?
2. Why do 36 beams only count as 12?
