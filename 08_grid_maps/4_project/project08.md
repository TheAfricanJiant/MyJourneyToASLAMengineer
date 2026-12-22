# Project 08 · Map the house

The robot gets a lidar, drives through a small house, and draws the map. Then I draw the same drive three times, each time with a different idea of where the robot was.

[← Back to the checklist](../README.md)

![The house in Gazebo, from above](images/house.png)

## What is new

- **A lidar:** 360 beams, 5 times per second, up to 6 m, 2 cm of noise.
- **A house** with two rooms and a corridor all around.
- **The filter of step 07** gives the pose. The wheels slip 10% when turning.

## How it uses the lecture

| Lecture 10 | In `grid_map.py` |
|---|---|
| Log odds of a cell | `self.l`, 0 means "I don't know" |
| Update is one `+` | The two `+=` lines in `update` |
| Inverse sensor model | `P_FREE` along the beam, `P_HIT` at its end |
| Back to a probability | `probability` |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/08_grid_maps/4_project
cp -r ws08_solution/src/my_robot ws08/src/
cd ws08/src/my_robot/my_robot && rm grid_map.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the map

Create `grid_map.py` in that folder:

```python
"""Occupancy grid map. Sheet 7, in Python. No ROS in here."""
import numpy as np

P_FREE = 0.35  # a beam went through this cell
P_HIT = 0.9    # a beam ended in this cell


def log_odds(p):
    return np.log(p / (1 - p))


def probability(l):
    return 1 - 1 / (1 + np.exp(l))


class GridMap:
    def __init__(self, x, y, width, height, cell=0.05):
        """x, y: the corner of the map [m]. cell: size of one cell [m]."""
        self.corner, self.cell = np.array([x, y]), cell
        self.l = np.zeros((round(height / cell), round(width / cell)))  # 0 = I don't know, p = 0.5

    def to_cells(self, points):
        """World [m] -> row and column of the cell."""
        column, row = np.floor((points - self.corner) / self.cell).astype(int).T
        return row, column

    def mark(self, points):
        """True for every cell that has a point in it."""
        row, column = self.to_cells(points)
        inside = (row >= 0) & (row < self.l.shape[0]) & (column >= 0) & (column < self.l.shape[1])
        cells = np.zeros(self.l.shape, bool)
        cells[row[inside], column[inside]] = True
        return cells

    def update(self, pose, ranges, angles, max_range=6.0):
        """Add one scan. A beam that hit nothing (inf) only tells which cells are free."""
        hit = np.isfinite(ranges) & (ranges < max_range)
        length = np.where(hit, ranges, max_range)
        direction = np.array([np.cos(pose[2] + angles), np.sin(pose[2] + angles)]).T
        ends = pose[:2] + length[:, None] * direction

        steps = np.arange(0, max_range, self.cell / 2)  # walk along every beam in half cells
        beam, step = np.nonzero(steps < length[:, None])
        free = self.mark(pose[:2] + steps[step, None] * direction[beam])
        occupied = self.mark(ends[hit])

        self.l[free & ~occupied] += log_odds(P_FREE)
        self.l[occupied] += log_odds(P_HIT)
        self.l = np.clip(self.l, -10, 10)  # so the map can still change its mind

    def probabilities(self):
        return probability(self.l)
```

It is sheet 7 again. Only the beams are different: I walk along every beam in half cells, instead of using `bresenham`.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/08_grid_maps/4_project/ws08
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `11 passed`.

## Step 3. Watch the map grow

In each terminal, first run:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/08_grid_maps/4_project/ws08
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

| Terminal | Run |
|---|---|
| 1 | `ros2 launch my_robot sim.launch.py` |
| 2 | `ros2 run my_robot mapper` |
| 3 | `rviz2` (Fixed Frame: `odom`. Add → By topic → `/map`) |
| 4 | `ros2 bag record -o drive1 /clock /scan /ground_truth /wheel_odom /imu /estimate /joint_states /tf /tf_static` |
| 5 | `ros2 run my_robot drive_path` |

It takes about 100 seconds. After `path done`, press **Ctrl+C** in terminal 4, then in the others.

**Keep `drive1`:** steps 09, 11, 12 and 13 use it. To record again, delete or rename the old one first.

## Step 4. Three maps of the same drive

```bash
ros2 run my_robot three_maps drive1
```

| Pose from | Walls are wrong by |
|---|---|
| Wheels only | 57.2 cm |
| My filter (step 07) | 7.7 cm |
| True pose | 2.6 cm |

![Three maps of the same drive](images/three_maps.png)

**Why do they differ?** The laser is the same in all three. A grid map believes the pose completely, so every error in the pose becomes a wall in the wrong place.

The filter's map is good, but look at the left side: the wall is there twice. The robot came back after one lap, and the pose had drifted a little. **Closing that gap is SLAM** (steps 12 and 13).

`house.pgm` and `house.yaml` are now saved. Step 09 uses them as the known map.

## Think about it

1. Set `P_HIT` to 0.6. What happens to the walls?
2. Why does `update` clip the log odds at 10?
