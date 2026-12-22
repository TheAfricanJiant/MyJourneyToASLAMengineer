# Project 13 · ⭐ My own SLAM

Everything comes together: no true pose, no faked links. First on my own robot, then on the **Leo Rover**, and both times against `slam_toolbox`.

[← Back to the checklist](../README.md)

| My robot's map and the others | Leo Rover |
|---|---|
| ![Maps of the house](images/my_robot.png) | ![Leo Rover in the house](images/leo.png) |

## Before I start: install the Leo Rover

**This needs internet**, 5.8 MB:

```bash
sudo apt install ros-jazzy-leo-description
```

Steps 1 to 5 also work without it.

## How it uses the lectures

| Part | File | From |
|---|---|---|
| Odometry | `my_filter.py` | Step 07 |
| Match a scan with the last scans | `icp.py` | Lecture 20, **new** |
| Was I here before? | `close_loop` in `my_slam.py` | Lecture 20, **new** |
| Repair the path | `pose_graph.py` | Step 12 |
| Survive a false loop | `GOOD_FIT` and `PHI` | Lecture 18, **new** |
| Draw the map | `grid_map.py` | Step 08 |

The drawings are in [Solutions 13](../2_solutions/solutions13.md).

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/13_capstone_my_slam/4_project
cp -r ws13_solution/src/my_robot ws13/src/
cd ws13/src/my_robot/my_robot && rm icp.py my_slam.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the scan matching

Create `icp.py` in that folder:

```python
"""Scan matching with ICP: which motion puts the new scan on top of the old walls? No ROS in here."""
import numpy as np
from scipy.spatial import cKDTree

from my_robot.geometry import normalize_angle

SIGMA_WALL = 0.1                                        # [m], bigger than the lidar noise: walls are not perfect
TRUST_WHEELS = np.diag(1 / np.square([0.1, 0.1, 0.1]))  # the wheels decide where the walls say nothing


def scan_to_points(ranges, angles, max_range=6.0):
    """Points in the robot frame, and for every point the direction out of the wall."""
    hit = np.isfinite(ranges) & (ranges < max_range) & (ranges > 0)
    ranges = np.where(hit, ranges, np.nan)
    points = (ranges * np.array([np.cos(angles), np.sin(angles)])).T
    along = np.roll(points, -1, axis=0) - np.roll(points, 1, axis=0)  # from one neighbour to the other
    length = np.hypot(*along.T)
    normals = np.array([-along[:, 1], along[:, 0]]).T / length[:, None]
    good = hit & (length > 1e-6) & (length < 0.5)  # a big jump is not a wall
    return points[good], normals[good]


def icp(old_points, old_normals, new_points, guess, trust=TRUST_WHEELS, iterations=30, reach=1.0):
    """guess, trust: the first idea of the motion, and how much to believe it.
    Returns z (pose of the new scan seen from the old one), its information matrix, and the fit (0 to 1)."""
    tree, z, guess = cKDTree(old_points), np.array(guess, float), np.array(guess, float)
    for i in range(iterations):
        c, s = np.cos(z[2]), np.sin(z[2])
        moved = new_points @ np.array([[c, s], [-s, c]]) + z[:2]
        distance, nearest = tree.query(moved)                # 1) the closest old point
        use = distance < max(0.2, reach * 0.8 ** i)          # first look far, later only close
        if use.sum() < 10:
            break
        n, q, p = old_normals[nearest[use]], old_points[nearest[use]], new_points[use]
        e = np.sum(n * (moved[use] - q), axis=1)             # 2) distance to the wall
        turned = np.array([-s * p[:, 0] - c * p[:, 1], c * p[:, 0] - s * p[:, 1]]).T
        J = np.column_stack([n, np.sum(n * turned, axis=1)])
        w = 1 / (1 + (e / SIGMA_WALL) ** 2) / SIGMA_WALL ** 2 / 10  # far away = probably another wall
        prior = z - guess                                    # (beams are not independent, so / 10)
        prior[2] = normalize_angle(prior[2])
        H = J.T @ (w[:, None] * J) + trust             # 3) solve H dx = -b, like in step 11
        b = J.T @ (w * e) + trust @ prior
        dx = np.linalg.solve(H, -b)
        z += dx                                              # 4) move, and again
        if np.abs(dx).max() < 1e-4:
            break
    if use.sum() < 10:
        return guess, trust, 0.0
    return z, H, np.mean(distance < 0.1)
```

## Step 3. Write the SLAM

Create `my_slam.py`:

```python
"""My own SLAM: odometry + scan matching + loop closing + graph optimization. No ROS in here."""
import numpy as np

from my_robot.geometry import normalize_angle, relative, t2v, v2t
from my_robot.icp import TRUST_WHEELS, icp, scan_to_points
from my_robot.pose_graph import Links, optimize, pose_pose

STEP, TURN = 0.5, 0.5   # a new pose in the graph after this much motion [m], [rad]
GAP = 15                # poses closer than this in the graph are neighbours, not a loop
NEAR = 2.0              # look for a loop when an old pose is this close [m]
GOOD_FIT = 0.75         # part of the new points that must lie on old walls
PHI = 10.0              # robust loops, lecture 18


class MySlam:
    def __init__(self, max_range=6.0, near=NEAR, good_fit=GOOD_FIT):
        self.max_range, self.near, self.good_fit = max_range, near, good_fit
        self.poses = np.zeros((0, 3))            # the graph poses
        self.odom, self.scans, self.links = [], [], []  # links: (i, j, z, omega, is it a loop?)
        self.loops = 0

    def add(self, odom, ranges, angles):
        """Give it every scan. Returns True when the scan became a pose of the graph."""
        odom = np.array(odom, float)
        if self.odom:
            guess = relative(self.odom[-1], odom)
            if np.hypot(*guess[:2]) < STEP and abs(guess[2]) < TURN:
                return False
        points, normals = scan_to_points(np.asarray(ranges, float), angles, self.max_range)
        self.scans.append((points, normals))
        self.odom.append(odom)
        n = len(self.poses)
        if n == 0:
            self.poses = odom[None].copy()
            return True

        # Link to the pose before: match with the walls of the last poses
        z, omega, fit = icp(*self.walls(n - 1, range(max(0, n - 4), n)), points, guess)
        if fit < 0.4:  # strange scan: believe the wheels
            z, omega = guess, np.diag([100.0, 100, 100])
        self.links.append((n - 1, n, z, omega, False))
        self.poses = np.vstack([self.poses, t2v(v2t(self.poses[-1]) @ v2t(z))])
        self.close_loop(n)
        return True

    def walls(self, k, which):
        """Points and normals of some scans, all seen from pose k."""
        points, normals = [], []
        for i in which:
            T = v2t(relative(self.poses[k], self.poses[i]))
            points.append(self.scans[i][0] @ T[:2, :2].T + T[:2, 2])
            normals.append(self.scans[i][1] @ T[:2, :2].T)
        return np.vstack(points), np.vstack(normals)

    def close_loop(self, n):
        """Was I here before? Then match with the old walls, and repair the whole path."""
        if n < GAP:
            return
        distance = np.hypot(*(self.poses[:n - GAP + 1, :2] - self.poses[n, :2]).T)
        k = int(np.argmin(distance))
        if distance[k] > self.near:
            return
        old = range(max(0, k - 3), min(n - GAP, k + 3) + 1)
        z, omega, fit = icp(*self.walls(k, old), self.scans[n][0], relative(self.poses[k], self.poses[n]),
                            trust=TRUST_WHEELS / 100, reach=self.near)  # after a long way, the guess is bad
        if fit < self.good_fit:  # first defence against a false loop
            return
        self.links.append((k, n, z, omega, True))
        self.loops += 1
        self.optimize()

    def optimize(self):
        i, j, z, omega, loop = zip(*self.links)
        links = Links(pose_pose, 3 * np.array(i), 3 * np.array(j), z, omega, robust=loop)  # second defence
        x, _ = optimize(self.poses.ravel(), [links], iterations=10, phi=PHI)
        self.poses = x.reshape(-1, 3)
        self.poses[:, 2] = normalize_angle(self.poses[:, 2])

    def where(self, odom):
        """Where am I now? The last graph pose plus the odometry since then."""
        return t2v(v2t(self.poses[-1]) @ v2t(relative(self.odom[-1], odom)))
```

```bash
cd ~/Documents/MyJourneyToASLAMengineer/13_capstone_my_slam/4_project/ws13
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `22 passed`.

## Step 4. My robot

The recording `drive1` is from [project 08](../../08_grid_maps/4_project/project08.md). There is one on this computer in `ws08_solution/drive1`. If I made my own, I use `ws08` in the path.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/13_capstone_my_slam/4_project/ws13
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch my_robot toolbox.launch.py drive:=../../../08_grid_maps/4_project/ws08_solution/drive1
ros2 run my_robot run_slam ../../../08_grid_maps/4_project/ws08_solution/drive1
```

The first command plays the drive through `slam_toolbox` (100 seconds). The second one runs my SLAM and compares.

| | Path error | Walls wrong by |
|---|---|---|
| Odometry only (my filter) | 0.08 m | 7.7 cm |
| **My SLAM** | **0.02 m** | **2.7 cm** |
| slam_toolbox | 0.02 m | 4.1 cm |

2.6 cm is the best possible: that was the map with the true pose in step 08.

## Step 5. Harder: wheels only

```bash
ros2 run my_robot run_slam ../../../08_grid_maps/4_project/ws08_solution/drive1 wheels
```

| | Path error | Walls wrong by |
|---|---|---|
| Wheels only | 1.25 m | 57.2 cm |
| My SLAM | 0.22 m | 14.2 cm |

![Map from wheels only](images/wheels_only.png)

The shape is right, but the house is turned a little. The first corner was already wrong, and no loop can repair that.

**To watch it live in RViz:** `ros2 run my_robot slam_node` in one terminal, `rviz2` in another (Fixed Frame: `map`, add `/map`), then `ros2 bag play ../../../08_grid_maps/4_project/ws08_solution/drive1`.

## Step 6. The Leo Rover

A real rover with four wheels that can't steer. To turn, it drags them sideways. [leo.urdf.xacro](ws13_solution/src/my_robot/urdf/leo.urdf.xacro) only adds a lidar and the Gazebo plugins.

In each terminal, first run:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/13_capstone_my_slam/4_project/ws13
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

| Terminal | Run |
|---|---|
| 1 | `ros2 launch my_robot sim.launch.py robot:=leo slip:=0.0` |
| 2 | `ros2 bag record -o leo1 /clock /scan /ground_truth /wheel_odom /imu /estimate /joint_states /tf /tf_static` |
| 3 | `ros2 run my_robot drive_path` |

`slip:=0.0`, because Leo slips enough by itself. **Close other programs first.** After `path done`, stop everything with **Ctrl+C**. Then:

```bash
ros2 launch my_robot toolbox.launch.py drive:=leo1
ros2 run my_robot run_slam leo1
ros2 run my_robot run_slam leo1 wheels
```

| Leo Rover | Path error | Walls wrong by |
|---|---|---|
| Odometry only (my filter) | 0.13 m | 10.6 cm |
| **My SLAM** | **0.02 m** | **2.6 cm** |
| slam_toolbox | 0.04 m | 3.2 cm |
| Wheels only | 3.45 m | 48.7 cm |
| My SLAM from wheels only | 0.10 m | 7.0 cm |

![Maps from the Leo Rover](images/leo_maps.png)

I didn't change one line of the SLAM for this robot.

## Who wins?

In this house, my SLAM is as good as `slam_toolbox`. But the house is small, the floor is flat, and I tuned mine here. [Step 14](../../14_capstone_my_slam/4_project/project14.md) is the honest test.

## What broke, and how I fixed it

- **ICP believed a bad first guess too much.** For loops, it now trusts the guess 100 times less (`TRUST_WHEELS / 100`).
- **Leo got stuck on a wall.** It turns less than I command. The driver now turns on the spot first and steers harder. Once, the computer was also busy and commands came too late.

## Think about it

1. Set `GOOD_FIT` to 0.2. Do false loops appear? Does `PHI` save the map?
2. Why does Leo need the IMU more than my own robot?
