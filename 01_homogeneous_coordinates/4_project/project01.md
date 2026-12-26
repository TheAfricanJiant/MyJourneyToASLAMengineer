# Project 01 · Where is my robot?

The robot drives a square. My own matrices work out where it is, using only its wheels.

[← Back to the checklist](../README.md)

![The robot and the red box in Gazebo](images/robot.png)

## Two workspaces

| Folder | What it is |
|---|---|
| [`ws01_solution/`](ws01_solution/src/my_robot) | The finished project, tested. Look here when stuck. |
| `ws01/` | Mine. I make it and build it here, step by step. It is not on GitHub: everyone writes their own. |

Both contain a package called `my_robot`. **Source only one of them in a terminal**, or ROS will mix them up.

## How it uses lecture 2

| Lecture or sheet 1 | In the project |
|---|---|
| Exercise 3(a): `v2t`, `t2v` | The same functions, in Python |
| Exercise 2: turn, drive, turn | What the wheels did since the last message |
| Chaining transforms (Q3) | Many small movements become one pose |
| Exercise 3(b): relative pose | How far have I driven since this corner? |
| The inverse (Q2) | Where is the red box, seen from the robot? |

<!-- build-order -->
## Build it by hand: which files, in which order

Start at the top. Each file only needs the files above it. ✍ = I write it, 📦 = copied in step 1 (I can read it, but don't have to).

```text
 ✍  geometry.py     Lecture 2 in Python: poses as homogeneous matrices
 📦 plots.py        All the drawing for pose_tracker.py
      ▼
 ✍  pose_tracker.py Work out the robot's pose from its wheels, using only …
 📦 drive_square.py Drive a 1 m square: (move 1 m, turn 90 degrees) four …
      ▼
    ros2 run my_robot pose_tracker
    ros2 run my_robot drive_square
```

Check each ✍ file before the next: `pytest test/test_geometry.py`.
<!-- /build-order -->

## Step 1. Copy the robot

The robot, world and launch files are ROS setup, not lecture 2, so copy them. Then delete the two files I write myself.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/01_homogeneous_coordinates/4_project
mkdir -p ws01/src
cp -r ws01_solution/src/my_robot ws01/src/
rm ws01/src/my_robot/my_robot/geometry.py ws01/src/my_robot/my_robot/pose_tracker.py
```

Look at [my_robot.urdf.xacro](ws01_solution/src/my_robot/urdf/my_robot.urdf.xacro): a box, two wheels and a ball at the back. Remember two numbers: wheel radius **0.05 m** and wheel separation **0.28 m**.

## Step 2. See it in Gazebo

```bash
cd ws01
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch my_robot sim.launch.py
```

**Expect:** a blue robot, and a red box at (2, 1).

## Step 3. Write the matrices

Create `ws01/src/my_robot/my_robot/geometry.py`:

```python
"""Lecture 2 in Python: poses as homogeneous matrices. No ROS in here."""
import numpy as np


def normalize_angle(angle):
    """Keep an angle between -pi and pi."""
    return np.arctan2(np.sin(angle), np.cos(angle))


def v2t(pose):
    """Pose (x, y, theta) to a 3x3 matrix. Exercise 3(a)."""
    x, y, theta = pose
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, x],
                     [s, c, y],
                     [0, 0, 1]])


def t2v(T):
    """3x3 matrix back to a pose (x, y, theta). Exercise 3(a)."""
    return np.array([T[0, 2], T[1, 2], np.arctan2(T[1, 0], T[0, 0])])


def inverse(T):
    """Inverse using only R and t. Question 2."""
    R, t = T[:2, :2], T[:2, 2]
    T_inv = np.eye(3)
    T_inv[:2, :2] = R.T
    T_inv[:2, 2] = -R.T @ t
    return T_inv


def relative(p1, p2):
    """Pose p2 as seen from pose p1. Exercise 3(b)."""
    return t2v(inverse(v2t(p1)) @ v2t(p2))
```

Test it with the answers from sheet 1:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/01_homogeneous_coordinates/4_project/ws01/src/my_robot
python3 -m pytest test
```

**Expect:** `4 passed`.

## Step 4. Write the pose tracker

Create `ws01/src/my_robot/my_robot/pose_tracker.py`. Copy the ROS parts from [the solution](ws01_solution/src/my_robot/my_robot/pose_tracker.py), but type these two parts yourself, because they are the lecture. All the drawing is in the helper [plots.py](ws01_solution/src/my_robot/my_robot/plots.py), already copied: one line, `PathPlot(...)`, opens the live window and saves `path.png`, so you never write plotting code.

**From wheels to pose** (exercise 2 and chaining):

```python
# How far did each wheel roll since the last message?
left, right = WHEEL_RADIUS * (wheels - self.old_wheels)
# The same three numbers as in exercise 2: turn, drive, turn
turn = (right - left) / WHEEL_SEPARATION
r1, t, r2 = turn / 2, (left + right) / 2, turn / 2
# Chain the three small transforms onto the pose
self.T = self.T @ v2t([0, 0, r1]) @ v2t([t, 0, 0]) @ v2t([0, 0, r2])
```

- A wheel that turns by an angle rolls `radius × angle` metres.
- If the right wheel rolls further than the left, the robot turns left.
- The turn is split in two halves, so the robot drives in the middle direction.
- New movements go on the **right**, because they happen in the robot's own frame (Q3).

**The red box, seen from the robot** (the inverse):

```python
box = inverse(self.T) @ RED_BOX   # RED_BOX = [2, 1, 1]: x, y and the extra 1
```

`T` takes robot to world. I need world to robot, so I use the inverse.

## Step 5. Drive the square

[drive_square.py](ws01_solution/src/my_robot/my_robot/drive_square.py) is already copied. Its main line is exercise 3(b):

```python
dx, _, dtheta = relative(self.start, pose)
```

Use three terminals. In each one, first run:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/01_homogeneous_coordinates/4_project/ws01
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

| Terminal | Run |
|---|---|
| 1 | `colcon build --symlink-install`, then `ros2 launch my_robot sim.launch.py` |
| 2 | `ros2 run my_robot pose_tracker` |
| 3 | `ros2 run my_robot drive_square` |

Start terminal 2 before 3. A plot window opens and draws both paths live while the robot drives. When the square is finished (about 30 seconds), press **Ctrl+C** in terminal 2. It saves `path.png`.

## Result

![The robot drives the square, and my matrices follow it live](images/square.gif)

| After one square | x | y | θ |
|---|---|---|---|
| My matrices | -0.01 | 0.01 | -1° |
| True pose | -0.02 | 0.02 | -2° |

The red box from the robot: mine (1.99, 1.03), `tf2` (1.99, 1.03).

![My path on top of the true path](images/path.png)

## Think about it

1. What happens if you write `v2t(...) @ self.T` instead of `self.T @ v2t(...)`? Try it.
2. After four moves and four turns the robot should be back at (0, 0). Why isn't it exactly there?
3. My pose is slightly different from the true one, and the error only grows. How could the robot know how wrong it is?

Question 3 is where the [Bayes filter](../../02_bayes_filter/README.md) starts.
