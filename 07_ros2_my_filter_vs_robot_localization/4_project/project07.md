# Project 07 · ⭐ My filter vs robot_localization

Four filters, the same data, at the same time: my EKF, my UKF, their EKF and their UKF. First on my own robot, then on the well-known TurtleBot3.

[← Back to the checklist](../README.md)

| My robot | TurtleBot3 Burger |
|---|---|
| ![My robot](images/my_robot.png) | ![TurtleBot3](images/turtlebot3.png) |

## Before I start: install two packages

**This needs internet**, about 7 MB:

```bash
sudo apt install ros-jazzy-robot-localization ros-jazzy-turtlebot3-description python3-psutil
```

## What is new

- **An IMU on the robot.** It measures how fast the robot turns.
- **No landmarks**, because `robot_localization` doesn't use them. This is what it is made for: joining wheels and IMU into smooth odometry.
- **Speeds in the state:** x, y, θ, v, ω. The maths is on [one page](../2_solutions/solutions07.md).

## How it uses the lectures

| Lecture | In the project |
|---|---|
| EKF (step 03) | `EKF` in `fusion.py` |
| UKF (step 05) | `UKF`: only `predict` is different |
| Matrix H | `correct(OMEGA, ...)` for me, `imu0_config` for them |
| Motion noise R | `PROCESS_NOISE` for me, `process_noise_covariance` for them |
| Sensor noise Q | Inside the messages, the same for everyone |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/07_ros2_my_filter_vs_robot_localization/4_project
cp -r ws07_solution/src/my_robot ws07/src/
cd ws07/src/my_robot/my_robot && rm fusion.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the filter

Create `fusion.py` in that folder:

```python
"""Wheels and IMU together. The state now also has speeds: [x, y, theta, v, omega].

This is the same model that robot_localization uses in 2D.
"""
import numpy as np

from my_robot.geometry import normalize_angle

THETA, V, OMEGA = 2, 3, 4  # places in the state

# How much each number can change by itself in one second (variances).
# The same numbers are in config/theirs.yaml, to keep the comparison fair
PROCESS_NOISE = np.diag([1e-4, 1e-4, 1e-4, 0.1, 0.1])


def move(state, dt):
    """Constant speed for a short time dt."""
    x, y, theta, v, omega = state
    return np.array([x + v * np.cos(theta) * dt, y + v * np.sin(theta) * dt,
                     normalize_angle(theta + omega * dt), v, omega])


def jacobian(state, dt):
    """How the new state changes when the old state changes."""
    _, _, theta, v, _ = state
    F = np.eye(5)
    F[0, THETA], F[0, V] = -v * np.sin(theta) * dt, np.cos(theta) * dt
    F[1, THETA], F[1, V] = v * np.cos(theta) * dt, np.sin(theta) * dt
    F[THETA, OMEGA] = dt
    return F


class EKF:
    def __init__(self):
        self.mu = np.zeros(5)
        self.sigma = 1e-6 * np.eye(5)

    def predict(self, dt):
        F = jacobian(self.mu, dt)
        self.mu = move(self.mu, dt)
        self.sigma = F @ self.sigma @ F.T + PROCESS_NOISE * dt

    def correct(self, which, value, variance):
        """A sensor measured one number of the state directly, for example OMEGA."""
        H = np.eye(5)[[which]]
        K = self.sigma @ H.T / (self.sigma[which, which] + variance)  # Kalman gain
        self.mu = self.mu + K[:, 0] * (value - self.mu[which])
        self.mu[THETA] = normalize_angle(self.mu[THETA])
        self.sigma = (np.eye(5) - K @ H) @ self.sigma


class UKF(EKF):
    """Only predict is different: the sensors are linear, so correct stays the same."""

    def predict(self, dt):
        n, lam = 5, 1.0
        spread = np.linalg.cholesky((n + lam) * self.sigma).T
        points = np.array([move(p, dt) for p in np.vstack([self.mu, self.mu + spread, self.mu - spread])])
        w = np.full(2 * n + 1, 1 / (2 * (n + lam)))
        w[0] = lam / (n + lam)
        self.mu = w @ points
        self.mu[THETA] = np.arctan2(w @ np.sin(points[:, THETA]), w @ np.cos(points[:, THETA]))
        d = points - self.mu
        d[:, THETA] = [normalize_angle(a) for a in d[:, THETA]]
        self.sigma = d.T @ (w[:, None] * d) + PROCESS_NOISE * dt
```

```bash
cd ~/Documents/MyJourneyToASLAMengineer/07_ros2_my_filter_vs_robot_localization/4_project/ws07
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `7 passed`.

## Step 3. Look at their settings

Open [theirs.yaml](ws07_solution/src/my_robot/config/theirs.yaml). To keep it fair:

- Same two topics: `/wheel_odom` and `/imu`.
- Same noise numbers as mine.
- `publish_tf: false` for everyone. Otherwise four nodes fight over the same transform.

## Step 4. My own robot

In each terminal, first run:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/07_ros2_my_filter_vs_robot_localization/4_project/ws07
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

| Terminal | Run |
|---|---|
| 1 | `ros2 launch my_robot compare.launch.py` |
| 2 | `ros2 run my_robot scoreboard` |
| 3 | `ros2 run my_robot drive_path` |

Wait for `path done`, then press **Ctrl+C** in terminal 2. It prints the table and saves `scoreboard.png`. If a red error appears after Ctrl+C but it also says `Saved`, everything is fine.

| Filter | Position error | Angle error | CPU |
|---|---|---|---|
| wheels only | 0.16 m | 2.5° |  |
| my EKF | 0.05 m | 0.5° | 36% |
| my UKF | 0.05 m | 0.5° | 41% |
| their EKF | 0.04 m | 0.4° | 20% |
| their UKF | 0.05 m | 0.6° | 21% |

![Scoreboard on my robot](images/loop.png)

## Step 5. Slipping wheels

Real wheels slip when the robot turns. Now the wheels report 10% too much turning:

`ros2 launch my_robot compare.launch.py slip:=0.1`

| Filter | Position error | Angle error | CPU |
|---|---|---|---|
| wheels only | 1.47 m | 13.2° |  |
| my EKF | 0.07 m | 0.6° | 36% |
| my UKF | 0.07 m | 0.6° | 41% |
| their EKF | 0.07 m | 0.5° | 20% |
| their UKF | 0.05 m | 0.7° | 21% |

![Scoreboard with slipping wheels](images/slip.png)

## Step 6. The TurtleBot3

The same filters on a robot that everybody knows, driving a figure eight. I didn't change its URDF. [turtlebot3.urdf.xacro](ws07_solution/src/my_robot/urdf/turtlebot3.urdf.xacro) only adds the Gazebo plugins.

| Terminal | Run |
|---|---|
| 1 | `ros2 launch my_robot compare.launch.py robot:=turtlebot3 slip:=0.1` |
| 2 | `ros2 run my_robot scoreboard` |
| 3 | `ros2 run my_robot drive_path --ros-args -p robot:=turtlebot3 -p path:=eight` |

| Filter | Position error | Angle error | CPU |
|---|---|---|---|
| wheels only | 0.82 m | 19.5° |  |
| my EKF | 0.10 m | 0.6° | 36% |
| my UKF | 0.10 m | 0.6° | 40% |
| their EKF | 0.10 m | 0.6° | 21% |
| their UKF | 0.10 m | 0.5° | 22% |

![Scoreboard on the TurtleBot3](images/tb3.png)

## Who wins?

**On accuracy, nobody.** My filters are as good as `robot_localization`. The small differences (a few cm) change from run to run.

That makes sense. With the same data, the same noise and the same maths, the answer must be the same. My step 03 maths is right.

**The big winner is the IMU.** With slipping wheels, the wheels alone are 1.5 m wrong, and every filter is within about 10 cm.

| | Mine | `robot_localization` |
|---|---|---|
| Accuracy | The same | The same |
| CPU | 36 to 42% (Python) | 20 to 22% (C++), and it has 15 numbers instead of 5 |
| I understand every line | ✅ | |
| 3D, GPS, many sensors, late messages | | ✅ |

So on a real robot I would use theirs, and now I know what every setting does.

**What I learned about tuning:** at first I let the turn rate change very fast (4.0 in `PROCESS_NOISE`, now 0.1). Then the filters disagreed by up to 2°, because each one believed the last message too much. The noise numbers matter more than the choice between EKF and UKF.

## Think about it

1. Remove the IMU: set the only `true` in `imu0_config` to `false`, and comment out the correction in `on_imu`. How much worse does it get?
2. Give the filters a wrong noise value for the wheels. Do both sides suffer the same way?
3. All four still drift slowly. Which sensor would stop that?

Question 3 is the rest of the course: [maps](../../08_grid_maps/README.md) and [localization on a map](../../09_particle_filter/README.md).
