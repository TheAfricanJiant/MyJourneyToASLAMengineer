# Project 03 · Find the robot with an EKF

The robot knows where eight pillars are. With noisy wheels and a noisy landmark sensor, it keeps track of its own pose.

[← Back to the checklist](../README.md)

![The robot among the pillars](images/robot.png)

## What is new

- **First the plain Kalman filter** (steps 2 and 3): Gaussians in code, then the linear filter of slide 15, and where it breaks. Then the EKF.
- In project 02 the belief was 201 numbers, for one direction only. Now it is a bell curve: 3 numbers for the pose, and a 3×3 matrix for the uncertainty.
- **Landmark sensor:** range, bearing and id of every pillar within 3 m, like the `SENSOR` lines of the course data. A small node calculates it from the true pose and adds noise. The filter never gets the true pose.
- The side sensor of project 02 is gone, because this step doesn't need it.

## How it uses lecture 4 and sheet 3

| Lecture or sheet 3 | In the project |
|---|---|
| Murphy 2.13 and 2.10: Gaussians | `gaussians.py`: `multiply`, `transform`, `condition` |
| Slide 15: the Kalman filter | `kalman_filter.py` |
| Exercise 2(a): G | `jacobian_G` in `models.py` |
| Exercise 2(b): H | `jacobian_H` in `models.py` |
| Predict and correct | `ekf.py`, two short functions |
| The Kalman gain | One line in `correct` |
| The noise from project 02 | `V @ M @ V.T` in `predict` |

<!-- build-order -->
## Build it by hand: which files, in which order

Start at the top. Each file only needs the files above it. ✍ = I write it, 📦 = copied in step 1 (I can read it, but don't have to).

```text
 ✍  gaussians.py     The three things a Kalman filter does with Gaussians
 ✍  kalman_filter.py The plain (linear) Kalman filter
 📦 gauss_plots.py   Animations for gaussians.py and kalman_filter.py
 📦 geometry.py      Lecture 2 in Python: poses as homogeneous matrices
 📦 world.py         The pillars, and how good the landmark sensor is
      ▼
 ✍  models.py        Motion g, sensor h, and their Jacobians
 📦 motion_model.py  The odometry motion model (lecture 3, slides 18 and 19)
 📦 plots.py         Pictures and numbers about a run
      ▼
 ✍  ekf.py           Extended Kalman filter: where am I, if I know where …
 📦 gauss_demo.py    Watch my gaussians.py and kalman_filter.py work
      ▼
 📦 localizer.py     ROS node around the filter: /odom_noisy and /landmarks …
      ▼
    ros2 run my_robot localizer
    ros2 run my_robot gauss_demo
```

Check each ✍ file before the next: `pytest test/test_ekf.py`, `pytest test/test_gaussians.py`, `pytest test/test_kalman_filter.py`.
<!-- /build-order -->

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/03_kalman_filter_ekf/4_project
cp -r ws03_solution/src/my_robot ws03/src/
cd ws03/src/my_robot/my_robot && rm gaussians.py kalman_filter.py models.py ekf.py
```

**Source only one workspace in a terminal.**

## Step 2. Gaussians in code

Every filter in this course only moves bell curves around. A bell curve is two things: a mean (where) and a variance or covariance (how unsure). Three moves are enough for the whole Kalman filter.

Read only these parts of [Murphy](../1_study/murphy-gaussians.pdf): **section 2.13** (eq 105, then the 1D example, eqs 108 to 110) and **section 2.10** (eqs 68 and 69). Skip the rest for now.

| Function | Murphy | Lecture 4 | In the filter |
|---|---|---|---|
| `multiply` | eqs 108 to 110 | slide 16 | the correct step |
| `transform` | eq 105 | slide 15, lines 2 and 3 | the predict step |
| `condition` | eqs 68 and 69 | | why one pillar fixes the robot too (step 04) |

Create `gaussians.py` in that folder:

```python
"""The three things a Kalman filter does with Gaussians. Murphy, sections 2.10 and 2.13.

A Gaussian is only a mean (where) and a variance or covariance (how unsure).
Everything below works on those numbers. No ROS, no drawing.
"""
import numpy as np


def multiply(mu1, var1, mu2, var2):
    """Two 1D bell curves about the same thing, for example "my belief" and "my sensor".
    Their product is again a bell curve: narrower than both, its mean in between.

    Murphy eqs 108-110 (Bayes rule for a 1D Gaussian). Lecture 4, slide 16: the correction.
    """
    var = 1 / (1 / var1 + 1 / var2)          # certainties (1 / variance) add up
    mu = var * (mu1 / var1 + mu2 / var2)     # each mean counts as much as it is certain
    return mu, var


def transform(mu, sigma, A, b=0, R=0):
    """Push a Gaussian through y = A x + b, then add noise with covariance R.
    The result is again a Gaussian: mean A mu + b, covariance A sigma A^T + R.

    Murphy eq 105. Lecture 4, slide 15, lines 2 and 3: the prediction.
    """
    mu, sigma, A = np.asarray(mu, float), np.asarray(sigma, float), np.asarray(A, float)
    return A @ mu + b, A @ sigma @ A.T + R


def condition(mu, sigma, x2):
    """A 2D Gaussian over (x1, x2). I now know x2 exactly. What do I know about x1?
    Returns the mean and variance of x1.

    Murphy eqs 68-69. If x1 and x2 are linked (sigma[0, 1] is not 0), knowing x2 also moves x1:
    this is why one pillar measurement in EKF SLAM also fixes the robot and the other pillars.
    """
    mu1 = mu[0] + sigma[0, 1] / sigma[1, 1] * (x2 - mu[1])
    var1 = sigma[0, 0] - sigma[0, 1] ** 2 / sigma[1, 1]
    return mu1, var1
```

Check it, then build once and watch it:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/03_kalman_filter_ekf/4_project/ws03
source /opt/ros/jazzy/setup.bash
(cd src/my_robot && python3 -m pytest test/test_gaussians.py)
colcon build --symlink-install && source install/setup.bash
ros2 run my_robot gauss_demo multiply
ros2 run my_robot gauss_demo transform
ros2 run my_robot gauss_demo condition
```

**How to read the animations:** the green curve or red ellipse comes from my function. The dotted black line or the blue dots are brute force (multiply point by point, move 300 samples one by one). If they don't lie on top of each other, my function is wrong. All the drawing is in `gauss_plots.py`: I don't have to read it.

> **🧠 Need to know: the three moves**
>
> ![multiply: the new bell is narrower than both, and in between](images/gauss_multiply.gif)
>
> - **multiply = correct.** The new mean lies between belief and sensor, closer to the one that is more sure. The new variance is smaller than both: a measurement never makes me less sure.
>
> ![transform: position and speed, the ellipse tilts](images/gauss_transform.gif)
>
> - **transform = predict.** Every sample moves by `A`, and the ellipse of my formula `A Σ Aᵀ` still fits them. Fast samples go further, so position and speed become linked: the ellipse tilts. Then `+ R` makes it fatter.
>
> ![condition: I learn the robot position, and the pillar moves too](images/gauss_condition.gif)
>
> - **condition = what links do.** Robot and pillar are linked (a tilted ellipse). If I learn where the robot is, the pillar's bell moves and gets narrower, although I never measured the pillar. This is the heart of EKF SLAM in step 04.
>
> Remade with `python3 misc/draw_gaussians.py`.

## Step 3. A plain Kalman filter first

Lecture 4 starts here, with slide 15: the Kalman filter for a **linear** world. Motion `x = A x + B u`, sensor `z = C x`. No sin, no cos. It is only `transform` (predict) and a matrix version of `multiply` (correct).

Create `kalman_filter.py` in that folder:

```python
"""The plain (linear) Kalman filter. Lecture 4, slide 15.

Motion:  x_t = A x_(t-1) + B u_t + noise R
Sensor:  z_t = C x_t + noise Q
Only works when the world really is like this: straight lines, no sin or cos.
"""
import numpy as np


class KalmanFilter:
    def __init__(self, A, B, C, R, Q, mu, sigma):
        self.A, self.B, self.C, self.R, self.Q = (np.array(m, dtype=float) for m in (A, B, C, R, Q))
        self.mu = np.array(mu, dtype=float)
        self.sigma = np.array(sigma, dtype=float)

    def predict(self, u):
        """Slide 15, lines 2 and 3. The same as transform() in gaussians.py."""
        self.mu = self.A @ self.mu + self.B @ u
        self.sigma = self.A @ self.sigma @ self.A.T + self.R

    def correct(self, z):
        """Slide 15, lines 4 to 6. In 1D it is the same as multiply() in gaussians.py."""
        C = self.C
        K = self.sigma @ C.T @ np.linalg.inv(C @ self.sigma @ C.T + self.Q)  # Kalman gain
        self.mu = self.mu + K @ (z - C @ self.mu)
        self.sigma = (np.eye(len(self.mu)) - K @ C) @ self.sigma
```

```bash
(cd src/my_robot && python3 -m pytest test/test_kalman_filter.py)
ros2 run my_robot gauss_demo straight
ros2 run my_robot gauss_demo turn
```

The demo robot has a position sensor (x and y, like GPS: linear) every 10 steps. My filter gets the motion (r1, t, r2) as `u`, and in `gauss_demo.py` the matrix `B` says "drive t along x, and turn r1 + r2". That is only true while the robot looks along x.

![Straight: my Kalman filter follows](images/gauss_straight.gif)

- **Straight:** the robot looks along x the whole time. A and B are right, and the filter is 9 cm off.

![Circle: my Kalman filter keeps driving along x and breaks; the EKF follows](images/gauss_turn.gif)

- **Circle:** the heading changes, so "drive t" means `t cos θ` along x and `t sin θ` along y. That is not a matrix times the state. My Kalman filter still drives along x and only gets pulled back every 10 steps: 2.7 m off.

**The EKF is the same filter with two swaps.** Linearize at the current mean (lecture 4, slides 24 to 35). This is all of `ExtendedKF` in `gauss_demo.py`:

```python
class ExtendedKF(KalmanFilter):
    def predict(self, u):
        G = jacobian_G(self.mu, u)       # A  ->  G, the Jacobian at my current guess
        self.mu = g(self.mu, u)          # A mu + B u  ->  g(mu, u), the real motion
        self.sigma = G @ self.sigma @ G.T + self.R
```

| Kalman filter (slide 15) | EKF (slide 35) |
|---|---|
| `A @ mu + B @ u` | `g(mu, u)` |
| `A @ sigma @ A.T + R` | `G @ sigma @ G.T + R` |
| `C @ mu` | `h(mu)` |
| `C` in K and in sigma | `H` |

In this demo the sensor is linear, so only predict changes. The pillar sensor (range and bearing) is not linear, so in step 5 `h` and `H` come in too. The blue EKF line appears once I have written `models.py` in step 4: then I run `gauss_demo turn` again (0.24 m off).

## Step 4. Write the models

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

> **🧠 Need to know: what the Jacobian G is for**
>
> ![1000 robots through g bend into a banana; the EKF ellipse G sigma G^T stays straight](images/linearize.gif)
>
> - **The EKF never moves 1000 robots.** It moves only the ellipse: `sigma = G @ sigma @ G.T`.
> - **G is the slope of `g` at my guess** (slides 24 to 26). `G[1, 2] = t cos θ` means: if my heading is off by 0.1 rad after driving 2 m, my y is off by about 0.2 m.
> - **Small noise:** a straight line is a good copy of `g`, so the ellipse fits the cloud. **Big noise:** the cloud bends into a banana, the ellipse stays straight and misses both ends. Step 05 (UKF) fixes this.
>
> Remade with `python3 misc/draw_linearize.py` (uses the real `models.py`, no ROS).

## Step 5. Write the EKF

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

> **🧠 Need to know: slide 35, line by line, and what each line does to the ellipse**
>
> ![Slide 35: the EKF algorithm](images/slide35.png)
>
> ![Predict grows the ellipse; a pillar shrinks it](images/ekf_steps.gif)
>
> | Slide 35 | In `ekf.py` | What you see |
> |---|---|---|
> | 2: μ̄ = g(u, μ) | `self.mu = g(self.mu, motion)` | the blue dot moves like the wheels say |
> | 3: Σ̄ = G Σ Gᵀ + R | `G @ self.sigma @ G.T + V @ M @ V.T` | the ellipse grows. R is `V @ M @ V.T`: the wheel noise of project 02 |
> | 4: K = Σ̄ Hᵀ (H Σ̄ Hᵀ + Q)⁻¹ | the `K = ...` line | big ellipse and a good sensor: trust the sensor |
> | 5: μ = μ̄ + K (z − h(μ̄)) | `surprise = z - h(...)`, then `self.mu + K @ surprise` | green (seen) against dashed (expected): the dot jumps |
> | 6: Σ = (I − K H) Σ̄ | the last line | the ellipse shrinks |
>
> Remade with `python3 misc/draw_ekf_steps.py` (uses the real `ekf.py`, no ROS).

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

## Step 6. Drive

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

Start terminal 4 last. A window shows the run live: the true path, the odometry, my EKF and its ellipse. After about one minute it says `lap done`. Then press **Ctrl+C** in terminals 2 and 3. Terminal 2 saves `ekf.png`. If a red error appears after Ctrl+C but it also says `Saved`, everything is fine.

**Keep `run1`:** steps 05 and 06 use this recording. To record again, delete or rename the old `run1` first.

To see the ellipse live, open `rviz2`, set **Fixed Frame** to `odom`, and add the topic `/filter_pose`.

## Result

![Left: Gazebo from above. Right: what my EKF thinks, live](images/pillars.gif)

The sensor is off for a while in the middle: watch the ellipse grow, then snap back at the next pillar.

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

Question 3 is SLAM.
