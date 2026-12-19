# Project 06 · The information filter, and the whole family

The same filter in other clothes. Then all of them on one recording.

[← Back to the checklist](../README.md)

![Covariance and information matrix of SLAM](images/matrices.png)

## How it uses lectures 7 to 9

| Lecture | In the project |
|---|---|
| Ω = Σ⁻¹, ξ = Ω μ | What `EIF` stores |
| Predicting is expensive | `predict` goes to μ, Σ and back |
| Correcting is adding | Two lines with `+` in `correct` |
| The information matrix is almost sparse | The picture above |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/06_information_filter/4_project
cp -r ws06_solution/src/my_robot ws06/src/
cd ws06/src/my_robot/my_robot && rm eif.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the information filter

Create `eif.py` in that folder:

```python
"""Extended information filter: the EKF, written with omega = inverse(sigma) and xi = omega * mu."""
import numpy as np

from my_robot.ekf import EKF, Q
from my_robot.geometry import normalize_angle
from my_robot.models import h, jacobian_H


class EIF:
    def __init__(self, mu=(0, 0, 0), sigma=1e-6 * np.eye(3)):
        self.omega = np.linalg.inv(sigma)
        self.xi = self.omega @ np.array(mu, dtype=float)

    @property
    def sigma(self):
        return np.linalg.inv(self.omega)

    @property
    def mu(self):
        return np.linalg.solve(self.omega, self.xi)

    def predict(self, motion):
        # The expensive part: go back to mu and sigma, predict, and return
        normal = EKF(self.mu, self.sigma)
        normal.predict(motion)
        self.omega = np.linalg.inv(normal.sigma)
        self.xi = self.omega @ normal.mu

    def correct(self, z, pillar):
        # The cheap part: information is simply added
        mu = self.mu
        H = jacobian_H(mu, pillar)
        surprise = z - h(mu, pillar)
        surprise[1] = normalize_angle(surprise[1])
        self.omega = self.omega + H.T @ np.linalg.inv(Q) @ H
        self.xi = self.xi + H.T @ np.linalg.inv(Q) @ (surprise + H @ mu)
```

```bash
cd ~/Documents/MyJourneyToASLAMengineer/06_information_filter/4_project/ws06
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `18 passed`.

## Step 3. The whole family

The recording is from [project 03](../../03_kalman_filter_ekf/4_project/project03.md), step 5. If I haven't made one yet, there is one on this computer in `ws03_solution/run1`.

```bash
ros2 run my_robot family ../../../03_kalman_filter_ekf/4_project/ws03_solution/run1
```

| Filter | Error | Inside 95% | Time per step |
|---|---|---|---|
| EKF | 0.206 m | 97% | 0.5 ms |
| UKF | 0.208 m | 97% | 2.8 ms |
| EIF | 0.206 m | 97% | 0.8 ms |

The EKF and EIF differ by 0.00000000000003 m. It is the same filter.

## Why does anyone use it?

Look at the picture at the top. It is EKF SLAM on the same recording, with black for strong connections:

| Matrix | Entries that are nearly zero |
|---|---|
| Covariance Σ | 6% |
| Information Ω | **64%** |

In Σ, every pillar is connected to every other pillar. In Ω, a pillar is only connected to its neighbours.

A computer can skip the zeros. SEIF uses this, and graph SLAM in [step 12](../../12_graph_slam/README.md) does too.

## Think about it

1. Which filter is best when I get 100 measurements per step? And with none?
2. Why is pillar 4 connected to pillar 3 in Ω, but not to pillar 8?
