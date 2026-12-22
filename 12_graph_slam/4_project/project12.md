# Project 12 · My graph optimizer

First the course data, where the right answers are known. Then my own drive through the house.

[← Back to the checklist](../README.md)

![My drive before and after closing the loops](images/close_loop.png)

## How it uses the lectures

| Lectures 15 to 17 | In `pose_graph.py` |
|---|---|
| Node | A robot pose: 3 numbers in `x` |
| Link | `Links`: from i to j, measurement z, trust Ω |
| Error and Jacobians | `pose_pose` and `pose_landmark` |
| H is almost empty | `coo_matrix`, then `spsolve` |
| Fix the first pose | The `1e6` line |
| Robust links (lecture 18) | `phi`, for step 13 |

## Step 1. Copy the robot

```bash
cd ~/Documents/MyJourneyToASLAMengineer/12_graph_slam/4_project
cp -r ws12_solution/src/my_robot ws12/src/
cd ws12/src/my_robot/my_robot && rm pose_graph.py
```

**Source only one workspace in a terminal.**

## Step 2. Write the optimizer

Create `pose_graph.py` in that folder:

```python
"""Graph SLAM: find the poses (and landmarks) that fit all links best. Sheet 10, in Python.

It is the Gauss-Newton of step 11. New: H is huge but almost empty, so it is stored as a sparse matrix.
All links are handled at once with numpy ("k" below is the number of the link), so there is no loop.
"""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

from my_robot.geometry import normalize_angle


def rotations(angles):
    c, s = np.cos(angles), np.sin(angles)
    return np.array([[c, -s], [s, c]]).transpose(2, 0, 1), np.array([[-s, -c], [c, -s]]).transpose(2, 0, 1)


def pose_pose(x1, x2, z):
    """Error and Jacobians of links between two poses. All inputs are k x 3."""
    R, dR = rotations(x1[:, 2])
    Rz, _ = rotations(z[:, 2])
    d = x2[:, :2] - x1[:, :2]
    Rz_R = np.einsum('kba,kcb->kac', Rz, R)  # Rz^T R^T
    e = np.zeros((len(z), 3))
    e[:, :2] = np.einsum('kab,kb->ka', Rz_R, d) - np.einsum('kba,kb->ka', Rz, z[:, :2])
    e[:, 2] = normalize_angle(x2[:, 2] - x1[:, 2] - z[:, 2])
    A, B = np.zeros((len(z), 3, 3)), np.zeros((len(z), 3, 3))
    A[:, :2, :2], A[:, 2, 2] = -Rz_R, -1
    A[:, :2, 2] = np.einsum('kba,kcb,kc->ka', Rz, dR, d)
    B[:, :2, :2], B[:, 2, 2] = Rz_R, 1
    return e, A, B


def pose_landmark(x, l, z):
    """Error and Jacobians of links from a pose to a landmark."""
    R, dR = rotations(x[:, 2])
    d = l - x[:, :2]
    e = np.einsum('kba,kb->ka', R, d) - z
    A = np.zeros((len(z), 2, 3))
    A[:, :, :2] = -R.transpose(0, 2, 1)
    A[:, :, 2] = np.einsum('kba,kb->ka', dR, d)
    return e, A, R.transpose(0, 2, 1)


class Links:
    """Many links of the same kind. i, j: where the two ends start in the state vector."""

    def __init__(self, function, i, j, z, omega, robust=None):
        self.function, self.i, self.j = function, np.array(i, int), np.array(j, int)
        self.z, self.omega = np.array(z, float), np.array(omega, float)
        self.robust = np.zeros(len(self.i), bool) if robust is None else np.array(robust, bool)

    def linearize(self, x):
        n2 = self.z.shape[1]  # 3 for a pose, 2 for a landmark
        at_i, at_j = self.i[:, None] + np.arange(3), self.j[:, None] + np.arange(n2)
        e, A, B = self.function(x[at_i], x[at_j], self.z)
        chi2 = np.einsum('ka,kab,kb->k', e, self.omega, e)
        return e, A, B, at_i, at_j, chi2


def optimize(x, groups, iterations=50, small=1e-4, phi=None):
    """x: all poses and landmarks in one long vector. groups: list of Links.

    phi: robust links with an error much bigger than this are trusted less (lecture 18).
    Returns the new x and the total error after every iteration.
    """
    x, history = np.array(x, float), []
    for _ in range(iterations):
        rows, columns, values, b, total = [], [], [], np.zeros(len(x)), 0.0
        for g in groups:
            e, A, B, at_i, at_j, chi2 = g.linearize(x)
            total += chi2.sum()
            s = np.ones(len(e))
            if phi is not None:
                s[g.robust] = np.minimum(1, 2 * phi / (phi + chi2[g.robust]))
            omega = g.omega * (s ** 2)[:, None, None]
            for J1, at1 in ((A, at_i), (B, at_j)):
                np.add.at(b, at1, np.einsum('kab,kac,kc->kb', J1, omega, e))          # b += J^T Omega e
                for J2, at2 in ((A, at_i), (B, at_j)):
                    block = np.einsum('kab,kac,kcd->kbd', J1, omega, J2)              # H += J^T Omega J
                    rows.append(np.repeat(at1, at2.shape[1], axis=1).ravel())
                    columns.append(np.tile(at2, at1.shape[1]).ravel())
                    values.append(block.ravel())
        history.append(total)
        first = np.arange(3)  # the first pose must stay where it is
        rows, columns, values = rows + [first], columns + [first], values + [np.full(3, 1e6)]
        H = coo_matrix((np.concatenate(values), (np.concatenate(rows), np.concatenate(columns)))).tocsc()
        dx = spsolve(H, -b)
        x += dx
        if np.abs(dx).max() < small:
            break
    history.append(sum(g.linearize(x)[-1].sum() for g in groups))
    return x, history
```

`np.einsum` multiplies many small matrices at once. `'kab,kb->ka'` means: for every link k, matrix times vector.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/12_graph_slam/4_project/ws12
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
```

**Expect:** `19 passed`.

## Step 3. The course data

Python can't read Octave's text files, so Octave converts them once:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/12_graph_slam/4_project/ws12 && mkdir -p mat && cd mat
for f in simulation-pose-landmark simulation-pose-pose intel dlr; do
  octave --no-gui --eval "load ../../../3_code/data/$f.dat; save('-v7', '$f.mat', 'g')"
done
cd ..
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run my_robot course_graphs mat
```

| Data | First error | Final error | Sheet 10 says |
|---|---|---|---|
| simulation-pose-landmark | 3030 | **474** | 474 |
| simulation-pose-pose | 138862234 | **8269** | 8269 |
| intel | 1795139 | **360** | 360 |
| dlr | 369655336 | **56860** | 56860 |

![Course data before and after](images/course_graphs.png)

## Step 4. My own drive

The recording `drive1` is from [project 08](../../08_grid_maps/4_project/project08.md). There is one on this computer in `ws08_solution/drive1`. If I made my own, I use `ws08` in the path.

```bash
ros2 run my_robot close_loop ../../../08_grid_maps/4_project/ws08_solution/drive1
```

- A new pose every 0.5 m or 0.5 rad: 93 poses.
- 92 links from the wheels, and 19 loop links (the red lines).
- The loop links are still faked: the true pose plus noise. In step 13 the lidar finds them.

| | Average error | Walls wrong by |
|---|---|---|
| Wheels only | 1.24 m | 57 cm |
| After closing the loops | 0.36 m | 22 cm |

**Why is it not perfect?** Loop links only help where the robot comes back. In between there are only the bad wheels. Step 13 adds scan matching there.

## Think about it

1. Remove the `1e6` line. What error do you get, and why?
2. Use only the last loop link. Is the map much worse?
