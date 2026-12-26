# Project 02 · Which door is this?

The robot is somewhere in a corridor and doesn't know where. It finds out with noisy wheels, a bad door sensor and a Bayes filter.

[← Back to the checklist](../README.md)

![The robot in the corridor with three open doors](images/robot.png)

## Continuing from my first pass

In May I wrote a Bayes filter in plain Python: [my first pass](../3_code/README.md).

| Scripts | Keep? |
|---|---|
| 1 to 3: predict and correct in 1D | ✅ Correct. This project continues from script 3 |
| 4 and 5: odometry motion model | ✅ Correct formulas, but the noise has a fixed size |
| 6: laser likelihood field | ✅ Correct. I need it in step 09 |
| 7: "full Bayes filter" | ❌ The noise was a guess |

**But previously I used a bad assumption for the noise.** Script 7 did this in every step:

```python
sigma += 0.33                  # uncertainty grows after prediction
sigma *= (0.87 + 0.13 * lik)   # high match, more shrinkage
```

- It grows even when the robot **stands still**.
- It is always a **circle**, but a small turning error moves the robot sideways, not forwards.
- The sensor only changes the size. It never moves the estimate to the right place.

![First pass noise against the motion model](images/banana.png)

Red is my old assumption. Blue is 1000 robots with the noise from the lecture: no motion gives no noise, and driving gives the "banana".

**Now:** noise that depends on the motion, a real predict and correct, and ROS 2.

## Where do the measurements come from?

A filter needs two inputs: motion `u` and a measurement `z`.

| Where | Motion `u` | Measurement `z` |
|---|---|---|
| Sheet 1 (Octave) | `ODOMETRY` lines in `sensor_data.dat` | `SENSOR` lines in the same file: landmark id, distance, angle |
| Project 01 | Wheel angles from Gazebo | **None.** I typed the red box position in |
| My first pass | Made up inside the script | Made up inside the script |
| **This project** | `/odom` from Gazebo, plus noise | **A distance sensor on the robot** |
| Step 08 | | A full lidar |

The sensor is the small red cube. It is a lidar that only looks to the left. A wall is 0.5 m away, and an open door is far away.

> **🧠 Need to know: how 5 beams become "door" or "no door"**
>
> ![A full lidar, then my 5-beam sensor, then only the middle beam becomes /door](images/side_sensor.gif)
>
> 1. **Nothing is cut out of a big scan.** A full lidar (step 08) sends a beam every few degrees, all around. Mine is set in the [URDF](ws02_solution/src/my_robot/urdf/my_robot.urdf.xacro) to send only **5 beams**, between −0.03 and +0.03 rad (±1.7°), pointing left. So `/side_range` already holds just 5 distances.
> 2. **Keep the middle one.** [door_sensor.py](ws02_solution/src/my_robot/my_robot/door_sensor.py) takes `msg.ranges[len(msg.ranges) // 2]`, which is `ranges[2]`. It points straight left.
> 3. **Far means door.** Wall: about 0.5 m. Door: nothing is hit within 4 m, so Gazebo sends `inf`. Anything over 1 m counts as a door.
> 4. **Make it bad on purpose.** Gazebo is too perfect, so the node says "door" with p = 0.7 at a door and p = 0.2 at a wall, the numbers from sheet 2. That's why `/door` is sometimes wrong, and why the filter is needed.
>
> Remade with `python3 misc/draw_side_sensor.py` (top view, no ROS).

Gazebo's wheels and sensor are almost perfect. Two small nodes make them as bad as real ones, so I know exactly how big the noise is:

| Node | In → out | What it does |
|---|---|---|
| `noisy_odometry` | `/odom` → `/odom_noisy` | Adds the motion noise |
| `door_sensor` | `/side_range` → `/door` | Says door or no door, with the **0.7 and 0.2 from sheet 2** |

## How it uses lecture 3

| Lecture or sheet 2 | In the project |
|---|---|
| Prior: I know nothing | Every place gets the same chance |
| Predict: the robot paints | The robot drives |
| Correct: the sensor says colored | The sensor says door |
| Odometry model (slides 18 and 19) | `motion_model.py` |

<!-- build-order -->
## Build it by hand: which files, in which order

Start at the top. Each file only needs the files above it. ✍ = I write it, 📦 = copied in step 1 (I can read it, but don't have to).

```text
 ✍  bayes.py           The Bayes filter: predict and correct (lecture 3, …
 📦 corridor.py        The map and the door sensor model
 📦 geometry.py        Lecture 2 in Python: poses as homogeneous matrices
      ▼
 ✍  motion_model.py    The odometry motion model (lecture 3, slides 18 and 19)
 📦 plots.py           All the drawing for corridor_filter.py
      ▼
 📦 banana.py          First pass noise against the motion model: 1000 …
 📦 corridor_filter.py Where in the corridor am I? A 1D Bayes filter on …
 📦 noisy_odometry.py  /odom -> /odom_noisy
      ▼
    ros2 run my_robot noisy_odometry
    ros2 run my_robot corridor_filter
    ros2 run my_robot banana
```

Check each ✍ file before the next: `pytest test/test_filter.py`.
<!-- /build-order -->

## Step 1. Copy the robot

Copy everything, then delete the two files I write myself.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/02_bayes_filter/4_project
mkdir -p ws02/src
cp -r ws02_solution/src/my_robot ws02/src/
rm ws02/src/my_robot/my_robot/motion_model.py ws02/src/my_robot/my_robot/bayes.py
```

New since project 01: the sensor in [the URDF](ws02_solution/src/my_robot/urdf/my_robot.urdf.xacro), and [the map of the doors](ws02_solution/src/my_robot/my_robot/corridor.py).

**Source only one workspace in a terminal.** Open new terminals if project 01 is still sourced.

## Step 2. Write the motion noise

Create `ws02/src/my_robot/my_robot/motion_model.py`:

```python
"""The odometry motion model (lecture 3, slides 18 and 19)."""
import numpy as np

from my_robot.geometry import normalize_angle, t2v, v2t

# How much noise, compared to the motion:
A_TURN_TURN = 0.1    # turning makes the turn uncertain
A_TURN_DRIVE = 0.3   # driving makes the turn uncertain [rad per m]
A_DRIVE_DRIVE = 0.2  # driving makes the distance uncertain
A_DRIVE_TURN = 0.1   # turning makes the distance uncertain [m per rad]


def get_motion(old, new):
    """Two odometry poses -> (turn, drive, turn). Slide 18. For forward driving."""
    dx, dy = new[0] - old[0], new[1] - old[1]
    t = np.hypot(dx, dy)
    r1 = normalize_angle(np.arctan2(dy, dx) - old[2]) if t > 0.01 else 0.0
    r2 = normalize_angle(new[2] - old[2] - r1)
    return r1, t, r2


def noise_sizes(r1, t, r2):
    """Sigma of each part. No motion gives no noise."""
    sigma_r1 = A_TURN_TURN * abs(r1) + A_TURN_DRIVE * t
    sigma_t = A_DRIVE_DRIVE * t + A_DRIVE_TURN * (abs(r1) + abs(r2))
    sigma_r2 = A_TURN_TURN * abs(r2) + A_TURN_DRIVE * t
    return sigma_r1, sigma_t, sigma_r2


def sample_motion(pose, motion, rng):
    """Move a pose by a motion with random noise added. Slide 19."""
    r1, t, r2 = rng.normal(motion, noise_sizes(*motion))
    return t2v(v2t(pose) @ v2t([0, 0, r1]) @ v2t([t, 0, 0]) @ v2t([0, 0, r2]))
```

- `get_motion` is exercise 2 of sheet 1, backwards: from two poses to turn, drive, turn.
- `noise_sizes` replaces `sigma += 0.33`. Every part is multiplied by the motion.
- `sample_motion` chains the same matrices as project 01, with noise added.

## Step 3. Write the Bayes filter

Create `ws02/src/my_robot/my_robot/bayes.py`. It is [script 3](../3_code/3_observation_model_correction_step.py) with one change: `correct` takes any likelihood, not only a bell curve.

```python
"""The Bayes filter: predict and correct (lecture 3, slide 10)."""
import numpy as np


def predict(belief, positions, moved, sigma):
    """Motion: shift the belief and make it wider."""
    new_belief = np.zeros(len(belief))
    for x_prev, p in zip(positions, belief):
        new_belief += p * np.exp(-0.5 * ((positions - (x_prev + moved)) / sigma) ** 2)
    return new_belief / new_belief.sum()


def correct(belief, likelihood):
    """Sensor: multiply by how well each position explains the reading."""
    new_belief = likelihood * belief
    return new_belief / new_belief.sum()
```

> **🧠 Need to know: this is slide 10, line by line**
>
> ![Slide 10: the prediction and the correction step](images/slide10.png)
>
> The corridor is cut into cells 5 cm wide, so `positions` is a list of x values and `belief[i]` is the chance that I am at `positions[i]`. On a grid, **the integral becomes a sum over the cells**.
>
> | Slide 10 | In `bayes.py` |
> |---|---|
> | bel(x<sub>t-1</sub>), the old belief | `belief` |
> | ∫ … dx<sub>t-1</sub>: go over every old place | `for x_prev, p in zip(positions, belief):` and `+=` |
> | p(x<sub>t</sub> \| u<sub>t</sub>, x<sub>t-1</sub>): where can I land from `x_prev`? | `np.exp(-0.5 * ((positions - (x_prev + moved)) / sigma) ** 2)`, a bell curve around `x_prev + moved` |
> | bel̄(x<sub>t</sub>), the predicted belief | what `predict` returns |
> | p(z<sub>t</sub> \| x<sub>t</sub>): how well each place explains the reading | `likelihood`, made by `corridor.py`: 0.7 or 0.2 if the sensor said door, 0.3 or 0.8 if not |
> | η · … · bel̄(x<sub>t</sub>) | `likelihood * belief`, then `/ new_belief.sum()` |
>
> - **η is just "divide by the sum"**, so the chances add up to 1 again.
> - The bell curve has no 1/(σ√2π) in front. It is the same number for every cell, so the divide by the sum removes it anyway.
> - `u_t` is `moved` and `sigma`. Both come from the motion model of step 2.

Build and test:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/02_bayes_filter/4_project/ws02
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
(cd src/my_robot && python3 -m pytest test)
ros2 run my_robot banana
```

**Expect:** `8 passed`, and a `banana.png` like the one above. One of the tests is the painting robot: 0.0148.

## Step 4. Find the robot

Use three terminals. In each one, first run:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/02_bayes_filter/4_project/ws02
source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

| Terminal | Run |
|---|---|
| 1 | `ros2 launch my_robot sim.launch.py` |
| 2 | `ros2 run my_robot corridor_filter` |
| 3 | `ros2 run my_robot drive_corridor` |

Start terminal 2 before 3. A plot window opens and shows the belief live while the robot drives. After about 35 seconds the robot stops. Press **Ctrl+C** in terminal 2, and it saves `belief.png`.

The filter is in [corridor_filter.py](ws02_solution/src/my_robot/my_robot/corridor_filter.py). All the drawing is in the helper [plots.py](ws02_solution/src/my_robot/my_robot/plots.py), so the node has no plotting code: one line, `BeliefPlot(...)`, opens the live window and saves `belief.png`. These are the lines that matter:

```python
# Predict with the motion. Sigma can't be much smaller than a cell
sigma = max(noise_sizes(*motion)[1], CELL / 2)
self.belief = predict(self.belief, self.positions, motion[1], sigma)
# Correct with the door sensor
self.belief = correct(self.belief, likelihood(self.door, self.positions))
```

## Result

![The robot drives the corridor; its belief is drawn right under it](images/corridor.gif)

![The belief at five moments](images/belief.png)

Blue is the belief, red is the true position, and grey shows the doors.

| Moment | What the robot thinks |
|---|---|
| Start | I could be anywhere |
| After door 1 | "I passed a door." Door 1 or door 3 fit best |
| After door 2 | Two doors so close together: most likely doors 1 and 2 |
| After 80 steps | One peak. Best guess 8.45 m, true position 8.56 m |

The noise is random, so every run is a little different.

## Step 5. Record a run for step 03

Start again as in step 4. Before driving, run this in a fourth terminal, and stop it with Ctrl+C at the end:

```bash
ros2 bag record -o run1 /odom_noisy /ground_truth /door
```

## Think about it

1. Put the doors at equal distances, in `corridor.py` and `corridor.sdf`. What happens to the belief, and why?
2. Set `P_DOOR_AT_WALL` to 0.7, the same as `P_DOOR_AT_DOOR`. What does the sensor tell you now?
3. The corridor has 201 cells. How many would I need for x, y and θ in a whole building?

Question 3 is why the next step uses a bell curve instead of cells: the Kalman filter.
