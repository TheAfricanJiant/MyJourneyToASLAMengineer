# P02 — 2D robot simulator + Bayes filter

**Theory:** L3 (`slam03`), PR ch. 2, 5 (motion models), 6 (sensor models), `probability-rules.pdf`. Sheet 2.
**Builds on:** P01 and my first pass in [`archive/00_bayes_filter_first_pass`](../../archive/00_bayes_filter_first_pass/README.md) (1D Bayes filter, odometry model: reuse it). **Feeds into:** P03–P06, P08–P10 (the test bed for every algorithm).

## Build
1. **Discrete Bayes filter** (`robolab/bayes.py`): 1D grid world, robot moves left/right with noise,
   noisy door sensor. Plot the belief evolving. This is the course's core idea in its simplest form.
2. **Simulator** (`robolab/sim.py`):
   - Ground-truth trajectory from commanded (v, ω) or odometry (δrot1, δtrans, δrot2)
   - Noisy odometry using the **odometry motion model** (α1..α4 noise parameters)
   - Landmark world (load `course_robot_mapping_ws13/03_exercise_code/ekf_slam_framework/data/world.dat` *and* random worlds)
   - Range-bearing observations with max range + Gaussian noise, known data association (landmark ids)
   - Optional: simulated IMU yaw rate with bias, simulated GPS-like position
   - Seeded RNG, so runs are reproducible
3. `robolab/io.py`: reader for the course `sensor_data.dat` format, so your Python filters can run on the course data too.

## Done when
- [ ] Bayes-filter belief plot converges to the true cell
- [ ] Sampling 1000× from the motion model reproduces the "banana" distribution (PR fig. 5.10)
- [ ] Simulator outputs ground truth, odometry and observations; plot of all three

[← P01](../p01_geometry_toolkit/README.md) · [Roadmap](../../README.md) · [Next: P03 →](../p03_ekf_localization/README.md)
