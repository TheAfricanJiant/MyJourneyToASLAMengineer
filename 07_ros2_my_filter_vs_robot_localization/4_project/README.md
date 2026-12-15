# Build: ⭐ ROS 2: my EKF/UKF vs `robot_localization`

**Theory:** everything in Part B; `robot_localization` docs (state vector, sensor config, covariance).
**Builds on:** step 03, step 05, step 06 (filters), step 03 (Gazebo) (bags, ground truth, harness). **Feeds into:** step 09, step 11, step 13 (the benchmark harness is reused).

## The problem (different from landmark SLAM!)
`robot_localization` fuses **wheel odometry + IMU (+ GPS)** into a continuous pose, with no map.
So your ROS filter state is e.g. `[x, y, θ, v, ω]` (2D) with a constant-velocity motion model,
and measurements are velocities (odom) and yaw rate/yaw (IMU). Extend your step 03/step 05 filters to this model in `robolab/` first, and test it in the step 02 simulator.

## Build
1. **Setup:** `sudo apt install ros-jazzy-robot-localization` (TurtleBot3, evo and the bags come from step 03 (Gazebo))
2. **Ground truth + datasets:** reuse the step 03 (Gazebo) setup; add bags with wheel slip and IMU bias.
3. **`ros2_ws/src/my_localization`** (rclpy): a node that wraps `robolab` filters, subscribes `/odom` + `/imu`,
   publishes `nav_msgs/Odometry` (pose + covariance). Parameter to pick EKF or UKF.
4. **Baseline:** `ekf_node` and `ukf_node` from `robot_localization` with a YAML that uses *exactly* the same inputs.
5. **Harness:** a script/launch that plays a bag, runs all filters, records outputs, then runs `evo_ape` / `evo_rpe` + your NEES.

## Fairness checklist
- [ ] Same sensor fields fused (`odom0_config`, `imu0_config` match your measurement models)
- [ ] Same or documented noise covariances; `two_d_mode: true`
- [ ] `use_sim_time: true`; only **one** node publishes `odom → base_link` TF (`publish_tf: false` for the rest)

## Experiments
Nominal · wheel slip (low-friction patch) · IMU bias · sensor dropouts · bad tuning · CPU & latency per update.

## Done when
- [ ] Results table + trajectory plots for 4 filters (mine EKF/UKF, RL EKF/UKF) across all bags
- [ ] A short report in this folder: where mine wins or loses, and why (tie it back to theory)

[← Back to the checklist](../README.md)
