# P03b — My EKF on real ROS 2 data (offline, from Gazebo bags)

**Why here:** get into ROS 2 and Gazebo early, without mixing ROS plumbing into the filter math.
The filter stays plain Python; ROS is only the data source.
**Builds on:** P03 (EKF + metrics). **Feeds into:** P07 (this becomes its benchmark harness).

## Build
1. **Setup:** `sudo apt install ros-jazzy-turtlebot3* ros-jazzy-rosbag2-storage-mcap` · `pip install evo` · `export TURTLEBOT3_MODEL=burger`
2. Launch TurtleBot3 in Gazebo, drive it with teleop.
3. **Ground truth:** bridge the robot's true pose from Gazebo (`ros_gz_bridge`, pose topic → `geometry_msgs/PoseStamped` or `tf2_msgs/TFMessage`).
4. **Record:** `ros2 bag record /odom /imu /cmd_vel /clock <ground-truth topic>`. Make 3 drives: straight + turns, figure-8, long loop.
5. **Reader:** `robolab/io_rosbag.py` turns a bag into NumPy arrays using `rosbag2_py`, so you need no running nodes.
6. Adapt the P03 EKF state to `[x, y, θ]` predicted from **wheel odometry** and corrected with **IMU yaw rate / yaw**
   (no landmarks in Gazebo yet). Questions for your notes: which IMU fields are absolute vs relative? What does that mean for drift?

## Experiments
- Raw `/odom` vs your EKF vs ground truth: `evo_ape`, `evo_traj --plot`.
- Inflate the odometry noise in your filter: when does the IMU take over?

## Done when
- [ ] 3 bags recorded (keep them local, gitignored)
- [ ] Trajectory plot: ground truth / raw odom / my EKF
- [ ] APE numbers in a table here

[← P03](../p03_ekf_localization/README.md) · [Roadmap](../../README.md) · [Next: P04 →](../p04_ekf_slam/README.md)
