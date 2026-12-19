# Build: ⭐ My own SLAM

**ROS?** Yes. Everything comes together.

**Robot:** **The complete robot:** noisy odometry, IMU and lidar.

## Do

1. Match each laser scan to the previous one (ICP).
2. Detect when the robot returns to a known place. This replaces the faked loop links from step 12.
3. Optimize the graph, and make it survive a wrong loop link (lecture 18).
4. Build the final map with step 08, and start everything from one launch file.
5. Play the same rosbag through `slam_toolbox` (already installed).

## Done when

- [ ] It maps a world with a loop
- [ ] I have a table and two maps side by side: mine vs `slam_toolbox`

[← Back to the checklist](../README.md)
