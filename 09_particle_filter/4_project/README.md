# Build: ⭐ My particle filter vs AMCL

**ROS?** Yes, after the Octave sheet.

**Robot:** **Same robot with lidar**, and the map saved in step 08.

## Do

1. Finish the particle filter part of sheet 7 in Octave.
2. Write Monte Carlo localization: move the particles, weigh them with the laser, resample. Reuse the likelihood field from `02_bayes_filter/3_code/`.
3. Show the particles in RViz. Start with the robot's position unknown.
4. "Kidnap" the robot: move it in Gazebo and see if your filter recovers.
5. Play the same rosbag through Nav2 AMCL (`nav2_amcl` and `nav2_map_server`, about 1 MB).

## Done when

- [ ] It finds the robot from an unknown start
- [ ] I have a table: mine vs AMCL

[← Back to the checklist](../README.md)
