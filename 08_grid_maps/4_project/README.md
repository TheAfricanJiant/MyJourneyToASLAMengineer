# Build: Map a room

**ROS?** Yes, after the Octave sheet.

**Robot:** **+ 2D lidar.** Use a world with walls and a few rooms.

## Do

1. Finish sheet 7 (grid maps) in Octave with the course laser data.
2. Add the lidar to the URDF.
3. Write a node: `/scan` and a pose in, `nav_msgs/OccupancyGrid` out.
4. Make three maps of the same drive, using the true pose, your step 07 filter and the noisy odometry.

## Done when

- [ ] My map of the room is readable in RViz
- [ ] I can explain why the three maps differ

[← Back to the checklist](../README.md)
