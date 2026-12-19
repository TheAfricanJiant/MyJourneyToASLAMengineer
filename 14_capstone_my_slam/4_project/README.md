# Build: ⭐ My SLAM on a known project

**ROS?** Yes, by playing the data as `/scan`. No Gazebo.

**Robot:** **None.** Use real data recorded by someone else's robot.

## Do

1. Start with the MIT CSAIL laser log. You already have it in `08_grid_maps/3_code/data/`.
2. Write a small node that plays it as `/scan`.
3. Run your step 13 SLAM on it, without changing the code for this data.
4. Run `slam_toolbox` on the same data and compare both with the known map in `08_grid_maps/3_code/`.
5. Then try it on a [real robot](../../hardware/README.md).

## Done when

- [ ] My SLAM makes a recognizable map of a real building
- [ ] I wrote down what broke, and how I fixed it

[← Back to the checklist](../README.md)
