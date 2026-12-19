# Build: Calibrate my robot's wheels

**ROS?** Yes, after the Octave sheet.

**Robot:** **Same robot with a deliberate mistake:** give the odometry a wrong wheel radius and wheel distance.

## Do

1. Finish sheet 9 in Octave.
2. Write a small Gauss-Newton solver in `my_robot`. Step 12 reuses it.
3. Drive, record, and estimate the correct wheel values from the true pose.
4. Run step 07 again with the corrected odometry.

## Done when

- [ ] I recover the real wheel values closely
- [ ] I have the error before and after

[← Back to the checklist](../README.md)
