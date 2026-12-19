# 07 · ⭐ ROS 2: my filter vs robot_localization

Put my filter in a ROS 2 node and measure it against the standard package.

[← 06](../06_information_filter/README.md) · [🗺 Roadmap](../README.md) · [08 →](../08_grid_maps/README.md)

## Before I go offline

- [ ] Install the two packages (about 7 MB):

```bash
sudo apt install ros-jazzy-robot-localization ros-jazzy-turtlebot3-description python3-psutil
```

## 2. Solve by hand

**📖 [Solutions 07](2_solutions/solutions07.md)**: the model with wheels and IMU.

- [ ] The state with 5 numbers, and its Jacobian

## 4. Build

![Four filters against the true path](4_project/images/loop.png)

**🤖 Project guide: [project07.md](4_project/project07.md)** · [finished version](4_project/ws07_solution/src/my_robot)

- [ ] Write `fusion.py` and pass the tests (steps 1 and 2)
- [ ] Compare the four filters on my own robot (step 4)
- [ ] Again with slipping wheels (step 5)
- [ ] Again on the TurtleBot3 (step 6)

## Done when

- [ ] I have a results table: my EKF and UKF vs theirs
- [ ] I can explain who wins, and why
