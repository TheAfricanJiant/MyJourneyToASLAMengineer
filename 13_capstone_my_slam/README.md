# 13 · ⭐ Capstone: my own SLAM

Join every step into one ROS 2 SLAM system.

[← 12](../12_graph_slam/README.md) · [🗺 Roadmap](../README.md) · [14 →](../14_capstone_my_slam/README.md)

## Before I go offline

- [ ] Install the Leo Rover (5.8 MB):

```bash
sudo apt install ros-jazzy-leo-description
```

## 1. Study

- [ ] Watch lecture 18 and 20 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides: robust methods](1_study/slam18-robust.pdf)
- [ ] [Slides: front-ends](1_study/slam20-frontends.pdf)
- [ ] [Robust mapping paper](1_study/olson13ijrr.pdf) (optional)

## 2. Solve by hand

**📖 [Solutions 13](2_solutions/solutions13.md)**: questions, drawings and answers.

- [ ] Draw my full system: every node, input and output
- [ ] Explain how ICP matches two scans
- [ ] Explain how one false loop closure ruins a map

## 4. Build

![The Leo Rover in the house](4_project/images/leo.png)

**🤖 Project guide: [project13.md](4_project/project13.md)** · [finished version](4_project/ws13_solution/src/my_robot)

- [ ] Copy the robot (step 1)
- [ ] Write `icp.py` (step 2) and `my_slam.py` (step 3), and pass the tests
- [ ] My SLAM vs `slam_toolbox` on my own robot (step 4)
- [ ] Again with the wheels only (step 5)
- [ ] Again on the **Leo Rover** (step 6)

## Done when

- [ ] My SLAM maps a Gazebo world with a loop
- [ ] I have a results table: mine vs `slam_toolbox`
