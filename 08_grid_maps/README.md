# 08 · Grid maps

Turn laser scans into a map.

[← 07](../07_ros2_my_filter_vs_robot_localization/README.md) · [🗺 Roadmap](../README.md) · [09 →](../09_particle_filter/README.md)

## 1. Study

- [ ] Watch lecture 10 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam10-gridmaps.pdf)
- [ ] [Sheet 7](1_study/sheet07.pdf) (grid map part)

## 2. Solve by hand

**📖 [Solutions 08](2_solutions/solutions08.md)**: questions, drawings and answers.

- [ ] Derive the log-odds update
- [ ] Update three cells by hand for one laser beam

## 3. Code

Work in `3_code/octave/`. **The code, with file and line: [Solutions 08](2_solutions/solutions08.md#sheet-7-the-code).**

- [ ] Fill in `prob_to_log_odds.m`, `log_odds_to_prob.m`
- [ ] Fill in `world_to_map_coordinates.m`, `inv_sensor_model.m`

Run it from the main folder:

```bash
cd 08_grid_maps/3_code/octave && octave --no-gui gridmap.m
```

## 4. Build

![My robot maps a house](4_project/images/three_maps.png)

**🤖 Project guide: [project08.md](4_project/project08.md)** · [finished version](4_project/ws08_solution/src/my_robot)

- [ ] Copy the robot (step 1)
- [ ] Write `grid_map.py` and pass the tests (step 2)
- [ ] Drive, and watch the map grow in RViz (step 3)
- [ ] Make three maps of the same drive (step 4)
- [ ] Keep the recording `drive1` for steps 09, 11, 12 and 13

## Done when

- [ ] My map matches the picture in sheet 7
