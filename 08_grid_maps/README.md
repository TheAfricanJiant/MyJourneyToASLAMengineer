# 08 · Grid maps

Turn laser scans into a map.

[← 07](../07_ros2_my_filter_vs_robot_localization/README.md) · [🗺 Roadmap](../README.md) · [09 →](../09_particle_filter/README.md)

## 1. Study

- [ ] Watch lecture 10 ([videos](https://youtube.com/playlist?list=PLgnQpQtFTOGQrZ4O5QzbIHgl3b1JHimN_))
- [ ] [Slides](1_study/slam10-gridmaps.pdf)
- [ ] [Sheet 7](1_study/sheet07.pdf) (grid map part)

## 2. Solve by hand

Put your photos in `2_solutions/`.

- [ ] Derive the log-odds update
- [ ] Update three cells by hand for one laser beam

## 3. Code

Work in `3_code/octave/`.

- [ ] Fill in `prob_to_log_odds.m`, `log_odds_to_prob.m`
- [ ] Fill in `world_to_map_coordinates.m`, `inv_sensor_model.m`

Run it from the main folder:

```bash
cd 08_grid_maps/3_code/octave && octave --no-gui gridmap.m
```

## 4. Build

- [ ] Build a map of a Gazebo world
- [ ] Follow the [project brief](4_project/README.md)

## Done when

- [ ] My map matches the picture in sheet 7
