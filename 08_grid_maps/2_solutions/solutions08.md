# Solutions 08 · Grid maps

Questions and reference solutions for step 08. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [Log odds](#why-log-odds) · [Three cells](#one-beam-by-hand)

**Code (sheet 7, first part):** [Log odds](#log-odds-and-back) · [World to map](#world-to-map) · [Sensor model](#inverse-sensor-model) · [Test](#test)

## Why log odds?

**Question:** Derive the log-odds update of a grid map.

**Answer:** With log odds, adding a scan to the map is one `+`.

![Handwritten derivation of the log-odds update](s08_q1_log_odds.png)

## One beam by hand

**Question:** Update the cells along one laser beam.

![Handwritten update of four cells](s08_q2_three_cells.png)

## Sheet 7: the code

**Start at the bottom of each file, in the order below.** Then the line numbers stay right while you paste.

### Log odds and back

File: [`3_code/octave/prob_to_log_odds.m`](../3_code/octave/prob_to_log_odds.m).

Replace **line 5** (log odds) with:

```octave
l = log(p ./ (1 - p));
```

File: [`3_code/octave/log_odds_to_prob.m`](../3_code/octave/log_odds_to_prob.m).

Replace **line 5** (probability) with:

```octave
p = 1 - 1 ./ (1 + exp(l));
```

The dot in `./` means: for every number in the matrix.

### World to map

File: [`3_code/octave/world_to_map_coordinates.m`](../3_code/octave/world_to_map_coordinates.m).

Replace **line 9** (meters to cells) with:

```octave
% The offset is a column, so Octave subtracts it from every point
pntsMap = ceil((pntsWorld - offset) / gridSize);
```

### Inverse sensor model

File: [`3_code/octave/inv_sensor_model.m`](../3_code/octave/inv_sensor_model.m).

Replace **line 60** (hit cells) with:

```octave
% After the free cells, so a hit wins over a pass
hit = sub2ind(size(map), laserEndPntsMapFrame(1,:), laserEndPntsMapFrame(2,:));
mapUpdate(hit) = prob_to_log_odds(probOcc);
```

Replace **line 57** (free cells) with:

```octave
free = sub2ind(size(map), freeCells(1,:), freeCells(2,:));
mapUpdate(free) = prob_to_log_odds(probFree);
```

Replace **lines 48 to 51** (cells along one beam) with:

```octave
        [X,Y] = bresenham([robPoseMapFrame'; laserEndPntsMapFrame(:,sc)']);
        freeCells = [freeCells, [X; Y]];
```

Replace **line 35** (cells where the beams end) with:

```octave
laserEndPntsMapFrame = world_to_map_coordinates(laserEndPnts(1:2,:), gridSize, offset);
```

Replace **line 26** (cell of the robot) with:

```octave
robPoseMapFrame = world_to_map_coordinates(robPose(1:2), gridSize, offset);
```

- `sub2ind` turns rows and columns into one number per cell, so a cell is only updated once per scan.
- The help text in the stub shows `bresenham(map, ...)`, but the real function takes only the two points.

### Test

```bash
cd ~/Documents/MyJourneyToASLAMengineer/08_grid_maps/3_code/octave
octave --no-gui gridmap.m
```

**It is slow** (686 scans, and a picture for each). For a quick test, use `for(t=1:20)` on line 48.

**Expect:** the last picture, `3_code/plots/gridmap_686.png`, looks like this:

![Grid map of the MIT building, 0.5 m cells](gridmap_686.png)
