# Build: EKF SLAM in Python

**Theory:** L5 (`slam05`), PR ch. 10. Sheet 4 → do it first in Octave: `04_ekf_slam/3_code/`.
**Builds on:** step 03 (same models, bigger state). **Feeds into:** step 05, step 06, step 10 (comparison baseline).

## Build
- `robolab/slam/ekf_slam.py`: state `2N+3`, landmark j at indices `2j+3, 2j+4` (0-based Python!)
  — note this differs from Octave's `2j+2, 2j+3`.
- Landmark initialization on first sighting; sparse updates of only the touched blocks (Fx matrix trick vs efficient slicing — implement both and time them).
- Run on the course dataset (via `robolab/io.py`) and on your simulator.

## Experiments
- Your Python result vs your Octave result on `sensor_data.dat`: should match to numerical precision.
- Runtime vs number of landmarks (expect O(N²)); plot it.
- Watch the landmark correlations grow: plot the correlation matrix over time.
- Loop closure: covariance shrinks for all landmarks when revisiting the start.

## Done when
- [ ] Octave sheet 4 plots produced
- [ ] Python matches Octave
- [ ] O(N²) scaling plot + correlation-matrix animation or snapshots

[← Back to the checklist](../README.md)
