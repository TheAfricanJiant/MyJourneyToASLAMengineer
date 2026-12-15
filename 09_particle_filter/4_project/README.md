# Build: ⭐ Particle filter & Monte Carlo localization vs Nav2 AMCL

**Theory:** L11 (`slam11`), PR ch. 4.3, 8.3 (+ 8.3.5 KLD sampling, AMCL's "adaptive" part). Sheet 7, particle filter part.
**Builds on:** step 02, step 08 (map), step 07 (harness), the likelihood-field code in `02_bayes_filter/first_pass/6_*`. **Feeds into:** step 10, step 13.

## Build
- `robolab/filters/pf.py`: sampling from the motion model, importance weights, **low-variance resampling**.
- Landmark PF in the simulator (compare against step 03 EKF: multimodal cases, e.g. symmetric landmark layouts).
- **MCL** on an occupancy grid with a likelihood-field laser model → ROS node.
- Benchmark vs `nav2_amcl` with the step 07 harness (same map, same bag).

## Experiments
- Global localization (unknown start) and the **kidnapped robot** problem: EKF fails, PF recovers?
- Particle count vs accuracy vs CPU.

## Done when
- [ ] Kidnapped-robot demo
- [ ] My MCL vs AMCL table (APE, convergence time, CPU)

[← Back to the checklist](../README.md)
