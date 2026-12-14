# ⭐ P09 — Particle filter & Monte Carlo localization vs Nav2 AMCL

**Theory:** L11 (`slam11`), PR ch. 4.3, 8.3 (+ 8.3.5 KLD sampling, AMCL's "adaptive" part). Framework: `pf_framework`.
**Builds on:** P02, P08 (map), P07 (harness), the likelihood-field code in `archive/00_bayes_filter_first_pass/6_*`. **Feeds into:** P10, P13.

## Build
- `robolab/filters/pf.py`: sampling from the motion model, importance weights, **low-variance resampling**.
- Landmark PF in the simulator (compare against P03 EKF: multimodal cases, e.g. symmetric landmark layouts).
- **MCL** on an occupancy grid with a likelihood-field laser model → ROS node.
- Benchmark vs `nav2_amcl` with the P07 harness (same map, same bag).

## Experiments
- Global localization (unknown start) and the **kidnapped robot** problem: EKF fails, PF recovers?
- Particle count vs accuracy vs CPU.

## Done when
- [ ] Kidnapped-robot demo
- [ ] My MCL vs AMCL table (APE, convergence time, CPU)

[← P08](../p08_occupancy_mapping/README.md) · [Roadmap](../../README.md) · [Next: P10 →](../p10_fastslam/README.md)
