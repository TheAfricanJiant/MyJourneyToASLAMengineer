# Build: Graph-based SLAM backend

**Theory:** L15 (`slam15` + blackboard), L16 hierarchical (`slam16`), L17 with landmarks (`slam17`). Sheet 10 (`lsslam_framework`). PR ch. 11.
**Builds on:** step 11 (Gauss-Newton), step 06 (information form), step 01 (pose composition). **Feeds into:** step 13.

## Build
- `robolab/graph/`: pose-pose and pose-landmark edges, error + Jacobians, sparse H assembly (`scipy.sparse`), solve.
- Run on `simulation-pose-pose.dat`, `simulation-pose-landmark.dat`, `intel.dat`, `dlr.dat`.
- Anchor the first pose (gauge freedom) and explain why that's needed in `2_solutions/`.

## Experiments
- Iterations vs error; dense vs sparse solve timings on Intel/DLR.
- Bad initial guess → convergence failure, the motivation for L18.

## Done when
- [ ] Optimized Intel + DLR maps plotted, matching the course's expected results
- [ ] Sparse solver much faster than dense (show numbers)

[← Back to the checklist](../README.md)
