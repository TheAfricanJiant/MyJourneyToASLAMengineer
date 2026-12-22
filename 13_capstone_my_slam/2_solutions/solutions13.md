# Solutions 13 · My own SLAM

Questions and reference solutions for step 13. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

There is no exercise sheet for this step.

**By hand:** [My system](#my-full-system) · [ICP](#scan-matching-with-icp) · [False loops](#one-false-loop-ruins-the-map)

## My full system

**Question:** Draw every part, with its inputs and outputs.

![Handwritten drawing of the whole system](s13_q1_system.png)

## Scan matching with ICP

**Question:** How does the robot find its motion from two laser scans?

![Handwritten explanation of ICP](s13_q2_icp.png)

## One false loop ruins the map

**Question:** Why is one wrong loop closure so dangerous, and what can I do?

![Handwritten example of a false loop](s13_q3_false_loop.png)

[Project 12](../../12_graph_slam/4_project/project12.md) tests exactly this example in `test_pose_graph.py`.
