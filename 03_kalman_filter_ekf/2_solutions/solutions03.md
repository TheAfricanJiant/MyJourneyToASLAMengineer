# Solutions 03 · Kalman filter & EKF

Questions and reference solutions for step 03. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [1(a) to (c)](#exercise-1a-to-c-bayes-filter-and-ekf) · [1(d)](#exercise-1d-every-symbol) · [2(a)](#exercise-2a-jacobian-of-the-motion) · [2(b)](#exercise-2b-jacobian-of-the-sensor) · [Kalman gain](#what-does-the-kalman-gain-do)

## Exercise 1(a) to (c): Bayes filter and EKF

**Question:** What are the two steps of the Bayes filter? What do the three probabilities mean, and which Gaussians are they in EKF SLAM?

**Answer:** Predict makes the belief wider, correct makes it narrower. In the EKF, every belief is one bell curve.

![Handwritten solution to exercise 1, parts a to c](s03_q1_two_steps.png)

## Exercise 1(d): every symbol

**Question:** Explain every part of EKF SLAM, why it is needed, and its size.

![Table with every symbol and its size](s03_q1d_symbols.png)

## Exercise 2(a): Jacobian of the motion

**Question:** Derive the Jacobian of the motion function g for the robot pose.

**Answer:** It is the identity, except for the last column: a wrong angle moves the robot sideways.

![Handwritten solution to exercise 2a](s03_q2a_jacobian_G.png)

## Exercise 2(b): Jacobian of the sensor

**Question:** Derive the Jacobian of range and bearing for one landmark.

![Handwritten solution to exercise 2b](s03_q2b_jacobian_H.png)

The EKF of this step knows where the pillars are, so it only needs the first three columns. EKF SLAM in step 04 needs all five.

## What does the Kalman gain do?

**Question:** I predict 10 m, the sensor says 12 m. What do I believe?

**Answer:** 11.6 m, because the sensor is four times more certain.

![Handwritten example of the Kalman gain in 1D](s03_q3_kalman_gain.png)

## How do I know my Jacobians are right?

Don't trust the algebra, test it. Change one input by a tiny bit, and see how much the output changes:

```
column of the Jacobian = ( f(x + small) − f(x − small) ) / ( 2 · small )
```

[Project 03](../4_project/project03.md) does this for every Jacobian in `test/test_ekf.py`.
