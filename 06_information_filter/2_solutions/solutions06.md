# Solutions 06 · Information filter

Questions and reference solutions for step 06. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

There is no exercise sheet for this step.

**By hand:** [Two forms](#two-ways-to-write-a-gaussian) · [Adding](#why-correcting-is-adding) · [The family](#the-kalman-family)

## Two ways to write a Gaussian

**Question:** Convert a small Gaussian (μ, Σ) to (ξ, Ω), and back.

![Handwritten conversion](s06_q1_two_forms.png)

Check it in Python:

```bash
python3 -c "
import numpy as np
sigma, mu = np.array([[2, 1], [1, 1]]), np.array([1, 2])
omega = np.linalg.inv(sigma); xi = omega @ mu
print(omega.round(6), xi.round(6), np.linalg.solve(omega, xi).round(6))"
```

**Expect:** `[[ 1. -1.] [-1.  2.]]`, then `[-1.  3.]`, then `[1. 2.]`

## Why correcting is adding

**Question:** Do the Kalman gain example of step 03 again, with information.

![Handwritten example of adding information](s06_q2_adding.png)

## The Kalman family

**Question:** Make a one-page table of KF, EKF, UKF, EIF and SEIF.

![The Kalman family on one page](s06_q3_family.png)

[Project 06](../4_project/project06.md) adds my own numbers to this table.
