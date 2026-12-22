# Solutions 11 · Least squares

Questions and reference solutions for step 11. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [Normal equations](#the-normal-equations) · [Gauss-Newton](#one-gauss-newton-step) · [Calibration](#sheet-9-error-and-jacobian)

**Code (sheet 9):** [Calibrate](#calibrate) · [Correct](#correct-the-odometry) · [Chain](#chain-the-motions) · [Test](#test)

## The normal equations

**Question:** Derive H·Δx = −b.

![Handwritten derivation of the normal equations](s11_q1_normal_equations.png)

## One Gauss-Newton step

![Handwritten Gauss-Newton on a 1D problem](s11_q2_gauss_newton.png)

## Sheet 9: error and Jacobian

![Handwritten Jacobian of the calibration](s11_q3_calibration.png)

## Sheet 9: the code

**Start at the bottom of each file, in the order below.** Then the line numbers stay right while you paste.

### Calibrate

File: [`3_code/octave/ls_calibrate_odometry.m`](../3_code/octave/ls_calibrate_odometry.m).

Replace **line 39** (Jacobian) with:

```octave
  u = Z(i, 4:6);
  J = -[u, zeros(1,6); zeros(1,3), u, zeros(1,3); zeros(1,6), u];
```

Replace **line 31** (error) with:

```octave
  e = Z(i, 1:3)' - X * Z(i, 4:6)';
```

Replace **line 20** (solve) with:

```octave
  dx = -H \ b;
  X += reshape(dx, 3, 3)';
```

Replace **lines 16 to 18** (add every measurement) with:

```octave
  for i = 1:size(Z, 1)
    e = error_function(i, X, Z);
    J = jacobian(i, Z);
    H += J' * J;
    b += J' * e;
  end
```

Replace **line 14** (empty system) with:

```octave
  H = zeros(9, 9);
  b = zeros(9, 1);
```

`reshape(dx, 3, 3)'` has a `'` because Octave fills a matrix column by column, and my unknowns go row by row.

### Correct the odometry

File: [`3_code/octave/apply_odometry_correction.m`](../3_code/octave/apply_odometry_correction.m).

Replace **line 8** (correct every row) with:

```octave
  C = (X * U')';
```

### Chain the motions

File: [`3_code/octave/compute_trajectory.m`](../3_code/octave/compute_trajectory.m).

Replace **lines 13 to 16** (chain the motions) with:

```octave
  for i = 1:size(U,1)
    currentPose = currentPose * v2t(U(i, :));
    T(i+1, :) = t2v(currentPose)';
  end
```

### Test

```bash
cd ~/Documents/MyJourneyToASLAMengineer/11_least_squares/3_code/octave
octave --no-gui LSCalibrateOdometry.m
```

**Expect:**

```
   1.0019e+00   4.6862e+00  -4.6863e-01
   7.1722e-03   4.4573e-01   5.2008e-02
   4.8725e-03  -1.9555e+00   1.2189e+00
```

The picture `3_code/plots/odometry-calibration.png` is the same as in the sheet:

![Uncalibrated, scan-matched and calibrated odometry](odometry-calibration.png)

Look at the last number, 1.22: the robot really turned 22% more than its wheels said.
