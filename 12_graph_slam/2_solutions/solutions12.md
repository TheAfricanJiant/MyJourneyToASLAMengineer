# Solutions 12 · Graph SLAM

Questions and reference solutions for step 12. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [Pose to pose](#jacobians-of-pose-to-pose) · [Pose to landmark](#jacobians-of-pose-to-landmark) · [Fix the first pose](#why-fix-the-first-pose)

**Code (sheet 10):** [Task 1](#task-1-errors-and-jacobians) · [Task 2](#task-2-solve) · [Test](#test)

## Jacobians of pose to pose

![Handwritten pose-pose Jacobians](s12_q1_pose_pose.png)

## Jacobians of pose to landmark

![Handwritten pose-landmark Jacobians](s12_q2_pose_landmark.png)

## Why fix the first pose?

![Handwritten example with a matrix that can't be inverted](s12_q3_fix_first_pose.png)

## Sheet 10: the code

**Start at the bottom of each file, in the order below.** Then the line numbers stay right while you paste.

### Task 1: errors and Jacobians

File: [`3_code/octave/compute_global_error.m`](../3_code/octave/compute_global_error.m).

Replace **lines 25 to 27** (pose to landmark) with:

```octave
    X = v2t(x);
    e = X(1:2,1:2)' * (l - x(1:2)) - edge.measurement;
    Fx += e' * edge.information * e;
```

Replace **lines 16 to 18** (pose to pose) with:

```octave
    e = t2v(invt(v2t(edge.measurement)) * invt(x1) * x2);
    Fx += e' * edge.information * e;
```

File: [`3_code/octave/linearize_pose_pose_constraint.m`](../3_code/octave/linearize_pose_pose_constraint.m).

Replace **line 16** (error and Jacobians) with:

```octave
  c = cos(x1(3));  s = sin(x1(3));
  Ri = [c, -s; s, c];
  dRi = [-s, -c; c, -s];        % derivative of Ri for the angle
  Z = v2t(z);
  Rz = Z(1:2,1:2);
  dt = x2(1:2) - x1(1:2);

  e = t2v(invt(Z) * invt(v2t(x1)) * v2t(x2));
  A = [-Rz' * Ri', Rz' * dRi' * dt; 0, 0, -1];
  B = [ Rz' * Ri', zeros(2,1);      0, 0,  1];
```

File: [`3_code/octave/linearize_pose_landmark_constraint.m`](../3_code/octave/linearize_pose_landmark_constraint.m).

Replace **line 13** (error and Jacobians) with:

```octave
  c = cos(x(3));  s = sin(x(3));
  R = [c, -s; s, c];
  dR = [-s, -c; c, -s];         % derivative of R for the angle

  e = R' * (l - x(1:2)) - z;
  A = [-R', dR' * (l - x(1:2))];
  B = R';
```

Check the Jacobians before going on:

```bash
cd ~/Documents/MyJourneyToASLAMengineer/12_graph_slam/3_code/octave
octave --no-gui test_jacobian_pose_pose.m
octave --no-gui test_jacobian_pose_landmark.m
```

**Expect:** `appears to be correct`, three times for each file.

### Task 2: solve

File: [`3_code/octave/linearize_and_solve.m`](../3_code/octave/linearize_and_solve.m).

Replace **lines 73 to 74** (solve) with:

```octave
dx = -H \ b;
```

Replace **line 65** (pose to landmark) with:

```octave
    i = edge.fromIdx:edge.fromIdx+2;
    j = edge.toIdx:edge.toIdx+1;
    O = edge.information;
    H(i,i) += A' * O * A;
    H(i,j) += A' * O * B;
    H(j,i) += B' * O * A;
    H(j,j) += B' * O * B;
    b(i) += A' * O * e;
    b(j) += B' * O * e;
```

Replace **lines 41 to 43** (fix the first pose) with:

```octave
      % This fixes one node to remain at its current location
      H(i,i) += eye(3);
```

Replace **line 37** (pose to pose) with:

```octave
    i = edge.fromIdx:edge.fromIdx+2;
    j = edge.toIdx:edge.toIdx+2;
    O = edge.information;
    H(i,i) += A' * O * A;
    H(i,j) += A' * O * B;
    H(j,i) += B' * O * A;
    H(j,j) += B' * O * B;
    b(i) += A' * O * e;
    b(j) += B' * O * e;
```

File: [`3_code/octave/lsSLAM.m`](../3_code/octave/lsSLAM.m).

Replace **line 48** (stop when nothing moves) with:

```octave
  if (max(abs(dx)) < EPSILON)
    break;
  end
```

Replace **line 38** (move the poses) with:

```octave
  g.x += dx;
```

### Test

Choose the data at the top of `lsSLAM.m`: only one `load` line without `%`.

```bash
octave --no-gui lsSLAM.m
```

| Data | First error | Final error | Time |
|---|---|---|---|
| simulation-pose-landmark | 3030 | 474 | seconds |
| simulation-pose-pose | 138862234 | 8269 | about a minute |
| intel | 1795139 | 360 | about 2 minutes |
| dlr | 369655336 | 56860 | about 8 minutes |

These are exactly the numbers in the sheet.
