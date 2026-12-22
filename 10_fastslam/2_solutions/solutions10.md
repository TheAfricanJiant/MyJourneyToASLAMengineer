# Solutions 10 · FastSLAM

Questions and reference solutions for step 10. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [Independent landmarks](#why-are-the-landmarks-independent) · [The weight](#the-weight-of-one-particle)

**Code (sheet 8):** [Correction](#correction-step) · [Test](#test)

## Why are the landmarks independent?

![Handwritten explanation of the independence](s10_q1_independent.png)

## The weight of one particle

![Handwritten weight calculation](s10_q2_weight.png)

## Sheet 8: the code

**Start at the bottom of each file, in the order below.** Then the line numbers stay right while you paste.

### Correction step

File: [`3_code/octave/correction_step.m`](../3_code/octave/correction_step.m).

Replace **lines 57 to 58** (weight) with:

```octave
      % how well does this measurement fit the map of this particle?
      particles(i).weight *= exp(-0.5 * dz' / S * dz) / sqrt(det(2 * pi * S));
```

Replace **line 55** (new landmark) with:

```octave
      particles(i).landmarks(l).mu += K * dz;
      particles(i).landmarks(l).sigma = (eye(2) - K * H) * sigma;
```

Replace **line 53** (the difference) with:

```octave
      dz = [z(j).range; z(j).bearing] - expectedZ;
      dz(2) = normalize_angle(dz(2));
```

Replace **line 51** (Kalman gain) with:

```octave
      K = sigma * H' / S;
```

Replace **line 49** (S) with:

```octave
      sigma = particles(i).landmarks(l).sigma;
      S = H * sigma * H' + Q;
```

Replace **line 39** (first time: uncertainty) with:

```octave
      particles(i).landmarks(l).sigma = inv(H) * Q * inv(H)';
```

Replace **line 34** (first time: position) with:

```octave
      direction = robot(3) + z(j).bearing;
      particles(i).landmarks(l).mu = robot(1:2) + z(j).range * [cos(direction); sin(direction)];
```

Replace **line 16** (sensor noise) with:

```octave
Q = 0.1 * eye(2);
```

- It is the EKF of step 03, but for the landmark, not for the robot.
- The weight of a landmark that is new doesn't change: there is nothing to compare with.

### Test

```bash
cd ~/Documents/MyJourneyToASLAMengineer/10_fastslam/3_code/octave
octave --no-gui fastslam.m
```

To make it faster, put a `%` before `plot_state` on line 63, except for the last run.

**Expect** (it is random, so not exactly the same):

![FastSLAM at step 330](fastslam_330.png)

Black crosses are the true landmarks, blue is the map of the best particle. EKF SLAM in step 04 solved the same data.
