# Solutions 04 · EKF SLAM

Questions and reference solutions for step 04. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [State](#the-state-and-covariance) · [New landmark](#a-new-landmark) · [Correlation](#why-landmarks-become-correlated)

**Code (sheet 4):** [Prediction](#prediction-step) · [Correction](#correction-step) · [Test](#test)

## The state and covariance

**Question:** Draw the state vector and the covariance for 2 landmarks, with sizes.

![State vector and covariance blocks](s04_q1_state_and_covariance.png)

## A new landmark

**Question:** The robot sees a landmark for the first time. Where does it go on the map?

![Handwritten initialization of a landmark](s04_q2_new_landmark.png)

## Why landmarks become correlated

**Question:** Why do the landmarks depend on each other, and why is that useful?

![Handwritten explanation of correlation](s04_q3_correlation.png)

## Sheet 4: the code

**Start at the bottom of each file, in the order below.** Then the line numbers stay right while you paste.

### Prediction step

File: [`3_code/octave/prediction_step.m`](../3_code/octave/prediction_step.m).

Replace **line 26** (new covariance) with:

```octave
sigma = G * sigma * G' + R;
```

Replace **line 15** (full Jacobian) with:

```octave
% Full Jacobian: the landmarks do not move, so identity for them
G = eye(length(mu));
G(1:3,1:3) = Gx;
```

Replace **line 12** (3x3 Jacobian) with:

```octave
% 3x3 Jacobian of the motion (sheet 3, exercise 2a)
Gx = [1, 0, -u.t * sin(direction);
      0, 1,  u.t * cos(direction);
      0, 0,  1];
```

Replace **lines 8 to 9** (new mean) with:

```octave
% New mean: the motion command of sheet 1
direction = mu(3) + u.r1;
mu(1) = mu(1) + u.t * cos(direction);
mu(2) = mu(2) + u.t * sin(direction);
mu(3) = normalize_angle(mu(3) + u.r1 + u.r2);
```

- This is `motion_command` from sheet 1, plus the uncertainty.
- Save `direction` before changing θ, as in sheet 1.
- Only the robot moves, so only the top-left 3×3 block of `G` is special.

### Correction step

File: [`3_code/octave/correction_step.m`](../3_code/octave/correction_step.m).

Replace **lines 58 to 59** (new mean and covariance) with:

```octave
mu = mu + K * surprise;
mu(3) = normalize_angle(mu(3));
sigma = (eye(length(mu)) - K * H) * sigma;
```

Replace **lines 54 to 56** (the difference) with:

```octave
surprise = normalize_all_bearings(Z - expectedZ);
```

Replace **line 52** (Kalman gain) with:

```octave
K = sigma * H' / (H * sigma * H' + Q);
```

Replace **line 50** (sensor noise) with:

```octave
Q = 0.01 * eye(2*m);
```

Replace **line 44** (Jacobian) with:

```octave
	% Jacobian (sheet 3, exercise 2b): robot part, then the landmark part
	Hi = zeros(2, length(mu));
	Hi(:, 1:3) = [-dx/r, -dy/r, 0;
	              dy/q, -dx/q, -1];
	Hi(:, 2*landmarkId+2:2*landmarkId+3) = [dx/r, dy/r;
	                                        -dy/q, dx/q];
```

Replace **lines 41 to 42** (what I expect) with:

```octave
	% What I expect from my own map
	dx = mu(2*landmarkId+2) - mu(1);
	dy = mu(2*landmarkId+3) - mu(2);
	q = dx^2 + dy^2;
	r = sqrt(q);
	expectedZ(2*i-1:2*i) = [r; normalize_angle(atan2(dy, dx) - mu(3))];
```

Replace **line 39** (what the sensor says) with:

```octave
	% What the sensor says
	Z(2*i-1:2*i) = [z(i).range; z(i).bearing];
```

Replace **line 33** (new landmark) with:

```octave
		% First time: robot position + range in the direction theta + bearing
		mu(2*landmarkId+2) = mu(1) + z(i).range * cos(mu(3) + z(i).bearing);
		mu(2*landmarkId+3) = mu(2) + z(i).range * sin(mu(3) + z(i).bearing);
```

- `H` has two rows for every landmark that I see.
- Most of `H` is zero: a measurement only concerns the robot and one landmark.
- `A / B` in Octave means `A * inv(B)`, but it is more accurate.

### Test

```bash
cd ~/Documents/MyJourneyToASLAMengineer/04_ekf_slam/3_code/octave
octave --no-gui ekf_slam.m
```

It saves 330 pictures in `3_code/plots/`, so it takes a while. For a quick test, use `for t = 1:50` on line 53.

| | x | y | θ |
|---|---|---|---|
| **Expect** at the end (`mu_robot`) | 5.0224 | 4.6190 | 1.5421 |

![EKF SLAM at step 330](ekf_330.png)

Black crosses are the true landmarks, blue is my map, and red is the robot. The robot was never told where the landmarks are.
