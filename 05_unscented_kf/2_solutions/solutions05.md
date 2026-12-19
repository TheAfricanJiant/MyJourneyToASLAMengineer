# Solutions 05 · Unscented Kalman filter

Questions and reference solutions for step 05. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [Sigma points](#sigma-points-and-weights) · [Angles](#averaging-angles)

**Code:** [Sheet 5](#sheet-5-the-unscented-transform) · [Sheet 6](#sheet-6-ukf-slam)

## Sigma points and weights

**Question:** Compute the sigma points and weights for a 1D Gaussian, and push them through y = x².

**Answer:** Three points give the exact mean, 8. The EKF says 4.

![Handwritten sigma points example](s05_q1_sigma_points.png)

## Averaging angles

**Question:** Why do angles need `atan2` to be averaged?

![Handwritten angle average](s05_q2_angles.png)

## Sheet 5: the unscented transform

**Start at the bottom of each file, in the order below.** Then the line numbers stay right while you paste.

### Compute the sigma points

File: [`3_code/unscented_transform/octave/compute_sigma_points.m`](../3_code/unscented_transform/octave/compute_sigma_points.m).

Replace **line 16** (the weights) with:

```octave
w_m = [lambda / (n + lambda), repmat(1 / (2 * (n + lambda)), 1, 2*n)];
w_c = w_m;
w_c(1) = w_m(1) + (1 - alpha^2 + beta);
```

Replace **line 13** (the points) with:

```octave
% The mean, then one step out in every direction, on both sides
spread = sqrtm((n + lambda) * sigma);
center = repmat(mu, 1, n);
sigma_points = [mu, center + spread, center - spread];
```

### Recover the Gaussian

File: [`3_code/unscented_transform/octave/recover_gaussian.m`](../3_code/unscented_transform/octave/recover_gaussian.m).

Replace **line 13** (covariance) with:

```octave
difference = sigma_points - repmat(mu, 1, size(sigma_points, 2));
sigma = (repmat(w_c, size(difference, 1), 1) .* difference) * difference';
```

Replace **line 10** (mean) with:

```octave
mu = sigma_points * w_m';  % weighted mean
```

### Test sheet 5

```bash
cd ~/Documents/MyJourneyToASLAMengineer/05_unscented_kf/3_code/unscented_transform/octave
octave --no-gui --eval "main; disp(mu_trans')"
```

Choose a function in `transform.m` by moving the `%{` and `%}` lines. The picture is `3_code/unscented_transform/plots/unscented.png`.

| Function | Expect (mean) |
|---|---|
| 1. Move by (1, 2) | 2, 4 |
| 2. To range and angle | 2.2586, 1.1067 |
| 3. cos and sin | 0.3357, -0.6726 |

![The unscented transform with function 2](unscented_function2.png)

Red is before, blue is after. `main.m` uses the weights `w_m` for the covariance too, instead of `w_c`. The expected numbers are means, so this doesn't change them.

## Sheet 6: UKF SLAM

### Prediction

File: [`3_code/ukf_slam/octave/prediction_step.m`](../3_code/ukf_slam/octave/prediction_step.m).

Replace **line 46** (motion noise) with:

```octave
sigma = sigma + R;
```

Replace **line 35** (covariance) with:

```octave
difference = sigma_points - repmat(mu, 1, 2*n+1);
difference(3,:) = normalize_angle(difference(3,:));
sigma = (repmat(wc, n, 1) .* difference) * difference';
```

Replace **lines 30 to 32** (mean) with:

```octave
mu = sigma_points * wm';
mu(3) = atan2(sin(sigma_points(3,:)) * wm', cos(sigma_points(3,:)) * wm');
```

Replace **lines 21 to 23** (move the points) with:

```octave
% Move every sigma point with the motion command
direction = sigma_points(3,:) + u.r1;
sigma_points(1,:) = sigma_points(1,:) + u.t * cos(direction);
sigma_points(2,:) = sigma_points(2,:) + u.t * sin(direction);
sigma_points(3,:) = normalize_angle(sigma_points(3,:) + u.r1 + u.r2);
```

### Correction

File: [`3_code/ukf_slam/octave/correction_step.m`](../3_code/ukf_slam/octave/correction_step.m).

Replace **line 84** (angle) with:

```octave
	mu(3) = normalize_angle(mu(3));
```

Replace **lines 81 to 82** (new mean and covariance) with:

```octave
	surprise = z_actual - zm;
	surprise(2) = normalize_angle(surprise(2));
	mu = mu + K * surprise;          % line 12
	sigma = sigma - K * S * K';      % line 13
```

Replace **line 75** (Kalman gain) with:

```octave
	K = sigma_x_z / S;  % Kalman gain (line 11)
```

Replace **lines 69 to 72** (state and measurement together) with:

```octave
	% How state and measurement change together (line 10)
	ds = sigma_points - repmat(mu, 1, num_sig);
	ds(3,:) = normalize_angle(ds(3,:));
	sigma_x_z = (repmat(wc, n, 1) .* ds) * dz';
```

Replace **lines 65 to 66** (S) with:

```octave
	% How uncertain the expected measurement is (line 9)
	dz = z_points - repmat(zm, 1, num_sig);
	dz(2,:) = normalize_angle(dz(2,:));
	S = (repmat(wc, 2, 1) .* dz) * dz' + Q;
```

Replace **lines 58 to 62** (their mean) with:

```octave
	% Their weighted mean (line 8). Angles are averaged with atan2
	zm = [z_points(1,:) * wm';
	      atan2(sin(z_points(2,:)) * wm', cos(z_points(2,:)) * wm')];
```

Replace **lines 50 to 51** (expected measurement of every point) with:

```octave
	% What every sigma point expects to measure (line 7)
	dx = landmarkXs - sigma_points(1,:);
	dy = landmarkYs - sigma_points(2,:);
	z_points = [sqrt(dx.^2 + dy.^2); normalize_angle(atan2(dy, dx) - sigma_points(3,:))];
```

There is no Jacobian anywhere. `sigma_x_z` does the job of `sigma * H'` in the EKF.

### Test sheet 6

Set `showGui = false;` on line 38 of `ukf_slam.m` to save pictures instead of opening a window.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/05_unscented_kf/3_code/ukf_slam/octave
octave --no-gui ukf_slam.m
```

| Robot at the end | x | y | θ |
|---|---|---|---|
| **Expect** (UKF) | 4.8967 | 4.6551 | 1.5845 |
| EKF from sheet 4 | 5.0224 | 4.6190 | 1.5421 |

![UKF SLAM at step 330](ukf_330.png)
