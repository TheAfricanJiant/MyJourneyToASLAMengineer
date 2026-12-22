# Solutions 09 · Particle filter

Questions and reference solutions for step 09. The handwritten-style pages were made with Claude.

[← Back to the checklist](../README.md)

**By hand:** [(a) PF or EKF](#exercise-a-particle-filter-or-ekf) · [(b) Low variance](#exercise-b-low-variance-resampling) · [Resample 5 particles](#resample-5-particles)

**Code (sheet 7, second part):** [Prediction](#prediction-step) · [Resampling](#resampling) · [Test](#test)

## Exercise (a): particle filter or EKF?

![Handwritten comparison of EKF and particle filter](s09_q1_pf_vs_ekf.png)

## Exercise (b): low variance resampling

**Question:** What are its advantages?

![Handwritten explanation with two roulette wheels](s09_q2_low_variance.png)

## Resample 5 particles

![Handwritten resampling of five particles](s09_q3_resample.png)

## Sheet 7: the code

**Start at the bottom of each file, in the order below.** Then the line numbers stay right while you paste.

### Prediction step

File: [`3_code/octave/prediction_step.m`](../3_code/octave/prediction_step.m).

Replace **line 22** (a noisy motion for every particle) with:

```octave
  r1 = normrnd(u.r1, r1Noise);
  trans = normrnd(u.t, transNoise);
  r2 = normrnd(u.r2, r2Noise);

  direction = particles(i).pose(3) + r1;
  particles(i).pose(1) += trans * cos(direction);
  particles(i).pose(2) += trans * sin(direction);
  particles(i).pose(3) = normalize_angle(direction + r2);
```

This is `motion_command` of sheet 1 again, but every particle gets its own random error.

### Resampling

File: [`3_code/octave/resample.m`](../3_code/octave/resample.m).

Replace **line 39** (equal steps) with:

```octave
  while (position > c(idx) && idx < numParticles)
    idx++;
  end
  newParticles(i) = particles(idx);
  newParticles(i).weight = 1 / numParticles;
  position += step;
```

Replace **line 35** (one random start) with:

```octave
% initialize the step and the current position on the roulette wheel
step = 1 / numParticles;
position = unifrnd(0, step);
idx = 1;
```

Replace **lines 31 to 33** (the wheel) with:

```octave
% the cumulative sum: where every slice of the wheel ends
c = cumsum(w);
```

### Test

Octave 8 has no `normrnd` and `unifrnd`, so there are two tiny files with these names in the folder.

```bash
cd ~/Documents/MyJourneyToASLAMengineer/09_particle_filter/3_code/octave
octave --no-gui motion.m
octave --no-gui --eval "resampling; print -dpng ../plots/resampling.png"
```

`motion.m` saves 330 pictures, so it takes a while. Use `for t = 1:50` on line 28 for a quick test.

**Expect** in `plots/resampling.png`: the red particles are everywhere, the blue ones only near (0, 0).

![Particles before and after resampling](resampling.png)
