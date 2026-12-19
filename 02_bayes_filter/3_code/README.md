# 00 — First pass: Bayes filter, motion & sensor models (May 2026)

My first pass through lecture 3 of the course (Bayes filter, odometry motion model, beam-endpoint sensor model),
written with an "implementation first, skip the math" mindset. **Continued in [project 02](../4_project/project02.md)**, with ROS 2 and correct noise.

## Review notes (Dec 2026, when restarting with theory)

| Script | Status | Continued in |
|---|---|---|
| `1_*`, `2_*`, `3_observation_model_correction_step.py` | ✅ Correct discrete (grid) Bayes filter: prediction = motion-model convolution, correction = likelihood × belief, normalized | [step 02](../../02_bayes_filter/README.md) |
| `4_*`, `5_*` | ✅ Correct odometry motion model formulas. Samples **one** noisy trajectory; the true belief is the cloud of many samples (the "banana") | [step 02](../../02_bayes_filter/README.md) |
| `map.py`, `6_*` | ✅ Likelihood field / beam-endpoint model: the sensor model used later by MCL | [step 09](../../09_particle_filter/README.md) |
| `7_dead_reckoning_heuristic_belief.py` (was `7_full_Bayes_filter_kalman_filter.py`) | ❌ **Not a Kalman filter.** Uncertainty is hand-tuned (`sigma += 0.33`, `sigma *= 0.87 + 0.13*lik`), the sensor never corrects the *mean*, there's no Kalman gain and no x-y-θ covariance. It is dead reckoning with a drawn Gaussian. | Noise fixed in [project 02](../4_project/project02.md), real Kalman filter in [step 03](../../03_kalman_filter_ekf/README.md) |

Lesson learned: the math *is* the engineering. It tells you exactly how much to trust each source.

Run scripts from this folder: `cd 02_bayes_filter/3_code && python3 3_observation_model_correction_step.py`

---

## Original write-up


- [1_state_estimation_basics1.py](1_state_estimation_basics1.py)
  - Start with a uniform belief in a 1D world.
  - The world contains a set of 100 points with equal probability 1/100 for each point.
  - What does it mean? It means the robot does not know where it is yet.
  - Why? It considers every point to have equal chances of the robot being there.
  - Image:  ![alt text](assets/1_state_estimation_basics1.png)

- [1_state_estimation_basics2.py](1_state_estimation_basics2.py)
  - Somewhere around the 50.
  - So unlike the previous example, this code assumes the robot is around the mean but not completely certain about it. It forms a bell curve around the mean.
  - Why? You can never be so sure; actuator readings are never 100%. This is modeled by sigma.
  - Sigma signifies how far each reading is from the mean (50).
  - Image:  ![alt text](assets/1_state_estimation_basics2.png)

- [2_motion_model_prediction_step1.py](2_motion_model_prediction_step1.py)
  - Move the robot while reading motor encoders, for example.
  - When moving a robot forward, the location xt-1 increments to xt after command ut is sent.
  - During this change, there can be mistakes. These mistakes are modeled by the bell curve.
  - That is why, rather than being absolute about being at xt, sigma says it is around xt.

  ### Some Math
  - `bel(xt) = ∫ p(xt | ut, xt-1) * bel(xt-1) dxt-1`
     [motion model] [previous belief]

  - This is known as the motion model. It predicts where the robot should be after a command u is applied (from a remote or autonomous manager).
  - Also notice that the height of each curve reduces over time. This is because after each step, the robot becomes less sure of where it is.
  - By the math: since the total probability must be 1, as each step is taken the curve widens so the amplitude drops to compensate and make the sum 1.
  - Image: ![alt text](assets/2_motion_model_prediction_step1.png)

- [3_observation_model_correction_step.py](3_observation_model_correction_step.py)
  - Predict and then correct the prediction using sensor reading.
  - Why? As we take each new step, the robot becomes more uncertain and its belief widens. A correction brings back certainty.
  - Image: ![alt text](assets/3_observation_model_correction_step.png)

  Summary:
  - PREDICT step:
    - `bel_bar(xt) = ∫ p(xt | ut, xt-1) * bel(xt-1) dxt-1`
    - [what motion says] [what we knew before]
    - belief SPREADS (less certain)

  - CORRECT step:
    - `bel(xt) = η * p(zt | xt) * bel_bar(xt)`
       [what sensor says] [what motion gave us]
    - belief SHARPENS (more certain)

  - So the correction is literally just multiplying the two together:
    - prediction × sensor reading = corrected belief
    - (where we think we are) × (where we seem to be) = (best estimate of where we are)

  - Neither one alone is enough:
    - Prediction only → uncertainty grows forever
    - Sensor only → too noisy, no memory
    - Combined → best of both worlds ✓
  - η makes sure total probability is 1.
  - If the sensor reading is bad, the correction may be far from what is real.
  - Image: ![alt text](assets/3_observation_model_correction_step_broken_sensor.png)

- [4_odometry_motion_model2.py](4_odometry_motion_model2.py) && [4_odometry_motion_model2Animated.py](4_odometry_motion_model2Animated.py)

   - Before we begin with the odometry model, we need to find a way to represent the robot in 2D on a plane and the gaussian in 3D. 
   - Below shows that. The countours around the robot is also how gaussian is represented in 2D.

   - Image: ![alt text](assets/4_odometry_motion_model2.png)
     ![alt text](assets/robot_gaussian_belief.gif)
     <small>*remember this is just like the [1_state_estimation_basics2.py](1_state_estimation_basics2.py) above but in 2D*<small>

- [5_odometry_motion_model_prediction_step_only.py](5_odometry_motion_model_prediction_step2D.py)

  - This script continues the prediction step in 2D using the odometry motion model.
  - It is similar to [2_motion_model_prediction_step1.py](2_motion_model_prediction_step1.py), but now the pose is (x, y, θ) instead of a single x position.
  - The relative motion command is computed as `u = (δ_rot1, δ_trans, δ_rot2)` from odometry readings.
  - These components are derived by comparing the previous pose `(x̄, ȳ, θ̄)` with the current odometry pose:
    - `δ_rot1` = initial rotation to point toward the next position
    - `δ_trans` = translation distance traveled
    - `δ_rot2` = final rotation to the new heading
  - The probabilistic motion model `p(x' | u, x)` adds Gaussian noise to each component using their variances.
  - The noisy motion is applied to the previous pose `(x, y, θ)` with trigonometry to compute the new pose.
  - Repeating this sampling generates a distribution over the next pose and captures motion uncertainty.
  - ![alt text](<assets/Screenshot 2026-05-21 122853.png>)
  - Result: ![alt text](assets/robot_odometry_prediction_step.gif)

  - As the robot moves, the Gaussian belief spreads and the curve amplitude decreases.
  - This is the same uncertainty effect seen earlier in 1D, and it is what the later correction step is designed to fix.

  ### If you want more math
  **Complete odometry motion model in simple coding-style form:**

  1. Compute the relative motion command from the previous pose `(x, y, θ)` and the new odometry pose `(x', y', θ')`:
     - `delta_trans = sqrt((x' - x)**2 + (y' - y)**2)`
     - `delta_rot1 = atan2(y' - y, x' - x) - theta`
     - `delta_rot2 = theta' - theta - delta_rot1`

  2. Add Gaussian noise to each component:
     - `noisy_rot1 = delta_rot1 + random.normal(0, sigma_rot1)`
     - `noisy_trans = delta_trans + random.normal(0, sigma_trans)`
     - `noisy_rot2 = delta_rot2 + random.normal(0, sigma_rot2)`

  3. Apply the noisy motion to update the pose:
     - `new_x = x + noisy_trans * cos(theta + noisy_rot1)`
     - `new_y = y + noisy_trans * sin(theta + noisy_rot1)`
     - `new_theta = theta + noisy_rot1 + noisy_rot2`

  4. Increase the uncertainty by expanding `sigma_x` and `sigma_y` slightly. This makes the Gaussian wider and lower after normalization.

  This is the full prediction step used in the animation.

   ### Moving on to the sensor model. 
   ![alt text](assets/ma.png)

    ### Sensor Model

    The prediction step becomes more and more uncertain as the robot gets more commands. So the sensor model comes in to apply a correction to the prediction using sensor readings.  

    There are various types of sensor models seen in this course:

 - **Beam-Endpoint Sensor Model**  
    Used with LiDAR sensors. It only considers the endpoints where the laser beams hit obstacles. When used on a map, it creates a likelihood map (see image below) — bright areas around walls show how likely the current scan is from a certain position.  
    *Using this model on a map results in a likelihood map (see below) where each endpoint has a Gaussian around it.*

 - **Ray-Cast Sensor Model**  
   More accurate but slower. It simulates each laser beam until it hits the first obstacle. (I still need to understand this one better.)

 - **Landmark Model**  
  Used when the robot sees unique, recognizable features (landmarks). It helps the robot know “I’ve seen this before” and strongly corrects its position.

  Now if we want to demonstrate the Bayes Filter for the robot we need to:
 - Get the robot’s position from the motion model
 - Get the position from the sensor too, then use it to correct the robot’s position

  But to do this, the sensor model has to know (or guess) what position the robot is in when it is taking the reading. This is called **localization**.

  To do this, we have two main possibilities:
 - **Landmark Model** — This can determine the robot’s position after recognizing a Landmark.
 - **Beam-Endpoint Model** — Compares the current laser scan with the expected scan at different possible positions using the likelihood map.

 *I will focus on the Beam Endpoint.* 

- [map.py](map.py)[[6_sensor_model1demo_beamendpoint_and_likelihood](6_sensor_model1demo_beamendpoint_and_likelihood.py)]
  We first begin by creating a map containing walls and obstacles (inner walls)

   ![alt text](assets/ma.png)

- [6_liklihood.py](6_liklihood.py)
  Then we represent the likelihood map for every obstacle on the map. The Blur around the obstacles is due to guassian being applied to each endpoint. we can never be absolute.

    ![alt text](assets/Guassian_likelihood.png)

   Let us have it animated to see how the beams interract with the walls. 
   ![alt text](assets/laser_scan_animation.gif)

- [6_likelihood_animated](6_likelihood_animated.py)
  If the robot was at a single point, this is truly what it will see (live guassians)
   
   ![alt text](assets/active_laser_gaussians.gif)

- [7_dead_reckoning_heuristic_belief](7_dead_reckoning_heuristic_belief.py) *(originally named "full Kalman filter", see review notes)*
   Now We combine them together to form the baye's filter (kalman filter basic). As you may also notice, the correction keeps the guassian estimate of the position from spreading. 
   ![alt text](assets/full_bayes_filter_final.gif)

