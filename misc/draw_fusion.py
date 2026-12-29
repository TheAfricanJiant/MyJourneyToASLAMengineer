"""Step 07 explainer: wheels and IMU both measure the turn rate. Who does the filter believe?

One 90 degree turn on slipping wheels. The real EKF of fusion.py gets both sensors, with
the variances of noisy_sensors.py. The IMU's variance is 100 times smaller, so its
Kalman gain is much bigger: the filter follows the IMU and the slip barely matters.

    python3 misc/draw_fusion.py

Writes 07_.../4_project/images/fusion.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('07_ros2_my_filter_vs_robot_localization')
from my_robot.fusion import EKF, OMEGA, THETA, V  # noqa: E402
from my_robot.noisy_sensors import SIGMA_GYRO, SIGMA_TURN, SIGMA_V  # noqa: E402

OUT = os.path.join(explain.REPO, '07_ros2_my_filter_vs_robot_localization', '4_project', 'images',
                   'fusion.gif')
DT, END, SLIP = 0.05, 7.0, 0.1   # 20 readings a second, 7 s, wheels report 10% more turning


def true_turn_rate(t):
    return 0.5 if 1.0 < t < 1.0 + np.pi else 0.0  # 0.5 rad/s for pi s: 90 degrees


def main():
    rng = np.random.default_rng(3)
    ekf = EKF()
    times = np.arange(DT, END, DT)
    rows = []  # time, truth, wheels, imu, fused rate, true heading, wheel heading, fused heading
    heading = wheel_heading = 0.0
    for t in times:
        omega = true_turn_rate(t)
        wheels = omega * (1 + SLIP) + rng.normal(0, SIGMA_TURN)
        imu = omega + rng.normal(0, SIGMA_GYRO)
        ekf.predict(DT)
        ekf.correct(V, 0.5 + rng.normal(0, SIGMA_V), SIGMA_V ** 2)
        ekf.correct(OMEGA, wheels, SIGMA_TURN ** 2)
        ekf.correct(OMEGA, imu, SIGMA_GYRO ** 2)
        heading += omega * DT
        wheel_heading += wheels * DT
        rows.append((t, omega, wheels, imu, ekf.mu[OMEGA], heading, wheel_heading, ekf.mu[THETA]))
    rows = np.array(rows)
    k_wheels = SIGMA_GYRO ** 2 / (SIGMA_GYRO ** 2 + SIGMA_TURN ** 2)  # share of each, if both alone

    fig = Figure(figsize=(11, 5), dpi=100)
    gif = explain.Gif(fig, fps=12)
    rate = fig.add_axes([0.07, 0.56, 0.55, 0.36])
    angle = fig.add_axes([0.07, 0.1, 0.55, 0.36])
    words = fig.add_axes([0.66, 0.05, 0.33, 0.9])
    for n in list(range(2, len(rows), 2)) + [len(rows) - 1] * 12:
        r = rows[:n]
        rate.clear()
        rate.plot(r[:, 0], r[:, 2], '.', color='tab:red', markersize=4, label='wheels (slip + noise)')
        rate.plot(r[:, 0], r[:, 3], '.', color='tab:purple', markersize=4, label='IMU')
        rate.plot(r[:, 0], r[:, 1], color='0.6', linewidth=4, label='truth')
        rate.plot(r[:, 0], r[:, 4], color='tab:blue', linewidth=2, label='my EKF')
        rate.set(xlim=(0, END), ylim=(-0.6, 1.2), ylabel='turn rate ω [rad/s]', xticklabels=[])
        rate.legend(loc='upper right', fontsize=7, ncol=2)
        rate.grid(alpha=0.3)
        angle.clear()
        angle.plot(r[:, 0], np.degrees(r[:, 5]), color='0.6', linewidth=4, label='truth')
        angle.plot(r[:, 0], np.degrees(r[:, 6]), color='tab:red', label='wheels only')
        angle.plot(r[:, 0], np.degrees(r[:, 7]), color='tab:blue', linewidth=2, label='my EKF')
        angle.set(xlim=(0, END), ylim=(-10, 120), xlabel='time [s]', ylabel='heading θ [deg]')
        angle.legend(loc='upper left', fontsize=7)
        angle.grid(alpha=0.3)
        angle.set_title(f'heading error: wheels only {np.degrees(r[-1, 6] - r[-1, 5]):+.1f}°, '
                        f'my EKF {np.degrees(r[-1, 7] - r[-1, 5]):+.1f}°', fontsize=10, loc='left')
        words.clear()
        words.axis('off')
        lines = [
            ('fusion.py, every message:', 11, 'bold', 'black'),
            ('correct(OMEGA, wheels, 0.2²)', 9.5, 'normal', 'mono'),
            ('correct(OMEGA, imu,    0.02²)', 9.5, 'normal', 'mono'),
            ('', 6, 'normal', 'black'),
            ('K = sigma / (sigma + variance)', 9.5, 'normal', 'mono'),
            ('Small variance, big K: believe it.', 10, 'normal', 'black'),
            ('', 6, 'normal', 'black'),
            ('The IMU variance is 100x smaller,', 10, 'normal', 'tab:purple'),
            (f'so the wheels get only {100 * k_wheels:.0f}% of the say', 10, 'normal', 'tab:purple'),
            ('about the turn rate.', 10, 'normal', 'tab:purple'),
            ('', 6, 'normal', 'black'),
            ('The wheels still give the speed v:', 10, 'normal', 'tab:red'),
            ('the IMU cannot measure it.', 10, 'normal', 'tab:red'),
            ('', 6, 'normal', 'black'),
            ('Same idea as robot_localization:', 10, 'bold', 'tab:blue'),
            ('each sensor fills in what it', 10, 'bold', 'tab:blue'),
            ('measures best.', 10, 'bold', 'tab:blue'),
        ]
        y = 0.97
        for text, size, weight, color in lines:
            words.text(0, y, text, fontsize=size, weight=weight, va='top',
                       family='monospace' if color == 'mono' else None,
                       color='black' if color == 'mono' else color)
            y -= 0.058 if text else 0.025
        gif.add()
    gif.save(OUT)


if __name__ == '__main__':
    main()
