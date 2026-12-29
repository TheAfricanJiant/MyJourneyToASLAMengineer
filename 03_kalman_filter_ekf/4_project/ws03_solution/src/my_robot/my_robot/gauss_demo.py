"""Watch my gaussians.py and kalman_filter.py work. No Gazebo.

    ros2 run my_robot gauss_demo multiply      two bell curves -> the correct step
    ros2 run my_robot gauss_demo transform     a Gaussian through a matrix -> the predict step
    ros2 run my_robot gauss_demo condition     knowing one thing moves the other
    ros2 run my_robot gauss_demo straight      my Kalman filter, robot drives straight
    ros2 run my_robot gauss_demo turn          the same filter, robot drives a circle: it breaks
"""
import sys

import numpy as np

import my_robot.gauss_plots as gauss_plots
from my_robot.motion_model import sample_motion

EVERY = 10                              # the position sensor answers every 10 steps
Q = np.diag([0.3, 0.3]) ** 2            # it is 30 cm good
R = np.diag([0.03, 0.03, 0.02]) ** 2    # how much one step can go wrong
C = np.array([[1, 0, 0], [0, 1, 0]])    # it measures x and y: linear
A = np.eye(3)
B = np.array([[0, 1, 0],                # motion (r1, t, r2): drive t along x ...
              [0, 0, 0],                # ... never along y ...
              [1, 0, 1]])               # ... and turn r1 + r2. Only true while heading = 0!


def drive(motion, steps, seed=3):
    """True poses, and a noisy position measurement at every step."""
    rng = np.random.default_rng(seed)
    truth = [np.zeros(3)]
    for _ in range(steps):
        truth.append(sample_motion(truth[-1], motion, rng))
    truth = np.array(truth)
    return truth, truth[:, :2] + rng.normal(0, 0.3, (len(truth), 2))


def run(make, motion, truth, sensor):
    f, log = make(), []
    for k in range(len(truth)):
        if k:
            f.predict(np.array(motion))
        if k % EVERY == 0:
            f.correct(sensor[k])
        log.append((f.mu.copy(), f.sigma.copy()))
    return log


def kalman(turn):
    from my_robot.kalman_filter import KalmanFilter
    motion = (0.03, 0.1, 0.03) if turn else (0.0, 0.1, 0.0)
    truth, sensor = drive(motion, 140 if turn else 80)
    start = dict(mu=[0, 0, 0], sigma=np.diag([0.01, 0.01, 0.01]))
    filters = {'my Kalman filter': ('tab:red', run(lambda: KalmanFilter(A, B, C, R, Q, **start), motion, truth, sensor))}
    try:
        from my_robot.models import g, jacobian_G
    except ImportError:
        print('Write models.py (step 4) and run this again: then you also see the EKF.')
    else:
        class ExtendedKF(KalmanFilter):
            """The EKF: the same filter. Only predict changes: A x + B u -> g(x, u), and A -> G."""

            def predict(self, u):
                G = jacobian_G(self.mu, u)
                self.mu = g(self.mu, u)
                self.sigma = G @ self.sigma @ G.T + self.R

        filters['EKF (g and G instead)'] = ('tab:blue', run(lambda: ExtendedKF(A, B, C, R, Q, **start),
                                                            motion, truth, sensor))
    return gauss_plots.make_kalman(filters, truth, sensor, EVERY)


def make(name):
    if name in ('multiply', 'transform', 'condition'):
        import my_robot.gaussians as gaussians
        return getattr(gauss_plots, 'make_' + name)(getattr(gaussians, name))
    return kalman(turn=name == 'turn')


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else 'multiply'
    if name not in ('multiply', 'transform', 'condition', 'straight', 'turn'):
        sys.exit(__doc__)
    gauss_plots.play(make(name), name)


if __name__ == '__main__':
    main()
