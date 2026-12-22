"""Check the 5-number model."""
import numpy as np

from my_robot.fusion import EKF, OMEGA, UKF, V, jacobian, move

STATE = np.array([1.0, 2.0, 0.5, 0.4, 0.3])


def test_jacobian():
    step = 1e-6
    numerical = np.array([(move(STATE + step * e, 0.02) - move(STATE - step * e, 0.02)) / (2 * step)
                          for e in np.eye(5)]).T
    assert np.allclose(jacobian(STATE, 0.02), numerical, atol=1e-6)


def test_good_sensor_wins():
    f = EKF()
    f.sigma = np.eye(5)
    f.correct(OMEGA, 1.0, 0.2 ** 2)   # wheels say 1.0, with a lot of noise
    f.correct(OMEGA, 0.5, 0.02 ** 2)  # IMU says 0.5, with little noise
    assert abs(f.mu[OMEGA] - 0.5) < 0.01


def test_ekf_and_ukf_agree():
    ekf, ukf = EKF(), UKF()
    for f in (ekf, ukf):
        for _ in range(100):
            f.predict(0.02)
            f.correct(V, 0.5, 0.05 ** 2)
            f.correct(OMEGA, 0.4, 0.02 ** 2)
    assert np.allclose(ekf.mu, ukf.mu, atol=1e-3)
