"""Check kalman_filter.py: in the simple cases it is exactly gaussians.py."""
import numpy as np

from my_robot.gaussians import multiply, transform
from my_robot.kalman_filter import KalmanFilter


def test_kalman_correct_in_1d_is_multiply():
    kf = KalmanFilter([[1]], [[1]], [[1]], [[0]], [[1.0]], mu=[0.0], sigma=[[4.0]])
    kf.correct(np.array([3.0]))
    assert np.allclose((kf.mu[0], kf.sigma[0, 0]), multiply(0.0, 4.0, 3.0, 1.0))


def test_kalman_predict_is_transform():
    A, B, R = np.array([[1.0, 1.0], [0.0, 1.0]]), np.eye(2), 0.1 * np.eye(2)
    kf = KalmanFilter(A, B, np.eye(2), R, np.eye(2), mu=[1.0, 2.0], sigma=np.eye(2))
    kf.predict(np.array([0.5, 0.0]))
    mu, sigma = transform([1.0, 2.0], np.eye(2), A, b=np.array([0.5, 0.0]), R=R)
    assert np.allclose(kf.mu, mu) and np.allclose(kf.sigma, sigma)


def test_kalman_follows_a_straight_drive():
    rng = np.random.default_rng(1)
    kf = KalmanFilter(np.eye(2), np.eye(2), np.eye(2), 0.01 * np.eye(2), 0.25 * np.eye(2),
                      mu=[0, 0], sigma=np.eye(2))
    truth = np.zeros(2)
    for _ in range(200):
        truth = truth + [0.1, 0.0] + rng.normal(0, 0.1, 2)
        kf.predict(np.array([0.1, 0.0]))
        kf.correct(truth + rng.normal(0, 0.5, 2))
    assert np.hypot(*(kf.mu - truth)) < 0.5
