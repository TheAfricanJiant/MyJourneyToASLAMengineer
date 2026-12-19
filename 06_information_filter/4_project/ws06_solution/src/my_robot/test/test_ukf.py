"""Check the unscented transform by hand, and the UKF against the EKF."""
import numpy as np

from my_robot.ekf import EKF
from my_robot.ukf import UKF
from my_robot.unscented import mean_with_angle, sigma_points


def test_1d_by_hand():
    points, w = sigma_points(np.array([2.0]), np.array([[4.0]]), lam=2.0)
    assert np.allclose(points.ravel(), [2, 2 + np.sqrt(12), 2 - np.sqrt(12)])
    assert np.allclose(w, [2 / 3, 1 / 6, 1 / 6])
    squared = points.ravel() ** 2
    assert np.isclose(w @ squared, 2 ** 2 + 4)  # mean of x^2 is mu^2 + sigma^2


def test_points_give_the_gaussian_back():
    mu, sigma = np.array([1.0, 2.0]), np.array([[0.5, 0.2], [0.2, 0.3]])
    points, w = sigma_points(mu, sigma)
    assert np.allclose(w @ points, mu)
    assert np.allclose((points - mu).T @ (w[:, None] * (points - mu)), sigma)


def test_angles_around_180_degrees():
    points = np.radians([[170.0], [-170.0]])
    assert np.isclose(abs(mean_with_angle(points, np.array([0.5, 0.5]), angle=0)[0]), np.pi)


def test_ukf_and_ekf_agree_when_little_is_uncertain():
    ekf, ukf = EKF(), UKF()
    for f in (ekf, ukf):
        for _ in range(5):
            f.predict((0.02, 0.1, 0.02))
            f.correct(np.array([3.0, 0.4]), (3.0, 1.2))
    assert np.allclose(ekf.mu, ukf.mu, atol=0.005)
