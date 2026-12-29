"""Check gaussians.py against brute force: many samples, or a fine grid."""
import numpy as np

from my_robot.gaussians import condition, multiply, transform

GRID = np.linspace(-20, 20, 200001)


def bell(x, mu, var):
    return np.exp(-0.5 * (x - mu) ** 2 / var)


def mean_and_var(weights):
    weights = weights / weights.sum()
    mu = (weights * GRID).sum()
    return mu, (weights * (GRID - mu) ** 2).sum()


def test_multiply_is_the_product_of_the_two_curves():
    mu, var = multiply(1.0, 4.0, 3.0, 1.0)
    assert np.allclose((mu, var), mean_and_var(bell(GRID, 1, 4) * bell(GRID, 3, 1)), atol=1e-6)


def test_multiply_is_narrower_than_both():
    _, var = multiply(0.0, 2.0, 5.0, 3.0)
    assert var < 2.0 and var < 3.0


def test_transform_matches_samples():
    rng = np.random.default_rng(0)
    mu, sigma = np.array([1.0, 2.0]), np.array([[0.5, 0.2], [0.2, 0.3]])
    A, b, R = np.array([[1.0, 0.8], [0.0, 1.2]]), np.array([0.5, -1.0]), np.diag([0.1, 0.05])
    x = rng.multivariate_normal(mu, sigma, 400000)
    y = x @ A.T + b + rng.multivariate_normal([0, 0], R, len(x))
    new_mu, new_sigma = transform(mu, sigma, A, b, R)
    assert np.allclose(new_mu, y.mean(0), atol=0.01)
    assert np.allclose(new_sigma, np.cov(y.T), atol=0.01)


def test_condition_matches_a_slice_of_the_2d_bell():
    mu, sigma, x2 = np.array([1.0, -1.0]), np.array([[2.0, 1.2], [1.2, 1.0]]), 0.5
    d = np.array([GRID - mu[0], np.full_like(GRID, x2 - mu[1])])
    slice_ = np.exp(-0.5 * np.sum(d * np.linalg.solve(sigma, d), axis=0))  # the 2D bell along x2 = 0.5
    assert np.allclose(condition(mu, sigma, x2), mean_and_var(slice_), atol=1e-6)


def test_condition_without_a_link_changes_nothing():
    assert np.allclose(condition([3.0, 0.0], np.diag([2.0, 1.0]), 5.0), (3.0, 2.0))
