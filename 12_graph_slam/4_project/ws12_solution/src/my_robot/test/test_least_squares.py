import numpy as np

from my_robot.least_squares import gauss_newton
from my_robot.wheels import calibration_error, motion, path

REAL = np.array([0.05, 0.051, 0.28])


def test_square_root_of_ten():
    """The example that I did by hand: z = x^2 = 10, start at 3."""
    x, history = gauss_newton(lambda x: (np.array([x[0] ** 2 - 10]), np.array([[2 * x[0]]])), [3.0])
    assert np.isclose(x[0], np.sqrt(10)) and len(history) <= 5
    x, _ = gauss_newton(lambda x: (np.array([x[0] ** 2 - 10]), np.array([[2 * x[0]]])), [-3.0])
    assert np.isclose(x[0], -np.sqrt(10))  # the nearest valley


def test_jacobian_of_the_wheels():
    turned = np.random.default_rng(0).normal(1, 1, (4, 2))
    f = lambda x: calibration_error(x, turned, np.zeros((4, 2)))
    J = f(REAL)[1]
    for i in range(3):
        d = np.eye(3)[i] * 1e-6
        assert np.allclose(J[:, i], (f(REAL + d)[0] - f(REAL - d)[0]) / 2e-6, rtol=1e-5, atol=1e-4)


def test_finds_the_real_wheels():
    rng = np.random.default_rng(1)
    turned = rng.normal(2, 1, (300, 2))
    noisy = motion(REAL, turned) + rng.normal(0, 0.005, (300, 2))
    x, _ = gauss_newton(lambda x: calibration_error(x, turned, noisy), [0.06, 0.04, 0.35])
    assert np.allclose(x, REAL, atol=0.001)


def test_circle():
    """Turning 360 degrees in small arcs ends where it started."""
    turned = np.tile([1.0, 2.0], (1000, 1)) * 2 * np.pi * 0.3 / (0.05 * 1000)
    assert np.allclose(path([0.05, 0.05, 0.3], turned)[-1], 0, atol=1e-3)
