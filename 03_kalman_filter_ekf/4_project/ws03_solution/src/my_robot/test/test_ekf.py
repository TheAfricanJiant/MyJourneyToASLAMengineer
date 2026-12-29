"""Check the Jacobians with small numerical steps, and the filter with simple cases."""
import numpy as np

from my_robot.ekf import EKF
from my_robot.models import g, h, jacobian_G, jacobian_H, jacobian_V
from my_robot.motion_model import get_motion

POSE, MOTION, PILLAR = np.array([1.0, 2.0, 0.7]), np.array([0.3, 0.5, -0.2]), (4.0, 1.0)


def numerical(f, x, step=1e-6):
    """Move one input a tiny bit and see how much the output moves."""
    return np.array([(f(x + step * e) - f(x - step * e)) / (2 * step) for e in np.eye(len(x))]).T


def test_G():
    assert np.allclose(jacobian_G(POSE, MOTION), numerical(lambda p: g(p, MOTION), POSE), atol=1e-6)


def test_V():
    assert np.allclose(jacobian_V(POSE, MOTION), numerical(lambda u: g(POSE, u), MOTION), atol=1e-6)


def test_H():
    assert np.allclose(jacobian_H(POSE, PILLAR), numerical(lambda p: h(p, PILLAR), POSE), atol=1e-6)


def test_predict_grows_and_correct_shrinks():
    ekf = EKF()
    start = np.trace(ekf.sigma)
    for _ in range(20):
        ekf.predict((0, 0.1, 0))
    after_predict = np.trace(ekf.sigma)
    ekf.correct(h(ekf.mu, PILLAR), PILLAR)
    assert start < np.trace(ekf.sigma) < after_predict


def test_driving_backwards():
    assert np.allclose(get_motion([0, 0, 0], [-0.2, 0, 0]), [0, -0.2, 0], atol=1e-9)
