"""The EIF is the EKF in other clothes, so both must give the same answer."""
import numpy as np

from my_robot.eif import EIF
from my_robot.ekf import EKF


def test_small_example_by_hand():
    f = EIF()
    f.omega, f.xi = np.array([[0.5, 0], [0, 2.0]]), np.array([0.5, 4.0])
    assert np.allclose(f.mu, [1, 2])
    assert np.allclose(f.sigma, [[2, 0], [0, 0.5]])


def test_same_as_ekf():
    ekf, eif = EKF(), EIF()
    for f in (ekf, eif):
        for _ in range(10):
            f.predict((0.05, 0.1, 0.05))
            f.correct(np.array([3.0, 0.4]), (3.0, 1.2))
    assert np.allclose(ekf.mu, eif.mu, atol=1e-6)
    assert np.allclose(ekf.sigma, eif.sigma, atol=1e-6)
