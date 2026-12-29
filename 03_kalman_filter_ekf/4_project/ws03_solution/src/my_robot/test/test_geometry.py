"""The answers from sheet 1 must come out of the Python code too."""
import numpy as np
from my_robot.geometry import inverse, relative, t2v, v2t


def test_there_and_back():
    np.testing.assert_allclose(t2v(v2t([2, -1, 0.5])), [2, -1, 0.5])


def test_inverse():
    T = v2t([2, 1, 0.7])
    np.testing.assert_allclose(T @ inverse(T), np.eye(3), atol=1e-12)


def test_exercise_3b():
    np.testing.assert_allclose(relative([1, 1, np.pi / 2], [1, 3, np.pi]), [2, 0, np.pi / 2], atol=1e-12)


def test_exercise_3c():
    np.testing.assert_allclose(v2t([1, 1, np.pi / 2]) @ [2, 0, 1], [1, 3, 1], atol=1e-12)
