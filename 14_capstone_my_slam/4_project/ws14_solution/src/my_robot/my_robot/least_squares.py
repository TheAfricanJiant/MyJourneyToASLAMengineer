"""Gauss-Newton: find the x with the smallest total error. Lecture 14. No ROS in here."""
import numpy as np


def gauss_newton(error_and_jacobian, x, iterations=20, small=1e-8):
    """error_and_jacobian(x) gives e (all errors) and J (how e changes when x changes).

    Errors must already be divided by their sigma: then an error of 1 is "normal", and Omega = 1.
    """
    x = np.array(x, float)
    history = []
    for _ in range(iterations):
        e, J = error_and_jacobian(x)
        history.append(e @ e)
        H = J.T @ J
        b = J.T @ e
        dx = np.linalg.solve(H, -b)
        x = x + dx
        if np.abs(dx).max() < small:
            break
    return x, history
