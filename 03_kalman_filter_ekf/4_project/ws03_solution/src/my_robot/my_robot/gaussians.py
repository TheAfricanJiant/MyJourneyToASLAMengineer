"""The three things a Kalman filter does with Gaussians. Murphy, sections 2.10 and 2.13.

A Gaussian is only a mean (where) and a variance or covariance (how unsure).
Everything below works on those numbers. No ROS, no drawing.
"""
import numpy as np


def multiply(mu1, var1, mu2, var2):
    """Two 1D bell curves about the same thing, for example "my belief" and "my sensor".
    Their product is again a bell curve: narrower than both, its mean in between.

    Murphy eqs 108-110 (Bayes rule for a 1D Gaussian). Lecture 4, slide 16: the correction.
    """
    var = 1 / (1 / var1 + 1 / var2)          # certainties (1 / variance) add up
    mu = var * (mu1 / var1 + mu2 / var2)     # each mean counts as much as it is certain
    return mu, var


def transform(mu, sigma, A, b=0, R=0):
    """Push a Gaussian through y = A x + b, then add noise with covariance R.
    The result is again a Gaussian: mean A mu + b, covariance A sigma A^T + R.

    Murphy eq 105. Lecture 4, slide 15, lines 2 and 3: the prediction.
    """
    mu, sigma, A = np.asarray(mu, float), np.asarray(sigma, float), np.asarray(A, float)
    return A @ mu + b, A @ sigma @ A.T + R


def condition(mu, sigma, x2):
    """A 2D Gaussian over (x1, x2). I now know x2 exactly. What do I know about x1?
    Returns the mean and variance of x1.

    Murphy eqs 68-69. If x1 and x2 are linked (sigma[0, 1] is not 0), knowing x2 also moves x1:
    this is why one pillar measurement in EKF SLAM also fixes the robot and the other pillars.
    """
    mu1 = mu[0] + sigma[0, 1] / sigma[1, 1] * (x2 - mu[1])
    var1 = sigma[0, 0] - sigma[0, 1] ** 2 / sigma[1, 1]
    return mu1, var1
