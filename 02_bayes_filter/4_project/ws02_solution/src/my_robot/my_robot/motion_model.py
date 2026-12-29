"""The odometry motion model (lecture 3, slides 18 and 19)."""
import numpy as np

from my_robot.geometry import normalize_angle, t2v, v2t

# How much noise, compared to the motion:
A_TURN_TURN = 0.1    # turning makes the turn uncertain
A_TURN_DRIVE = 0.3   # driving makes the turn uncertain [rad per m]
A_DRIVE_DRIVE = 0.2  # driving makes the distance uncertain
A_DRIVE_TURN = 0.1   # turning makes the distance uncertain [m per rad]


def get_motion(old, new):
    """Two odometry poses -> (turn, drive, turn). Slide 18. For forward driving."""
    dx, dy = new[0] - old[0], new[1] - old[1]
    t = np.hypot(dx, dy)
    r1 = normalize_angle(np.arctan2(dy, dx) - old[2]) if t > 0.01 else 0.0
    r2 = normalize_angle(new[2] - old[2] - r1)
    return r1, t, r2


def noise_sizes(r1, t, r2):
    """Sigma of each part. No motion gives no noise."""
    sigma_r1 = A_TURN_TURN * abs(r1) + A_TURN_DRIVE * t
    sigma_t = A_DRIVE_DRIVE * t + A_DRIVE_TURN * (abs(r1) + abs(r2))
    sigma_r2 = A_TURN_TURN * abs(r2) + A_TURN_DRIVE * t
    return sigma_r1, sigma_t, sigma_r2


def sample_motion(pose, motion, rng):
    """Move a pose by a motion with random noise added. Slide 19.
    rng.normal(loc, scale) is a NumPy random-number function that picks values from a bell curve (Gaussian / normal distribution) instead of returning exact numbers."""

    r1, t, r2 = rng.normal(motion, noise_sizes(*motion))
    return t2v(v2t(pose) @ v2t([0, 0, r1]) @ v2t([t, 0, 0]) @ v2t([0, 0, r2]))
