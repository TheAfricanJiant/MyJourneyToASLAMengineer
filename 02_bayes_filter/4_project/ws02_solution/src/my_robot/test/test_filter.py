"""Check my filter with answers I worked out by hand."""
import numpy as np

from my_robot.bayes import correct, predict
from my_robot.motion_model import get_motion, noise_sizes


def test_sheet_2_painting_robot():
    # [blank, colored] after painting, with a 50/50 prior
    after_painting = np.array([0.05, 0.95])
    sensor_says_colored = np.array([0.2, 0.7])
    blank, _ = correct(after_painting, sensor_says_colored)
    assert np.isclose(blank, 0.0148, atol=1e-4)


def test_predict_moves_and_spreads():
    x = np.arange(0, 10, 0.05)
    belief = np.exp(-0.5 * ((x - 3) / 0.2) ** 2)
    belief /= belief.sum()
    new = predict(belief, x, moved=2.0, sigma=0.3)
    mean = (x * new).sum()
    assert np.isclose(new.sum(), 1)
    assert np.isclose(mean, 5, atol=1e-3)
    # Variances add up: 0.2^2 + 0.3^2
    assert np.isclose(((x - mean) ** 2 * new).sum(), 0.2 ** 2 + 0.3 ** 2, atol=1e-3)


def test_motion_from_two_poses():
    # Exercise 2 of sheet 1, backwards: turn 90, drive 2, turn 90 degrees
    assert np.allclose(get_motion([1, 2, 0], [1, 4, np.pi]), [np.pi / 2, 2, np.pi / 2])


def test_standing_still_gives_no_noise():
    assert noise_sizes(0, 0, 0) == (0, 0, 0)
