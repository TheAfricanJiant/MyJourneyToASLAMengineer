"""The Bayes filter: predict and correct (lecture 3, slide 10)."""
import numpy as np


def predict(belief, positions, moved, sigma):
    """Motion: shift the belief and make it wider."""
    new_belief = np.zeros(len(belief))
    for x_prev, p in zip(positions, belief):
        new_belief += p * np.exp(-0.5 * ((positions - (x_prev + moved)) / sigma) ** 2)
    return new_belief / new_belief.sum()


def correct(belief, likelihood):
    """Sensor: multiply by how well each position explains the reading."""
    new_belief = likelihood * belief
    return new_belief / new_belief.sum()
