import numpy as np
import pytest

from my_robot.grid_map import GridMap, log_odds
from my_robot.house import AREA, WALLS, simulate_scan
from my_robot.particle_filter import ParticleFilter

ANGLES = np.radians(np.arange(-180, 180))


@pytest.fixture(scope='module')
def grid():
    """Perfect map of the house."""
    grid = GridMap(*AREA)
    for pose in [(x, y, 0.0) for x in (0, 2.6, 4, 5.6, 8) for y in (0, 2.5, 5)]:
        grid.update(np.array(pose), simulate_scan(pose, ANGLES), ANGLES)
    points = np.vstack([np.linspace(w[:2], w[2:], 300) for w in WALLS])
    grid.l[grid.mark(points)] = log_odds(0.99)
    return grid


def test_low_variance_resampling(grid):
    pf = ParticleFilter(grid, particles=5, seed=0)
    pf.poses = np.arange(5)[:, None] * np.ones(3)
    pf.resample(np.full(5, 0.2))
    assert (pf.poses[:, 0] == np.arange(5)).all()  # equal weights: everybody survives
    pf.poses = np.arange(5)[:, None] * np.ones(3)
    pf.resample(np.array([0.1, 0.2, 0.4, 0.25, 0.05]))
    assert (pf.poses[:, 0] == 2).sum() == 2        # weight 0.4 of 5 particles: 2 copies, always


def test_prediction_moves_and_spreads(grid):
    pf = ParticleFilter(grid, particles=2000, seed=0)
    pf.poses[:] = 0
    pf.predict(np.zeros(3), np.array([1.0, 0, 0]))
    assert np.allclose(pf.poses.mean(0), [1, 0, 0], atol=0.06)
    assert pf.poses[:, 2].std() > 0.1


def test_true_pose_gets_the_best_weight(grid):
    pf = ParticleFilter(grid, particles=500, seed=0)
    truth = np.array([2.6, 2.0, 0.7])
    pf.poses[0] = truth
    assert np.argmax(pf.weights(simulate_scan(truth, ANGLES), ANGLES)) == 0


def finds_it(grid, seed):
    pf, pose = ParticleFilter(grid, seed=seed), np.array([0.0, 0, 0])
    for _ in range(40):
        new = pose + [0.1, 0, 0]
        pf.predict(pose, new)
        pose = new
        pf.correct(simulate_scan(pose, ANGLES), ANGLES)
    return np.hypot(*(pf.estimate() - pose)[:2]) < 0.1


def test_finds_the_robot_from_nowhere(grid):
    """Not every time: the corridor on the other side of the house looks almost the same."""
    assert sum(finds_it(grid, seed) for seed in range(4)) >= 3
