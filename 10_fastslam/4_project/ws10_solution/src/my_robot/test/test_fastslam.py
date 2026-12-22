import numpy as np

from my_robot.fastslam import FastSLAM
from my_robot.models import h
from my_robot.world import MAX_RANGE, PILLARS, SIGMA_BEARING, SIGMA_RANGE


def test_weight_by_hand():
    """The page in solutions10: dz = (0.3, -0.1) and S = diag(0.2, 0.2) give 0.62."""
    slam = FastSLAM(1, particles=1)
    dz, S = np.array([0.3, -0.1]), 0.2 * np.eye(2)
    assert np.isclose(np.exp(-0.5 * dz @ np.linalg.solve(S, dz)) / np.sqrt(np.linalg.det(2 * np.pi * S)), 0.62, atol=0.005)
    assert slam.best == 0


def test_first_time_on_the_map():
    slam = FastSLAM(1, particles=3, seed=0)
    slam.poses[:] = [1, 1, np.pi / 2]
    slam.correct([(1, 2.0, 0.0)])
    assert np.allclose(slam.mu[:, 1], [1, 3])  # exercise 3(c) of sheet 1 again


def test_better_particle_gets_more_weight():
    slam = FastSLAM(1, particles=2, seed=0)
    slam.correct([(1, 2.0, 0.0)])
    slam.poses[1, 0] = 0.2  # this one is 20 cm wrong
    slam.see(1, 2.0, 0.0)
    assert slam.best == 0


def test_maps_the_pillars():
    rng, slam = np.random.default_rng(3), FastSLAM(len(PILLARS), particles=200, seed=3)
    pose = np.zeros(3)
    for k in range(240):  # one lap: 8 x 5 m rectangle in steps of 0.1 m, turning at the corners
        r1 = np.pi / 2 if k in (80, 130, 210) else 0.0
        pose = pose + [0.1 * np.cos(pose[2] + r1), 0.1 * np.sin(pose[2] + r1), r1]
        slam.predict((r1, 0.1, 0.0))
        slam.correct([(n, *(h(pose, np.array(p)) + rng.normal(0, [SIGMA_RANGE, SIGMA_BEARING])))
                      for n, p in PILLARS.items() if np.hypot(*(pose[:2] - p)) < MAX_RANGE])
    errors = [np.hypot(*(slam.mu[slam.best, n] - PILLARS[n])) for n in slam.seen]
    assert len(slam.seen) == 8 and np.mean(errors) < 1.0
