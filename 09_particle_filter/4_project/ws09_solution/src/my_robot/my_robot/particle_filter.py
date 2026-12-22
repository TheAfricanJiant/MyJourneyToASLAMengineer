"""Find the robot on a known map with particles. Sheet 7, in Python. No ROS in here."""
import numpy as np
from scipy.ndimage import distance_transform_edt

from my_robot.motion_model import get_motion, noise_sizes

SIGMA_HIT = 0.2   # how far from a wall a beam may end [m]
P_RANDOM = 0.1    # chance that a beam is nonsense (a person, a new box)
BEAMS = 36        # use every 10th beam: neighbours say almost the same


class ParticleFilter:
    def __init__(self, grid, particles=6000, seed=None):
        self.grid, self.rng = grid, np.random.default_rng(seed)
        # Likelihood field (step 02): how far is every cell from the nearest wall?
        self.distance = distance_transform_edt(grid.probabilities() < 0.65) * grid.cell
        self.free = np.argwhere(grid.probabilities() < 0.25)
        self.poses = self.random_poses(particles)
        self.slow = self.fast = 0.0

    def random_poses(self, n):
        """Anywhere on the map where it is free, looking anywhere."""
        row, column = self.free[self.rng.integers(len(self.free), size=n)].T
        x, y = (self.grid.corner + (np.array([column, row]).T + self.rng.random((n, 2))) * self.grid.cell).T
        return np.array([x, y, self.rng.uniform(-np.pi, np.pi, n)]).T

    def predict(self, old, new):
        """Every particle makes the odometry motion, each with its own noise."""
        n = len(self.poses)
        motion = get_motion(old, new)
        r1, t, r2 = self.rng.normal(motion, noise_sizes(*motion), (n, 3)).T
        direction = self.poses[:, 2] + r1
        self.poses += np.array([t * np.cos(direction), t * np.sin(direction), r1 + r2]).T

    def weights(self, ranges, angles):
        """How well does every particle explain the scan?"""
        use = np.arange(0, len(ranges), max(1, len(ranges) // BEAMS))
        use = use[np.isfinite(ranges[use])]
        a = self.poses[:, 2:] + angles[use]
        ends = self.poses[:, :2, None] + ranges[use] * np.array([np.cos(a), np.sin(a)]).transpose(1, 0, 2)
        column, row = np.floor((ends - self.grid.corner[:, None]) / self.grid.cell).astype(int).transpose(1, 0, 2)
        inside = (row >= 0) & (row < self.distance.shape[0]) & (column >= 0) & (column < self.distance.shape[1])
        d = np.where(inside, self.distance[np.where(inside, row, 0), np.where(inside, column, 0)], 10.0)
        p = (1 - P_RANDOM) * np.exp(-0.5 * (d / SIGMA_HIT) ** 2) + P_RANDOM
        return np.exp(np.log(p).mean(axis=1) * 12)  # beams are not independent: 36 beams count as 12

    def correct(self, ranges, angles):
        w = self.weights(ranges, angles)
        # Kidnapped? Then the scans suddenly fit worse than they used to. Try some new random places
        self.slow += 0.02 * (w.mean() - self.slow) if self.slow else w.mean()
        self.fast += 0.3 * (w.mean() - self.fast) if self.fast else w.mean()
        lost = max(0.0, 1 - self.fast / self.slow)
        self.resample(w / w.sum())
        new = self.rng.random(len(self.poses)) < min(lost, 0.3)
        self.poses[new] = self.random_poses(new.sum())

    def resample(self, w):
        """Low variance resampling: one random start, then equal steps around the wheel."""
        n = len(w)
        arrows = (self.rng.random() + np.arange(n)) / n
        self.poses = self.poses[np.minimum(np.searchsorted(np.cumsum(w), arrows), n - 1)]

    def estimate(self):
        """Mean of the biggest group: the average of two far groups would be in the middle of nowhere."""
        some = self.poses[::len(self.poses) // 30]
        near = [np.hypot(*(self.poses[:, :2] - p[:2]).T) < 0.5 for p in some]
        group = self.poses[near[int(np.argmax([m.sum() for m in near]))]]
        return np.array([*group[:, :2].mean(0), np.arctan2(np.sin(group[:, 2]).mean(), np.cos(group[:, 2]).mean())])
