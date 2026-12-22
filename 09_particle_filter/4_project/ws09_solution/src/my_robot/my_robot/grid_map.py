"""Occupancy grid map. Sheet 7, in Python. No ROS in here."""
import numpy as np

P_FREE = 0.35  # a beam went through this cell
P_HIT = 0.9    # a beam ended in this cell


def log_odds(p):
    return np.log(p / (1 - p))


def probability(l):
    return 1 - 1 / (1 + np.exp(l))


class GridMap:
    def __init__(self, x, y, width, height, cell=0.05):
        """x, y: the corner of the map [m]. cell: size of one cell [m]."""
        self.corner, self.cell = np.array([x, y]), cell
        self.l = np.zeros((round(height / cell), round(width / cell)))  # 0 = I don't know, p = 0.5

    def to_cells(self, points):
        """World [m] -> row and column of the cell."""
        column, row = np.floor((points - self.corner) / self.cell).astype(int).T
        return row, column

    def mark(self, points):
        """True for every cell that has a point in it."""
        row, column = self.to_cells(points)
        inside = (row >= 0) & (row < self.l.shape[0]) & (column >= 0) & (column < self.l.shape[1])
        cells = np.zeros(self.l.shape, bool)
        cells[row[inside], column[inside]] = True
        return cells

    def update(self, pose, ranges, angles, max_range=6.0):
        """Add one scan. A beam that hit nothing (inf) only tells which cells are free."""
        hit = np.isfinite(ranges) & (ranges < max_range)
        length = np.where(hit, ranges, max_range)
        direction = np.array([np.cos(pose[2] + angles), np.sin(pose[2] + angles)]).T
        ends = pose[:2] + length[:, None] * direction

        steps = np.arange(0, max_range, self.cell / 2)  # walk along every beam in half cells
        beam, step = np.nonzero(steps < length[:, None])
        free = self.mark(pose[:2] + steps[step, None] * direction[beam])
        occupied = self.mark(ends[hit])

        self.l[free & ~occupied] += log_odds(P_FREE)
        self.l[occupied] += log_odds(P_HIT)
        self.l = np.clip(self.l, -10, 10)  # so the map can still change its mind

    def probabilities(self):
        return probability(self.l)
