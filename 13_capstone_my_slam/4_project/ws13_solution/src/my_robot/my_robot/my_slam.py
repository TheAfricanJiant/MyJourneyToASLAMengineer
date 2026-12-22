"""My own SLAM: odometry + scan matching + loop closing + graph optimization. No ROS in here."""
import numpy as np

from my_robot.geometry import normalize_angle, relative, t2v, v2t
from my_robot.icp import TRUST_WHEELS, icp, scan_to_points
from my_robot.pose_graph import Links, optimize, pose_pose

STEP, TURN = 0.5, 0.5   # a new pose in the graph after this much motion [m], [rad]
GAP = 15                # poses closer than this in the graph are neighbours, not a loop
NEAR = 2.0              # look for a loop when an old pose is this close [m]
GOOD_FIT = 0.75         # part of the new points that must lie on old walls
PHI = 10.0              # robust loops, lecture 18


class MySlam:
    def __init__(self, max_range=6.0, near=NEAR, good_fit=GOOD_FIT):
        self.max_range, self.near, self.good_fit = max_range, near, good_fit
        self.poses = np.zeros((0, 3))            # the graph poses
        self.odom, self.scans, self.links = [], [], []  # links: (i, j, z, omega, is it a loop?)
        self.loops = 0

    def add(self, odom, ranges, angles):
        """Give it every scan. Returns True when the scan became a pose of the graph."""
        odom = np.array(odom, float)
        if self.odom:
            guess = relative(self.odom[-1], odom)
            if np.hypot(*guess[:2]) < STEP and abs(guess[2]) < TURN:
                return False
        points, normals = scan_to_points(np.asarray(ranges, float), angles, self.max_range)
        self.scans.append((points, normals))
        self.odom.append(odom)
        n = len(self.poses)
        if n == 0:
            self.poses = odom[None].copy()
            return True

        # Link to the pose before: match with the walls of the last poses
        z, omega, fit = icp(*self.walls(n - 1, range(max(0, n - 4), n)), points, guess)
        if fit < 0.4:  # strange scan: believe the wheels
            z, omega = guess, np.diag([100.0, 100, 100])
        self.links.append((n - 1, n, z, omega, False))
        self.poses = np.vstack([self.poses, t2v(v2t(self.poses[-1]) @ v2t(z))])
        self.close_loop(n)
        return True

    def walls(self, k, which):
        """Points and normals of some scans, all seen from pose k."""
        points, normals = [], []
        for i in which:
            T = v2t(relative(self.poses[k], self.poses[i]))
            points.append(self.scans[i][0] @ T[:2, :2].T + T[:2, 2])
            normals.append(self.scans[i][1] @ T[:2, :2].T)
        return np.vstack(points), np.vstack(normals)

    def close_loop(self, n):
        """Was I here before? Then match with the old walls, and repair the whole path."""
        if n < GAP:
            return
        distance = np.hypot(*(self.poses[:n - GAP + 1, :2] - self.poses[n, :2]).T)
        k = int(np.argmin(distance))
        if distance[k] > self.near:
            return
        old = range(max(0, k - 3), min(n - GAP, k + 3) + 1)
        z, omega, fit = icp(*self.walls(k, old), self.scans[n][0], relative(self.poses[k], self.poses[n]),
                            trust=TRUST_WHEELS / 100, reach=self.near)  # after a long way, the guess is bad
        if fit < self.good_fit:  # first defence against a false loop
            return
        self.links.append((k, n, z, omega, True))
        self.loops += 1
        self.optimize()

    def optimize(self):
        i, j, z, omega, loop = zip(*self.links)
        links = Links(pose_pose, 3 * np.array(i), 3 * np.array(j), z, omega, robust=loop)  # second defence
        x, _ = optimize(self.poses.ravel(), [links], iterations=10, phi=PHI)
        self.poses = x.reshape(-1, 3)
        self.poses[:, 2] = normalize_angle(self.poses[:, 2])

    def where(self, odom):
        """Where am I now? The last graph pose plus the odometry since then."""
        return t2v(v2t(self.poses[-1]) @ v2t(relative(self.odom[-1], odom)))
