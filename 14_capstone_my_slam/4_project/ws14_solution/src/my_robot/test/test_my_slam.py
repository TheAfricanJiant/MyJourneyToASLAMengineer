import numpy as np

from my_robot.geometry import relative, t2v, v2t
from my_robot.house import simulate_scan
from my_robot.icp import TRUST_WHEELS, icp, scan_to_points
from my_robot.my_slam import MySlam

ANGLES = np.radians(np.arange(-180, 180))


def scan(pose, rng):
    return simulate_scan(np.array(pose), ANGLES) + rng.normal(0, 0.02, len(ANGLES))


def test_icp_finds_the_motion():
    rng, a, b = np.random.default_rng(0), [2.6, 0, 0.1], [2.9, 0.1, 0.4]
    old, new = scan_to_points(scan(a, rng), ANGLES), scan_to_points(scan(b, rng), ANGLES)
    truth = relative(a, b)
    z, _, fit = icp(*old, new[0], truth + [0.15, -0.1, 0.1], trust=TRUST_WHEELS / 100)  # start with a bad guess
    assert np.allclose(z, truth, atol=0.03) and fit > 0.8


def test_corridor_is_uncertain_along_the_walls():
    """Two long walls: ICP must say that it doesn't know how far it drove."""
    x = np.linspace(-5, 5, 200)
    points = np.vstack([np.column_stack([x, 0 * x + y]) for y in (-1, 1)])
    normals = np.tile([0.0, 1.0], (400, 1))
    _, H, _ = icp(points, normals, points, [0, 0, 0])
    assert H[1, 1] > 5 * H[0, 0]


def test_slam_closes_the_loop():
    """One lap with wheels that turn 4% too much."""
    rng, corners = np.random.default_rng(1), [(8, 0), (8, 5.1), (0, 5.1), (0, 0), (3, 0)]
    pose, odom, slam = np.zeros(3), np.zeros(3), MySlam()
    for corner in corners:
        heading = np.arctan2(*(np.array(corner) - pose[:2])[::-1])
        turns = [pose + [0, 0, a] for a in np.linspace(0, np.arctan2(np.sin(heading - pose[2]), np.cos(heading - pose[2])), 6)[1:]]
        distance = np.hypot(*(corner - pose[:2]))
        drives = [np.array([*(pose[:2] + s * np.array([np.cos(heading), np.sin(heading)])), heading])
                  for s in np.arange(0.2, distance, 0.2)]
        for new in turns + drives:
            d = relative(pose, new)
            odom = t2v(v2t(odom) @ v2t(d * [1, 1, 1.04]))
            pose = new
            slam.add(odom, scan(pose, rng), ANGLES)
    assert slam.loops > 0
    assert np.hypot(*(odom - pose)[:2]) > 0.5               # the wheels are lost
    assert np.hypot(*(slam.where(odom) - pose)[:2]) < 0.15  # my SLAM is not
