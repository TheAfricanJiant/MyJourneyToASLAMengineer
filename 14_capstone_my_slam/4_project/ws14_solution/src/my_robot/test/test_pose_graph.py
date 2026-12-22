import numpy as np

from my_robot.pose_graph import Links, optimize, pose_landmark, pose_pose

X1, X2, L = np.array([[1.1, 0.9, 1]]), np.array([[2.2, 1.85, 1.2]]), np.array([[2.2, 1.9]])


def numeric(f, x):
    return np.array([(f(x + d)[0] - f(x - d)[0]) / 2e-6 for d in 1e-6 * np.eye(x.shape[1])]).T


def test_pose_pose_like_octave():
    z = np.array([[0.9, 1.1, 1.05]])
    e, A, B = pose_pose(X1, X2, z)
    assert np.allclose(e, [[-1.06617, -1.18076, -0.85]], atol=1e-5)  # from test_jacobian_pose_pose.m
    assert np.allclose(A[0], numeric(lambda x: pose_pose(x, X2, z)[0], X1), atol=1e-5)
    assert np.allclose(B[0], numeric(lambda x: pose_pose(X1, x, z)[0], X2), atol=1e-5)


def test_pose_landmark_like_octave():
    z = np.array([[1.3, -0.4]])
    e, A, B = pose_landmark(X1, L, z)
    assert np.allclose(e, [[0.135804, 0.014684]], atol=1e-5)
    assert np.allclose(A[0], numeric(lambda x: pose_landmark(x, L, z)[0], X1), atol=1e-5)
    assert np.allclose(B[0], numeric(lambda x: pose_landmark(X1, x, z)[0], L), atol=1e-5)


def corridor(phi):
    """The page in solutions13: 5 poses, 1 m apart, and one false loop from the last to the first."""
    x = np.zeros(15)
    x[::3] = np.arange(5)
    links = Links(pose_pose, [0, 3, 6, 9, 0], [3, 6, 9, 12, 12], [[1, 0, 0]] * 4 + [[0, 0, 0]], [np.eye(3)] * 5,
                  robust=[False] * 4 + [True])
    return optimize(x, [links], phi=phi)[0][12]


def test_false_loop_ruins_the_map():
    assert np.isclose(corridor(phi=None), 0.8, atol=0.01)


def test_robust_loop_does_not():
    assert corridor(phi=1.0) > 3.7
