"""Small checks for EKF SLAM."""
import numpy as np

from my_robot.ekf_slam import INF, EKFSlam


def test_new_pillar_goes_to_the_right_place():
    slam = EKFSlam(2)
    slam.mu[:3] = [1, 1, np.pi / 2]
    slam.correct([(2, 2.0, 0.0)])            # 2 m straight ahead: exercise 3(c) of sheet 1
    assert np.allclose(slam.mu[slam.at(2)], [1, 3])
    assert slam.sigma[5, 5] < 1              # now I know where pillar 2 is
    assert np.isclose(slam.sigma[3, 3], INF)  # but not pillar 1


def test_pillars_become_correlated():
    slam = EKFSlam(2)
    for _ in range(10):
        slam.predict((0, 0.1, 0))
    slam.correct([(1, 2.0, 0.5), (2, 2.0, -0.5)])
    assert abs(slam.sigma[slam.at(1), slam.at(2)]).max() > 1e-4


def test_seeing_one_pillar_again_also_improves_the_other():
    slam = EKFSlam(2)
    for _ in range(10):
        slam.predict((0, 0.1, 0))
    slam.correct([(1, 2.0, 0.5), (2, 2.0, -0.5)])
    before = np.trace(slam.sigma[slam.at(2), slam.at(2)])
    slam.correct([(1, 2.0, 0.5)])
    assert np.trace(slam.sigma[slam.at(2), slam.at(2)]) < before
