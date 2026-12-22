import numpy as np

from my_robot.building import fair_error, lay_on
from my_robot.carmen_to_bag import add_drift, read_log


def test_read_one_line(tmp_path):
    f = tmp_path / 'one.log'
    f.write_text('ROBOTLASER1 0 -1.57 3.14 1.57 80.0 0.01 0 3 1.5 2.5 81.9 0 '
                 '1.0 2.0 0.5 1.0 2.0 0.5 0 0 0 0 0 100.25 b21 0.4\n')
    (time, start, step, ranges, pose), = read_log(f)
    assert time == 100.25 and start == -1.57 and step == 1.57
    assert ranges.tolist() == [1.5, 2.5, 81.9] and pose.tolist() == [1.0, 2.0, 0.5]


def test_drift_grows():
    straight = np.array([[0.5 * k, 0, 0] for k in range(400)])
    error = np.hypot(*(add_drift(straight) - straight)[:, :2].T)
    assert error[0] == 0 and error[-1] > 3


def test_a_turned_map_is_not_wrong():
    truth = np.random.default_rng(0).uniform(-9, 9, (50, 3))
    c, s = np.cos(0.4), np.sin(0.4)
    turned = np.c_[truth[:, :2] @ np.array([[c, s], [-s, c]]) + [3, -2], truth[:, 2] + 0.4]
    assert np.isclose(lay_on(turned, truth)[2], -0.4)
    assert fair_error(turned, truth) < 1e-9
