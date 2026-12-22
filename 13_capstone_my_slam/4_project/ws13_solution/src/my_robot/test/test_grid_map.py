import numpy as np

from my_robot.grid_map import GridMap, log_odds, probability
from my_robot.house import AREA, simulate_scan
from my_robot.map_files import load_map, save_map

ANGLES = np.radians(np.arange(-180, 180))


def test_log_odds_and_back():
    p = np.array([0.1, 0.35, 0.5, 0.9])
    assert log_odds(0.5) == 0
    assert np.allclose(probability(log_odds(p)), p)


def test_one_beam():
    grid = GridMap(0, 0, 5, 1, cell=0.5)
    grid.update(np.array([0.25, 0.25, 0]), np.array([2.0]), np.array([0.0]))
    assert np.allclose(grid.probabilities()[0, :5], [0.35, 0.35, 0.35, 0.35, 0.9])  # free ... then the wall
    assert np.allclose(grid.probabilities()[0, 5:], 0.5)                            # behind the wall: unknown


def test_beam_without_hit_is_only_free():
    grid = GridMap(-1, -1, 10, 2)
    grid.update(np.zeros(3), np.array([np.inf]), np.array([0.0]))
    assert grid.l.max() == 0 and grid.l.min() < 0


def test_map_of_the_house(tmp_path, monkeypatch):
    grid = GridMap(*AREA)
    for x in np.linspace(0, 8, 9):
        pose = np.array([x, 0, 0.3])
        grid.update(pose, simulate_scan(pose, ANGLES), ANGLES)
    row, column = grid.to_cells(np.array([[2.5, -1.49], [4.0, 0.0]]))
    p = grid.probabilities()
    assert p[row[0] - 1:row[0] + 2, column[0]].max() > 0.9  # the wall
    assert p[row[1], column[1]] < 0.1                       # the corridor

    monkeypatch.chdir(tmp_path)
    save_map(grid, 'house')
    again = load_map('house')
    assert again.l.shape == grid.l.shape and np.allclose(again.corner, grid.corner)
    assert ((again.l > 0) == (p > 0.65)).all()
