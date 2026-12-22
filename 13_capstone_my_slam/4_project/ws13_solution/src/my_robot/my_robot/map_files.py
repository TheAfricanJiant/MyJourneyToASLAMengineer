"""Save and load a map as picture + yaml, the format that Nav2 uses."""
import numpy as np
from matplotlib import image

from my_robot.grid_map import GridMap, log_odds


def save_map(grid, name):
    p = grid.probabilities()[::-1]  # the first line of a picture is the top
    picture = np.where(p > 0.65, 0, np.where(p < 0.25, 254, 205)).astype(np.uint8)
    with open(name + '.pgm', 'wb') as f:
        f.write(f'P5\n{picture.shape[1]} {picture.shape[0]}\n255\n'.encode() + picture.tobytes())
    with open(name + '.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {grid.cell}\n'
                f'origin: [{grid.corner[0]}, {grid.corner[1]}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def load_map(name):
    info = dict(line.strip().split(': ', 1) for line in open(name + '.yaml'))
    x, y, _ = (float(n) for n in info['origin'].strip('[]').split(','))
    cell = float(info['resolution'])
    picture = image.imread(name + '.pgm')[::-1]
    grid = GridMap(x, y, picture.shape[1] * cell, picture.shape[0] * cell, cell)
    grid.l = np.where(picture < 100, log_odds(0.99), np.where(picture > 250, log_odds(0.01), 0.0))
    return grid
