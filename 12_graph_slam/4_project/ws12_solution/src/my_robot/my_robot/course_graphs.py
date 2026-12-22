"""Run my optimizer on the course data of sheet 10:  ros2 run my_robot course_graphs FOLDER

First let Octave convert the files once (see project12.md), because Python can't read Octave's text format.
"""
import glob
import os
import sys
import time

import matplotlib
import numpy as np
from scipy.io import loadmat

from my_robot.pose_graph import Links, optimize, pose_landmark, pose_pose

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def load_graph(path):
    g = loadmat(path, squeeze_me=True)['g'].item()
    g = dict(zip(loadmat(path)['g'].dtype.names, g))
    edges, groups = g['edges'], []
    for kind, function in (('P', pose_pose), ('L', pose_landmark)):
        some = edges[edges['type'] == kind]
        if len(some):
            groups.append(Links(function, some['fromIdx'].astype(int) - 1, some['toIdx'].astype(int) - 1,
                                np.stack(some['measurement']), np.stack(some['information'])))
    poses = np.unique(np.concatenate([groups[0].i, groups[0].j]))
    return g['x'].astype(float), groups, poses


def main():
    files = sorted(glob.glob(os.path.join(sys.argv[1], '*.mat')))
    fig, axes = plt.subplots(2, len(files), figsize=(4 * len(files), 7), squeeze=False)
    print(f'{"":28}{"first error":>14}{"final error":>13}{"steps":>7}{"time":>9}')
    for column, path in zip(axes.T, files):
        x, groups, poses = load_graph(path)
        start = time.perf_counter()
        better, history = optimize(x, groups)
        name = os.path.basename(path)[:-4]
        print(f'{name:28}{history[0]:14.0f}{history[-1]:13.0f}{len(history) - 1:7}{time.perf_counter() - start:7.1f} s')
        for ax, state, title in zip(column, (x, better), ('before', 'after')):
            ax.plot(state[poses], state[poses + 1], '.', color='tab:blue', markersize=2)
            for g in groups[1:]:
                ax.plot(state[g.j], state[g.j + 1], '.', color='tab:red', markersize=3)
            ax.set_title(f'{name}, {title}', fontsize=9)
            ax.axis('equal')
    fig.tight_layout()
    fig.savefig('course_graphs.png', dpi=90)
    print('Saved course_graphs.png')


if __name__ == '__main__':
    main()
