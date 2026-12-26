"""Film step 02: the robot in the corridor, its belief right under it, as one small GIF.

    cd 02_bayes_filter/4_project/ws02_solution
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 ../../../misc/film02.py

Writes 02_bayes_filter/4_project/images/corridor.gif.
"""
import os
import shutil
import tempfile

import numpy as np
import rclpy
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

import film  # first: it hides the screen from my nodes
import my_robot.corridor_filter as cf
import my_robot.plots as plots
from my_robot.corridor import LENGTH

OUT = os.path.join(film.REPO, '02_bayes_filter', '4_project', 'images', 'corridor.gif')
W, H, PLOT_H = 960, 192, 300        # camera picture, and the plot under it
X, Y, Z, PITCH, FOV = LENGTH / 2, -12.0, 4.0, 0.295, 0.84
CAMERA = film.camera(f'{X} {Y} {Z} 0 {PITCH} 1.5708', FOV, W, H)


def corridor_pixels():
    """Where x = 0 and x = LENGTH on the robot's line (y = 0) land in the picture."""
    depth = -Y * np.cos(PITCH) + Z * np.sin(PITCH)
    focal = (W / 2) / np.tan(FOV / 2)
    half = focal * (LENGTH / 2) / depth
    return (W / 2 - half) / W, (W / 2 + half) / W


def make_frames(folder):
    """Play the bag through my filter. Camera picture over belief is one frame."""
    rclpy.init()
    node = cf.CorridorFilter()
    fig = Figure(figsize=(W / 100, PLOT_H / 100), dpi=100)
    canvas = FigureCanvasAgg(fig)
    left, right = corridor_pixels()
    ax = fig.add_axes([left, 0.17, right - left, 0.70])  # same x as the picture
    parts = plots.make_plot(ax)
    ax.set(ylabel='', yticks=[])  # only the shape of the belief matters here
    count = 0
    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        for topic, msg in film.play(folder):
            if topic == '/door':
                node.on_door(msg)
            elif topic == '/ground_truth':
                node.on_truth(msg)
            elif topic == '/odom_noisy':
                node.on_odom(msg)
            elif node.history:
                belief, true_x = node.history[-1]
                plots.show_belief(parts, node.positions, belief, true_x, len(node.history) - 1)
                frames.write(np.vstack([film.picture(msg), film.figure_pixels(canvas)]).tobytes())
                count += 1
    best = node.positions[node.belief.argmax()]
    print(f'{count} frames, {len(node.history) - 1} steps. '
          f'End: best guess {best:.2f} m, true {node.true_x:.2f} m')
    rclpy.shutdown()
    return W, H + PLOT_H


def main():
    folder = tempfile.mkdtemp()
    try:
        film.record(folder, 'corridor.sdf', CAMERA,
                    ['/film/image', '/odom_noisy', '/door', '/ground_truth'], 'drive_corridor')
        film.compress(os.path.join(folder, 'frames.rgb'), make_frames(folder), OUT)
    finally:
        shutil.rmtree(folder)


if __name__ == '__main__':
    main()
