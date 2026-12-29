"""Film a pillar step (03, 04, 10): Gazebo from above | what my filter thinks, as one GIF.

    cd 03_kalman_filter_ekf/4_project/ws03_solution     (or 04_..., 10_...)
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 ../../../misc/film_pillars.py 03

Writes NN_.../4_project/images/<gif> (see STEPS). FILM_BAG=<folder> keeps the
recording, so only the drawing runs again next time.
"""
import glob
import importlib
import os
import sys

import numpy as np
import rclpy
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

import film  # first: it hides the screen from my nodes
import my_robot.plots as plots

# step: (module, node class, gif, launch arguments, my words for the plot, ellipse drawn x bigger)
STEPS = {
    '03': ('localizer', 'Localizer', 'pillars.gif', [], 'what my EKF thinks', 3),
    '04': ('slam', 'Slam', 'slam.gif', ['blind:=false'], 'my EKF SLAM: pose and map', 1),
    '10': ('slam', 'FastSlamNode', 'fastslam.gif', ['blind:=false'], '1000 particles (red), map of the best', 1),
}
W, H = film.W, film.H
CAMERA = film.top_camera()


def fastslam_node():
    """Step 10 has no FastSLAM node: this one is the step 04 node with FastSLAM inside."""
    from my_robot.fastslam import FastSLAM
    from my_robot.slam import Slam
    from my_robot.world import PILLARS

    class FastSlamNode(Slam):
        NAME = 'FastSLAM'

        def __init__(self):
            super().__init__()
            self.filter = FastSLAM(len(PILLARS), particles=1000, seed=0)

        def on_landmarks(self, msg):
            landmarks = np.reshape(msg.data, (-1, 3))
            f = self.filter
            f.correct(landmarks)
            b = f.best
            self.plot.seen = list(landmarks[:, 0].astype(int))
            self.plot.landmarks = [(f.mu[b, n], f.sigma[b, n]) for n in f.seen]
            if self.truth is not None:
                spread = np.cov(f.poses[:, :2].T) + 1e-9 * np.eye(2)
                sigma = np.eye(3) * 1e-6
                sigma[:2, :2] = spread
                w = np.exp(f.log_w - f.log_w.max())
                w /= w.sum()
                mean = np.array([*(w @ f.poses[:, :2]), np.arctan2(w @ np.sin(f.poses[:, 2]), w @ np.cos(f.poses[:, 2]))])
                self.log.append((self.truth, self.odom, mean, sigma))  # path: weighted mean of all

        def on_odom(self, msg):
            from my_robot.localizer import to_pose
            from my_robot.motion_model import get_motion
            new = to_pose(msg)
            self.filter.predict(get_motion(self.odom, new))
            self.odom = new

        def finish(self):
            f = self.filter
            errors = [np.hypot(*(f.mu[f.best, n] - PILLARS[n])) for n in f.seen]
            print(f'pillars on the map of the best particle: {len(f.seen)}, error {np.mean(errors):.2f} m')

    return FastSlamNode


def make_frames(folder, node_class, words, grow, every=2):
    """Play the bag through my node. Camera picture | plot is one frame."""
    rclpy.init()
    node = node_class()
    fig = Figure(figsize=(W / 100, H / 100), dpi=100)
    canvas = FigureCanvasAgg(fig)
    ax = fig.add_axes([0, 0, 1, 1])  # the plot covers the same ground as the camera
    parts = plots.make_track(ax, node.NAME, node.KNOWN, node.BLIND)
    film.top_view(ax)
    parts['ellipse'].set_label(f'95% ellipse ({grow}x bigger)' if grow > 1 else '95% ellipse')
    ax.legend(loc='center', fontsize=6.5, ncol=2, framealpha=0.9)  # the middle of the lap is empty
    parts['label'] = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=9,
                             bbox=dict(facecolor='white', alpha=0.9, edgecolor='none'))
    ax.text(0.02, 0.02, f'left: Gazebo, the truth   right: {words}', transform=ax.transAxes,
            fontsize=9, color='tab:blue')
    cloud = ax.plot([], [], '.', color='tab:red', markersize=1, alpha=0.3)[0]
    count, pictures = 0, 0
    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        for topic, msg in film.play(folder):
            if topic == '/ground_truth':
                node.on_truth(msg)
            elif topic == '/odom_noisy':
                node.on_odom(msg)
            elif topic == '/landmarks':
                node.on_landmarks(msg)
            elif node.log:
                pictures += 1
                if pictures % every:
                    continue
                plots.show_track(parts, node.log, node.plot.seen, grow, node.plot.landmarks)
                if hasattr(node.filter, 'poses'):  # FastSLAM: show every particle
                    cloud.set_data(*node.filter.poses[:, :2].T)
                frames.write(np.hstack([film.picture(msg), film.figure_pixels(canvas)]).tobytes())
                count += 1
    print(f'{count} frames, {len(node.log)} steps')
    here = os.getcwd()
    os.chdir(folder)  # finish() saves its picture here, with the recording
    node.finish()  # prints the errors, like Ctrl+C does
    os.chdir(here)
    rclpy.shutdown()
    return 2 * W, H


def main():
    step = sys.argv[1]
    module, name, gif, args, words, grow = STEPS[step]
    node_class = (fastslam_node() if name == 'FastSlamNode' else
                  getattr(importlib.import_module(f'my_robot.{module}'), name))
    folder = glob.glob(os.path.join(film.REPO, f'{step}_*'))[0]
    out = os.path.join(folder, '4_project', 'images', gif)
    film.run('pillars.sdf', CAMERA, ['/film/image', '/odom_noisy', '/ground_truth', '/landmarks'],
             'drive_path', lambda f: make_frames(f, node_class, words, grow), out, args)


if __name__ == '__main__':
    main()
