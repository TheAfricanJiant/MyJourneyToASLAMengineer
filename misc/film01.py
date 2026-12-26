"""Film step 01: the robot in Gazebo next to the live plot, as one small GIF.

    cd 01_homogeneous_coordinates/4_project/ws01_solution
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 ../../../misc/film01.py

Writes 01_homogeneous_coordinates/4_project/images/square.gif.
"""
import os
import shutil
import tempfile

import numpy as np
import rclpy
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

import film  # first: it hides the screen from my nodes
import my_robot.pose_tracker as tracker
import my_robot.plots as plots

OUT = os.path.join(film.REPO, '01_homogeneous_coordinates', '4_project', 'images', 'square.gif')
# A camera above and behind the square, looking at it
CAMERA = film.camera('1.0 -1.7 2.3 0 0.82 1.5708', 1.05, 640, 480)


def make_frames(folder):
    """Play the bag through my tracker. Camera picture | plot is one frame."""
    rclpy.init()
    track = tracker.PoseTracker()
    fig = Figure(figsize=(6.4, 4.8), dpi=100)
    canvas = FigureCanvasAgg(fig)
    lines = plots.make_plot(fig.add_subplot())
    fig.tight_layout()
    count, size = 0, None
    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        for topic, msg in film.play(folder):
            if topic == '/joint_states':
                track.on_wheels(msg)
            elif topic == '/ground_truth':
                track.on_truth(msg)
            elif track.true_path:
                plots.show_paths(lines, track.my_path, track.true_path)
                frame = np.hstack([film.picture(msg), film.figure_pixels(canvas)[:msg.height]])
                frames.write(frame.tobytes())
                size, count = (frame.shape[1], frame.shape[0]), count + 1
    mine = tracker.t2v(track.T)[:2]
    print(f'{count} frames. End: mine {np.round(mine, 3)}, true {np.round(track.true_pose[:2], 3)}')
    rclpy.shutdown()
    return size


def main():
    folder = tempfile.mkdtemp()
    try:
        film.record(folder, 'red_box.sdf', CAMERA,
                    ['/film/image', '/joint_states', '/ground_truth'], 'drive_square')
        film.compress(os.path.join(folder, 'frames.rgb'), make_frames(folder), OUT)
    finally:
        shutil.rmtree(folder)


if __name__ == '__main__':
    main()
