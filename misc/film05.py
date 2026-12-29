"""Film step 05: Gazebo from above | my EKF and my UKF, both started from the same bad guess.

    cd 05_unscented_kf/4_project/ws05_solution
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 ../../../misc/film05.py

Writes 05_unscented_kf/4_project/images/ekf_vs_ukf.gif. Both filters get exactly
the same messages, like `ros2 run my_robot compare`.
"""
import os

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

import film  # first: it hides the screen from my nodes
from my_robot.ekf import EKF
from my_robot.localizer import to_pose
from my_robot.motion_model import get_motion
from my_robot.plots import ellipse
from my_robot.ukf import UKF
from my_robot.world import PILLARS

OUT = os.path.join(film.REPO, '05_unscented_kf', '4_project', 'images', 'ekf_vs_ukf.gif')
GUESS = np.array([0.6, -0.5, 0.8])            # I think I am here: 0.8 m and 46 degrees wrong
LOST = np.diag([0.5 ** 2, 0.5 ** 2, 1.0 ** 2])  # and I know I don't know (compare.py)
STEPS = 140  # the first part of the lap is enough
SLOW = 12    # draw the first steps one by one


def make_frames(folder):
    filters = {'EKF': (EKF(GUESS, LOST), 'tab:red'), 'UKF': (UKF(GUESS, LOST), 'tab:blue')}
    fig = Figure(figsize=(film.W / 100, film.H / 100), dpi=100)
    canvas = FigureCanvasAgg(fig)
    ax = fig.add_axes([0, 0, 1, 1])
    for p in PILLARS.values():
        ax.plot(*p, 'o', color='tab:orange', markersize=12)
    truth_line, = ax.plot([], [], color='0.6', linewidth=6, label='true path')
    lines = {name: (ax.plot([], [], color=c, label=name)[0], ax.plot([], [], color=c, linewidth=1.5)[0])
             for name, (_, c) in filters.items()}
    film.top_view(ax)
    ax.legend(loc='center', fontsize=7, framealpha=0.9)
    label = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=9,
                    bbox=dict(facecolor='white', alpha=0.9, edgecolor='none'))
    ax.text(0.02, 0.02, 'start: 0.8 m and 46 deg wrong. Both get the same data', transform=ax.transAxes,
            fontsize=9, color='0.3')
    paths = {name: [] for name in filters}
    true_path, truth, odom, motion = [], None, np.zeros(3), None
    count, steps, picture = 0, 0, None

    def draw(frames, picture, hold=1):
        truth_line.set_data(*np.array(true_path).T)
        errors = []
        for name, (f, _) in filters.items():
            path, ring = lines[name]
            path.set_data(*np.array([GUESS[:2]] + paths[name]).T)
            ring.set_data(*ellipse(f.mu, f.sigma))
            errors.append(f'{name} {np.hypot(*(f.mu[:2] - truth[:2])):.2f} m')
        label.set_text(f'step {steps}: error ' + ', '.join(errors))
        pixels = np.hstack([picture, film.figure_pixels(canvas)]).tobytes()
        for _ in range(hold):
            frames.write(pixels)
        return hold

    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        for topic, msg in film.play(folder):
            if topic == '/ground_truth':
                truth = to_pose(msg)
            elif topic == '/odom_noisy':
                new = to_pose(msg)
                motion, odom = get_motion(odom, new), new
            elif topic == '/landmarks' and motion is not None and truth is not None:
                if steps == 0 and picture is not None:  # my bad guess, before any data
                    true_path.append(truth[:2])
                    count += draw(frames, picture, hold=10)
                    true_path.pop()
                for name, (f, _) in filters.items():
                    f.predict(motion)
                    for number, distance, bearing in np.reshape(msg.data, (-1, 3)):
                        f.correct(np.array([distance, bearing]), PILLARS[int(number)])
                    paths[name].append(f.mu[:2].copy())
                true_path.append(truth[:2])
                motion, steps = None, steps + 1
            elif topic == '/film/image':
                picture = film.picture(msg)
                if steps > SLOW:
                    if steps > STEPS:
                        break
                    count += draw(frames, picture)
                continue
            if topic == '/landmarks' and 0 < steps <= SLOW and picture is not None:
                count += draw(frames, picture, hold=4)  # the first steps one by one: the big fix
    print(f'{count} frames, {steps} steps. End: ' + label.get_text())
    return 2 * film.W, film.H


def main():
    film.run('pillars.sdf', film.top_camera(), ['/film/image', '/odom_noisy', '/ground_truth', '/landmarks'],
             'drive_path', make_frames, OUT)


if __name__ == '__main__':
    main()
