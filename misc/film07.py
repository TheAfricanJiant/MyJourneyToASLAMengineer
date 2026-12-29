"""Film step 07: Gazebo from above | my filters and robot_localization's, on slipping wheels.

    cd 07_ros2_my_filter_vs_robot_localization/4_project/ws07_solution
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 ../../../misc/film07.py

Writes 07_.../4_project/images/versus.gif. All four filters run live in Gazebo
(compare.launch.py slip:=0.1); the film only draws what they published.
"""
import os

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

import film  # first: it hides the screen from my nodes
from my_robot.scoreboard import NAMES

OUT = os.path.join(film.REPO, '07_ros2_my_filter_vs_robot_localization', '4_project', 'images',
                   'versus.gif')
STYLES = {'wheel_odom': ('tab:red', '-', 1.5), 'my_ekf': ('tab:blue', '-', 2.5),
          'my_ukf': ('tab:green', '-', 1.5), 'their_ekf': ('tab:orange', '--', 2),
          'their_ukf': ('k', ':', 2)}


def pose(msg):
    p = msg.pose.pose.position
    return np.array([p.x, p.y])


def make_frames(folder, every=2):
    fig = Figure(figsize=(film.W / 100, film.H / 100), dpi=100)
    canvas = FigureCanvasAgg(fig)
    ax = fig.add_axes([0, 0, 1, 1])
    truth_line, = ax.plot([], [], color='0.75', linewidth=7, label='true path')
    lines = {topic: ax.plot([], [], line, color=color, linewidth=width, label=NAMES[topic])[0]
             for topic, (color, line, width) in STYLES.items()}
    film.top_view(ax)
    ax.legend(loc='center', fontsize=7, framealpha=0.9)
    label = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=8.5, family='monospace',
                    bbox=dict(facecolor='white', alpha=0.9, edgecolor='none'))
    ax.text(0.02, 0.02, 'wheels slip 10% when turning.  mine: blue, green.  theirs: orange, black',
            transform=ax.transAxes, fontsize=8, color='0.3')
    paths = {topic: [] for topic in ['/ground_truth', *(f'/{t}' for t in STYLES)]}
    count, pictures = 0, 0
    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        for topic, msg in film.play(folder):
            if topic in paths:
                paths[topic].append(pose(msg))
                continue
            if not paths['/ground_truth']:
                continue
            pictures += 1
            if pictures % every:
                continue
            truth = paths['/ground_truth'][-1]
            truth_line.set_data(*np.array(paths['/ground_truth']).T)
            errors = []
            for t, line in lines.items():
                if paths[f'/{t}']:
                    line.set_data(*np.array(paths[f'/{t}']).T)
                    errors.append(f'{NAMES[t]:11s} {np.hypot(*(paths[f"/{t}"][-1] - truth)):.2f} m')
            label.set_text('error now\n' + '\n'.join(errors))
            frames.write(np.hstack([film.picture(msg), film.figure_pixels(canvas)]).tobytes())
            count += 1
    print(f'{count} frames. ' + label.get_text().replace('\n', ' | '))
    return 2 * film.W, film.H


def main():
    film.run('flat.sdf', film.top_camera(), ['/film/image', '/ground_truth', *(f'/{t}' for t in STYLES)],
             'drive_path', make_frames, OUT, args=['slip:=0.1'], launch='compare.launch.py')


if __name__ == '__main__':
    main()
