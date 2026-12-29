"""Film a house step: Gazebo from above | what my code makes of it, as one small GIF.

    cd 08_grid_maps/4_project/ws08_solution        (or the step's own)
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 ../../../misc/film_house.py 08

Writes NN_.../4_project/images/<gif>. FILM_BAG=<folder> keeps the recording.
"""
import glob
import os
import sys

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

import film  # first: it hides the screen from my nodes

VIEW = film.HOUSE_VIEW
W, H = VIEW[4:]
TOPICS = ['/film/image', '/scan', '/ground_truth', '/estimate', '/wheel_odom']


def pose(msg):
    from my_robot.recording import to_pose
    return np.array(to_pose(msg))


def new_plot():
    fig = Figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    return fig, FigureCanvasAgg(fig), ax


def map_picture(ax, grid):
    """The grid map as a picture: white free, black occupied, grey unknown."""
    x, y = grid.corner
    rows, columns = grid.l.shape
    return ax.imshow(1 - grid.probabilities(), cmap='gray', vmin=0, vmax=1, origin='lower',
                     extent=(x, x + columns * grid.cell, y, y + rows * grid.cell), interpolation='nearest')


def scan_points(p, msg):
    angles = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
    r = np.array(msg.ranges)
    ok = np.isfinite(r) & (r < msg.range_max)
    a = p[2] + angles[ok]
    return p[0] + r[ok] * np.cos(a), p[1] + r[ok] * np.sin(a)


def frames_08(folder, every=4):
    """The map grows from my filter's pose (/estimate) and the lidar."""
    from my_robot.grid_map import GridMap
    from my_robot.house import AREA
    grid = GridMap(*AREA)
    fig, canvas, ax = new_plot()
    picture = map_picture(ax, grid)
    path, = ax.plot([], [], color='tab:blue', linewidth=1.5, label='my pose (/estimate)')
    hits, = ax.plot([], [], '.', color='tab:red', markersize=2, label='this scan')
    robot, = ax.plot([], [], 'o', color='tab:blue', markersize=6)
    film.top_view(ax, VIEW)
    ax.legend(loc='lower right', fontsize=7, framealpha=0.9)
    label = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=9,
                    bbox=dict(facecolor='white', alpha=0.9, edgecolor='none'))
    ax.text(0.02, 0.02, 'left: Gazebo   right: my grid map, live', transform=ax.transAxes,
            fontsize=9, color='tab:blue', bbox=dict(facecolor='white', alpha=0.8, edgecolor='none'))
    estimate, poses, count, pictures, scans = None, [], 0, 0, 0
    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        for topic, msg in film.play(folder):
            if topic == '/estimate':
                estimate = pose(msg)
                poses.append(estimate[:2])
            elif topic == '/scan' and estimate is not None:
                angles = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
                grid.update(estimate, np.array(msg.ranges), angles)
                hits.set_data(*scan_points(estimate, msg))
                scans += 1
            elif topic == '/film/image' and poses:
                pictures += 1
                if pictures % every:
                    continue
                picture.set_data(1 - grid.probabilities())
                path.set_data(*np.array(poses).T)
                robot.set_data([poses[-1][0]], [poses[-1][1]])
                known = 100 * np.mean(grid.l != 0)
                label.set_text(f'{scans} scans: {known:.0f}% of the cells known')
                frames.write(np.hstack([film.picture(msg), film.figure_pixels(canvas)]).tobytes())
                count += 1
    print(f'{count} frames. {label.get_text()}')
    return 2 * W, H


def frames_09(folder, every=3, particles=6000):
    """My particle filter on the map of step 08: start anywhere, end in one place."""
    from my_robot.map_files import load_map
    from my_robot.particle_filter import ParticleFilter
    grid = load_map(os.path.join(film.REPO, '08_grid_maps', '4_project', 'ws08_solution', 'house'))
    pf = ParticleFilter(grid, particles=particles, seed=1)
    fig, canvas, ax = new_plot()
    map_picture(ax, grid)
    cloud, = ax.plot([], [], '.', color='tab:red', markersize=1.5, alpha=0.5, label=f'{particles} particles')
    truth, = ax.plot([], [], 's', color='tab:green', markersize=7, label='true pose')
    guess, = ax.plot([], [], 'o', color='tab:blue', markersize=7, label='my estimate')
    film.top_view(ax, VIEW)
    ax.legend(loc='lower right', fontsize=7, framealpha=0.9)
    label = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=9,
                    bbox=dict(facecolor='white', alpha=0.9, edgecolor='none'))
    ax.text(0.02, 0.02, 'left: Gazebo   right: my particle filter, start: no idea', transform=ax.transAxes,
            fontsize=9, color='tab:blue', bbox=dict(facecolor='white', alpha=0.8, edgecolor='none'))
    now = last = true = None
    count, pictures, scans = 0, 0, 0
    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        for topic, msg in film.play(folder):
            if topic == '/estimate':
                now = pose(msg)
            elif topic == '/ground_truth':
                true = pose(msg)
            elif topic == '/scan' and now is not None:
                if last is not None:
                    pf.predict(last, now)
                last = now
                pf.correct(np.array(msg.ranges), msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges)))
                scans += 1
            elif topic == '/film/image' and true is not None:
                pictures += 1
                if (not scans and count) or (pictures % every and scans > 30):  # first seconds: every picture
                    continue
                cloud.set_data(*pf.poses[:, :2].T)
                best = pf.estimate()
                truth.set_data([true[0]], [true[1]])
                guess.set_data([best[0]], [best[1]])
                spread = np.hypot(*pf.poses[:, :2].std(0))
                label.set_text('start: particles everywhere' if not scans else f'scan {scans}: cloud {spread:.2f} m wide, '
                               f'error {np.hypot(*(best[:2] - true[:2])):.2f} m')
                hold = 12 if not scans else 1
                frames.write(np.hstack([film.picture(msg), film.figure_pixels(canvas)]).tobytes() * hold)
                count += hold
    print(f'{count} frames. {label.get_text()}')
    return 2 * W, H


def frames_13(folder, every=4):
    """My SLAM on wheels only: scan matching and loop closing repair what the wheels get wrong."""
    from my_robot.grid_map import GridMap
    from my_robot.house import AREA
    from my_robot.my_slam import MySlam
    slam, grid = MySlam(), GridMap(*AREA)
    fig, canvas, ax = new_plot()
    picture = map_picture(ax, grid)
    wheels_line, = ax.plot([], [], color='tab:red', linewidth=1, label='wheels only')
    graph, = ax.plot([], [], '.-', color='tab:blue', linewidth=1, markersize=3, label='my SLAM: graph poses')
    loop_lines, = ax.plot([], [], color='tab:orange', linewidth=0.8, alpha=0.7, label='loop links')
    film.top_view(ax, VIEW)
    ax.legend(loc='lower right', fontsize=7, framealpha=0.9)
    label = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=9,
                    bbox=dict(facecolor='white', alpha=0.9, edgecolor='none'))
    ax.text(0.02, 0.02, 'left: Gazebo   right: my SLAM, from the wheels only', transform=ax.transAxes,
            fontsize=9, color='tab:blue', bbox=dict(facecolor='white', alpha=0.8, edgecolor='none'))
    wheels, scans, true = None, [], None
    wheel_path, count, pictures, flash = [], 0, 0, 0
    with open(os.path.join(folder, 'frames.rgb'), 'wb') as frames:
        for topic, msg in film.play(folder):
            if topic == '/wheel_odom':
                wheels = pose(msg)
                wheel_path.append(wheels[:2])
            elif topic == '/ground_truth':
                true = pose(msg)
            elif topic == '/scan' and wheels is not None:
                ranges = np.array(msg.ranges)
                angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
                loops = slam.loops
                if slam.add(wheels, ranges, angles):
                    scans.append(ranges)
                    if slam.loops > loops:  # the old poses moved: draw the whole map again
                        grid = GridMap(*AREA)
                        for p, old in zip(slam.poses, scans):
                            grid.update(p, old, angles)
                        flash = 4
                    else:
                        grid.update(slam.poses[-1], ranges, angles)
            elif topic == '/film/image' and len(slam.poses) and true is not None:
                pictures += 1
                if pictures % every and not flash:
                    continue
                picture.set_data(1 - grid.probabilities())
                wheels_line.set_data(*np.array(wheel_path).T)
                graph.set_data(*slam.poses[:, :2].T)
                ends = [(slam.poses[i, :2], slam.poses[j, :2]) for i, j, *_, loop in slam.links if loop]
                xy = [np.r_[a[0], b[0], np.nan] for a, b in ends], [np.r_[a[1], b[1], np.nan] for a, b in ends]
                loop_lines.set_data(np.ravel(xy[0]), np.ravel(xy[1]))
                here = slam.where(wheels)
                text = (f'{len(slam.poses)} poses, {slam.loops} loops closed.  error: wheels '
                        f'{np.hypot(*(wheels[:2] - true[:2])):.2f} m, my SLAM {np.hypot(*(here[:2] - true[:2])):.2f} m')
                label.set_text(('LOOP CLOSED: the whole path is repaired\n' if flash else '') + text)
                flash = max(0, flash - 1)
                frames.write(np.hstack([film.picture(msg), film.figure_pixels(canvas)]).tobytes())
                count += 1
    print(f'{count} frames. {label.get_text()}')
    return 2 * W, H


STEPS = {'08': ('house_map.gif', frames_08), '09': ('particles.gif', frames_09),
         '13': ('my_slam.gif', frames_13)}


def main():
    step = sys.argv[1]
    gif, make_frames = STEPS[step]
    folder = glob.glob(os.path.join(film.REPO, f'{step}_*'))[0]
    film.run('house.sdf', film.top_camera(VIEW), TOPICS, 'drive_path', make_frames,
             os.path.join(folder, '4_project', 'images', gif))


if __name__ == '__main__':
    main()
