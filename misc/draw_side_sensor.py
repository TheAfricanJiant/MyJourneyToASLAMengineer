"""Animate step 02's side sensor from the top, without ROS:  python3 misc/draw_side_sensor.py

1. A full lidar (like step 08) sends beams all around.
2. Mine sends only 5 beams, to the left, very close together (the URDF says so).
3. door_sensor.py keeps only the middle beam: far away = door, then it adds sheet 2's noise.
Writes 02_bayes_filter/4_project/images/side_sensor.gif.
"""
import os
import subprocess
import tempfile

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, '02_bayes_filter', '4_project', 'images', 'side_sensor.gif')

# Same numbers as worlds/corridor.sdf, corridor.py, the URDF and door_sensor.py
WALLS = [(0.0, 1.6), (2.4, 3.1), (3.9, 6.6), (7.4, 10.0)]  # wall pieces along x; gaps are doors
WALL_Y = 0.60            # the wall's face
SENSOR_Y = 0.08          # sensor sits 8 cm left of the robot's centre
ANGLES = np.linspace(-0.03, 0.03, 5)  # the 5 beams [rad], around "straight left"
MAX_RANGE = 4.0
THRESHOLD = 1.0          # WALL_IS_CLOSER_THAN
P_DOOR_AT_DOOR, P_DOOR_AT_WALL = 0.7, 0.2
WIDER = 8                # the fan is drawn 8x wider, or the 5 beams look like one line


def cast(x, angle):
    """Distance along one beam from the sensor at (x, SENSOR_Y), angle 0 = straight left."""
    direction = np.pi / 2 + angle
    dy = np.sin(direction)
    if dy > 1e-6:
        d = (WALL_Y - SENSOR_Y) / dy
        hit_x = x + d * np.cos(direction)
        if any(a <= hit_x <= b for a, b in WALLS) and d <= MAX_RANGE:
            return d
    return np.inf  # nothing hit: what Gazebo sends too


def main():
    fig = Figure(figsize=(9.6, 5.4), dpi=100)
    canvas = FigureCanvasAgg(fig)
    top = fig.add_axes([0.04, 0.47, 0.92, 0.45])
    bars = fig.add_axes([0.07, 0.08, 0.38, 0.28])
    words = fig.add_axes([0.52, 0.04, 0.46, 0.36])
    rng = np.random.default_rng(3)

    intro, fan = 25, 25
    xs = np.arange(0.5, 9.5, 0.06)
    frames = [('full', 0.5)] * intro + [('fan', 0.5)] * fan + [('drive', x) for x in xs]
    says = None
    folder = tempfile.mkdtemp()
    raw = os.path.join(folder, 'frames.rgb')
    with open(raw, 'wb') as out:
        for i, (stage, x) in enumerate(frames):
            for ax in (top, bars, words):
                ax.clear()
            # --- top view: corridor, robot, beams
            for a, b in WALLS:
                top.fill_between([a, b], WALL_Y, WALL_Y + 0.1, color='0.45')
            for door in (2.0, 3.5, 7.0):
                top.text(door, WALL_Y + 0.25, 'door', ha='center', fontsize=9, color='0.4')
            top.add_patch(Rectangle(
                (x - 0.15, -0.1), 0.3, 0.2, color='tab:blue'))
            top.plot(x, SENSOR_Y, 's', color='tab:red', markersize=5)
            if stage == 'full':
                for a in np.radians(np.arange(0, 360, 4)):
                    d = cast(x, a - np.pi / 2) if 0 < a < np.pi else MAX_RANGE
                    d = min(d, 1.2)  # drawn short, the view is small
                    top.plot([x, x + d * np.cos(a)], [SENSOR_Y, SENSOR_Y + d * np.sin(a)],
                             color='tab:orange', linewidth=0.6, alpha=0.6)
                title = 'A full lidar (step 08) sends beams all around: one distance for each'
            else:
                for k, angle in enumerate(ANGLES):
                    d = cast(x, angle)
                    shown = min(d, 1.4)
                    a = np.pi / 2 + WIDER * angle
                    middle = k == 2
                    color = 'tab:red' if middle and stage == 'drive' else 'tab:orange'
                    top.plot([x, x + shown * np.cos(a)], [SENSOR_Y, SENSOR_Y + shown * np.sin(a)],
                             color=color, linewidth=2.2 if middle else 1.2,
                             linestyle='-' if np.isfinite(d) else '--')
                title = ('Mine is set in the URDF: only 5 beams, to the left, ±0.03 rad (drawn 8× wider)'
                         if stage == 'fan' else 'door_sensor.py keeps only the middle beam: ranges[2]')
            top.set(xlim=(-0.2, 10.2), ylim=(-0.35, 1.45), title=title)
            top.set_aspect('equal')
            top.set_yticks([])
            top.set_xlabel('x [m] along the corridor', fontsize=9)

            # --- what the sensor returns: msg.ranges
            ranges = [cast(x, a) for a in ANGLES] if stage != 'full' else []
            if ranges:
                heights = [r if np.isfinite(r) else MAX_RANGE for r in ranges]
                colors = ['tab:red' if k == 2 and stage == 'drive' else 'tab:orange' for k in range(5)]
                bars.bar(range(5), heights, color=colors)
                for k, r in enumerate(ranges):
                    bars.text(k, heights[k] + 0.1, f'{r:.2f}' if np.isfinite(r) else 'inf',
                              ha='center', fontsize=8)
                bars.axhline(THRESHOLD, color='k', linestyle=':', linewidth=1)
                bars.text(4.6, THRESHOLD + 0.1, '1 m', fontsize=8, ha='right')
                bars.set(ylim=(0, 4.9), xlim=(-0.6, 4.6), xticks=range(5),
                         xticklabels=[f'[{k}]' for k in range(5)], ylabel='distance [m]')
                bars.set_title('msg.ranges: the 5 distances it returns', fontsize=10)
            else:  # the full lidar: one bar per beam, all around
                full = [cast(x, a - np.pi / 2) if 0 < a < np.pi else np.inf
                        for a in np.radians(np.arange(0, 360, 4))]
                bars.bar(range(90), [min(d, MAX_RANGE) for d in full], color='tab:orange', width=0.8)
                bars.set(ylim=(0, 4.9), xlim=(-1, 90), xticks=[0, 45, 89],
                         xticklabels=['[0]', '[45]', '[89]'], ylabel='distance [m]')
                bars.set_title('msg.ranges of a full lidar: 90 distances', fontsize=10)

            # --- the decision
            words.axis('off')
            if stage == 'drive':
                d = ranges[2]
                really = d > THRESHOLD
                if i % 3 == 0 or says is None:  # a new reading every few frames
                    says = rng.random() < (P_DOOR_AT_DOOR if really else P_DOOR_AT_WALL)
                lines = [('distance = ranges[2] = ' + (f'{d:.2f} m' if np.isfinite(d) else 'inf'), 'k'),
                         (('> 1 m: really a door' if really else '< 1 m: really a wall'), 'k'),
                         (f'Add sheet 2 noise: say "door" with p = {0.7 if really else 0.2}', '0.35'),
                         ('/door = ' + ('True  (door)' if says else 'False  (wall)'),
                          'tab:green' if says == really else 'tab:red')]
                for k, (text, color) in enumerate(lines):
                    words.text(0, 0.85 - 0.24 * k, text, fontsize=12 if k == 3 else 11, color=color,
                               weight='bold' if k == 3 else 'normal', transform=words.transAxes)
                words.text(0, -0.08, 'red /door = the sensor lied (it is meant to, sometimes)',
                           fontsize=8, color='0.4', transform=words.transAxes)
            canvas.draw()
            out.write(np.asarray(canvas.buffer_rgba())[:, :, :3].tobytes())
    w, h = canvas.get_width_height()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                    '-s', f'{w}x{h}', '-r', '10', '-i', raw, '-vf',
                    'scale=900:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=64[p];'
                    '[b][p]paletteuse=dither=none', OUT], check=True)
    os.remove(raw)
    os.rmdir(folder)
    print(f'Saved {OUT} ({os.path.getsize(OUT) / 1e6:.1f} MB, {len(frames)} frames)')


if __name__ == '__main__':
    main()
