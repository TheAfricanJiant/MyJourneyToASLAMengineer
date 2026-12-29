"""Shared parts of the explainer animations (misc/draw_*.py). No ROS.

    gif = Gif(fig)          # a matplotlib Figure
    for ...:
        ... draw ...
        gif.add()           # or gif.add(5): hold this picture for 5 frames
    gif.save(path)
"""
import os
import subprocess
import sys
import tempfile

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def use_step(step_folder):
    """Import my_robot from a step's finished version, so a picture uses the real code."""
    package = os.path.join(REPO, step_folder, '4_project', f'ws{step_folder[:2]}_solution', 'src',
                           'my_robot')
    sys.path.insert(0, package)


class Gif:
    def __init__(self, fig, fps=10):
        self.canvas = FigureCanvasAgg(fig)
        self.fps = fps
        self.folder = tempfile.mkdtemp()
        self.raw = open(os.path.join(self.folder, 'frames.rgb'), 'wb')
        self.count = 0

    def add(self, hold=1):
        self.canvas.draw()
        pixels = np.asarray(self.canvas.buffer_rgba())[:, :, :3].tobytes()
        for _ in range(hold):
            self.raw.write(pixels)
        self.count += hold

    def discard(self):
        """A trial run: throw the frames away."""
        self.raw.close()
        os.remove(self.raw.name)
        os.rmdir(self.folder)

    def save(self, out, width=900, colors=64):
        self.raw.close()
        w, h = self.canvas.get_width_height()
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                        '-s', f'{w}x{h}', '-r', str(self.fps), '-i', self.raw.name, '-vf',
                        f'scale={width}:-1:flags=lanczos,split[a][b];'
                        f'[a]palettegen=max_colors={colors}[p];[b][p]paletteuse=dither=none',
                        out], check=True)
        os.remove(self.raw.name)
        os.rmdir(self.folder)
        print(f'Saved {out} ({os.path.getsize(out) / 1e6:.1f} MB, {self.count} frames)')


LAP = [(8, 0), (8, 5), (0, 5), (0, 0), (2.5, 0)]  # the lap of drive_path.py, pillar world


def pillar_lap(slam, rng, step=0.2):
    """Drive a made-up lap through the pillar world with any SLAM filter (predict, correct).

    Yields (k, true pose, seen) after each step; seen: rows of (number, range, bearing).
    Call use_step(...) first: this uses that step's models, noise and pillars.
    """
    from my_robot.geometry import normalize_angle
    from my_robot.models import h
    from my_robot.motion_model import noise_sizes
    from my_robot.world import MAX_RANGE, PILLARS, SIGMA_BEARING, SIGMA_RANGE

    poses, here = [], np.zeros(2)
    for corner in LAP:
        corner = np.array(corner, float)
        heading = np.arctan2(*(corner - here)[::-1])
        while np.hypot(*(corner - here)) > 0.6 * step:  # stop at the step nearest the corner
            here = here + step * np.array([np.cos(heading), np.sin(heading)])
            poses.append(np.array([*here, heading]))
    truth = np.zeros(3)
    for k, new in enumerate(poses):
        r1 = normalize_angle(np.arctan2(*(new[:2] - truth[:2])[::-1]) - truth[2])
        motion = np.array([r1, np.hypot(*(new[:2] - truth[:2])), normalize_angle(new[2] - truth[2] - r1)])
        slam.predict(rng.normal(motion, np.array(noise_sizes(*motion))))  # what the wheels say
        truth = new
        seen = [[n, *(h(truth, p) + rng.normal(0, [SIGMA_RANGE, SIGMA_BEARING]))]
                for n, p in PILLARS.items() if h(truth, p)[0] < MAX_RANGE]
        slam.correct(np.array(seen))
        yield k, truth, seen
