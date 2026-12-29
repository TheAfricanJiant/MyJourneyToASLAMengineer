"""Step 03 explainers: the GIFs of gauss_demo, made from the finished code.

The same animations the student sees with  ros2 run my_robot gauss_demo NAME,
saved for the guide. No ROS.

    python3 misc/draw_gaussians.py            all five
    python3 misc/draw_gaussians.py turn       only one

Writes 03_kalman_filter_ekf/4_project/images/gauss_NAME.gif.
"""
import os
import sys

os.environ.pop('DISPLAY', None)  # no windows
import explain  # noqa: E402

explain.use_step('03_kalman_filter_ekf')
from my_robot import gauss_demo  # noqa: E402

NAMES = ['multiply', 'transform', 'condition', 'straight', 'turn']


def main():
    for name in sys.argv[1:] or NAMES:
        fig, update, frames, fps = gauss_demo.make(name)
        gif = explain.Gif(fig, fps=fps)
        for k in range(frames):
            update(k)
            gif.add(hold=10 if k == frames - 1 else 1)
        gif.save(os.path.join(explain.REPO, '03_kalman_filter_ekf', '4_project', 'images', f'gauss_{name}.gif'))


if __name__ == '__main__':
    main()
