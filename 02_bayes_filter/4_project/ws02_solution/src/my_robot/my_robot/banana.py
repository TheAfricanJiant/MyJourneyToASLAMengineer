"""First pass noise against the motion model: 1000 robots, same motion. No Gazebo needed."""
import matplotlib
import numpy as np

from my_robot.motion_model import sample_motion

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

STEPS = 80
OLD_GROWTH = 0.033  # first pass, script 7: sigma += 0.33 cells every step (1 cell = 0.1 m)


def main():
    rng = np.random.default_rng(2)
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), sharex=True, sharey=True)
    cases = [('Standing still for 80 steps', (0, 0, 0)), ('Driving 8 m in 80 steps', (0, 0.1, 0))]
    for ax, (title, motion) in zip(axes, cases):
        poses = np.zeros((1000, 3))
        for _ in range(STEPS):
            poses = np.array([sample_motion(p, motion, rng) for p in poses])
        ax.plot(poses[:, 0], poses[:, 1], '.', color='tab:blue', markersize=4, label='motion model: 1000 robots')
        ax.add_patch(plt.Circle((STEPS * motion[1], 0), STEPS * OLD_GROWTH, fill=False,
                                color='tab:red', linewidth=2, label='first pass: 1 sigma, no correction'))
        ax.plot(0, 0, 'k^', markersize=9, zorder=1, label='start')
        ax.set(title=title, xlabel='x [m]')
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
    axes[0].set_ylabel('y [m]')
    axes[0].legend(loc='upper right')
    axes[0].set(xlim=(-3, 11), ylim=(-5, 5))
    fig.tight_layout()
    fig.savefig('banana.png', dpi=120)
    print('Saved banana.png')


if __name__ == '__main__':
    main()
