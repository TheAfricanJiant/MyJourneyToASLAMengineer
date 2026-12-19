"""Pictures and numbers about a run. No filter maths here."""
import matplotlib
import numpy as np

matplotlib.use('Agg')  # draw to a file, no window
import matplotlib.pyplot as plt  # noqa: E402

from my_robot.world import BLIND_STEPS, PILLARS  # noqa: E402

CHI2_95 = 5.99  # 95% limit for two numbers (x and y)


def ellipse(mu, sigma):
    """Points on the 95% ellipse of a 2D Gaussian."""
    values, vectors = np.linalg.eigh(sigma[:2, :2])
    a = np.linspace(0, 2 * np.pi, 40)
    circle = np.array([np.cos(a), np.sin(a)])
    return (mu[:2, None] + vectors @ (np.sqrt(CHI2_95 * np.maximum(values, 0))[:, None] * circle))


def summary(log):
    """log: list of (true pose, odometry pose, mu, sigma)"""
    truth, odom, mu = (np.array([row[i] for row in log]) for i in range(3))
    rms = lambda a: np.sqrt(np.mean(np.sum((a[:, :2] - truth[:, :2]) ** 2, axis=1)))
    inside = [(m[:2] - t[:2]) @ np.linalg.solve(s[:2, :2], m[:2] - t[:2]) < CHI2_95 for t, _, m, s in log[5:]]
    return rms(odom), rms(mu), 100 * np.mean(inside)


def plot_run(log, name, filename, blind=True):
    truth, odom, mu = (np.array([row[i] for row in log]) for i in range(3))
    fig, (a, b) = plt.subplots(1, 2, figsize=(13, 5), gridspec_kw={'width_ratios': [1.3, 1]})
    a.plot(*truth[:, :2].T, color='0.6', linewidth=6, label='true path')
    a.plot(*odom[:, :2].T, color='tab:red', label='noisy odometry')
    a.plot(*mu[:, :2].T, color='tab:blue', label=name)
    for t, _, m, s in log[::10]:
        a.plot(*ellipse(m, s), color='tab:blue', linewidth=0.8)
    for number, p in PILLARS.items():
        a.plot(*p, 'o', color='tab:orange', markersize=10)
        a.annotate(str(number), p, ha='center', va='center', fontsize=7)
    a.set(xlabel='x [m]', ylabel='y [m]')
    a.axis('equal')
    a.legend(fontsize=8)
    b.plot(np.hypot(*(odom - truth)[:, :2].T), color='tab:red', label='error of the odometry')
    b.plot(np.hypot(*(mu - truth)[:, :2].T), color='tab:blue', label=f'error of the {name}')
    b.plot([np.sqrt(CHI2_95 * np.linalg.eigvalsh(s[:2, :2])[-1]) for *_, s in log], '--', color='tab:blue',
           label='95% ellipse, longest radius')
    if blind and len(log) > BLIND_STEPS[0]:
        b.axvspan(BLIND_STEPS[0], BLIND_STEPS[-1], color='0.9', label='sensor off')
    b.set(xlabel='step', ylabel='[m]')
    b.legend(fontsize=8)
    for ax in (a, b):
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(filename, dpi=110)
    print('Saved', filename)


def plot_map(log, before, after, filename):
    """The map just before and just after the robot recognizes an old pillar."""
    truth, odom, mu = (np.array([row[i] for row in log]) for i in range(3))
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.5), sharex=True, sharey=True)
    for ax, (m, s, seen), title in zip(axes, (before, after), ('just before closing the loop', 'at the end')):
        ax.plot(*truth[:, :2].T, color='0.75', linewidth=5, label='true path')
        ax.plot(*odom[:, :2].T, color='tab:red', linewidth=0.8, label='noisy odometry')
        for p in PILLARS.values():
            ax.plot(*p, 'k+', markersize=11, markeredgewidth=2)
        for number in seen:
            i = slice(1 + 2 * number, 3 + 2 * number)
            ax.plot(*m[i], 'o', color='tab:blue', markersize=5)
            ax.plot(*ellipse(m[i], s[i, i]), color='tab:blue')
        ax.plot(*m[:2], '^', color='tab:green', markersize=9, label='robot (SLAM)')
        ax.plot(*ellipse(m[:2], s[:2, :2]), color='tab:green')
        ax.set(title=title, xlabel='x [m]')
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
    axes[0].set_ylabel('y [m]')
    axes[0].plot([], [], 'k+', label='true pillars')
    axes[0].plot([], [], 'o-', color='tab:blue', label='my map, 95% ellipses')
    axes[0].set(xlim=(-3, 11), ylim=(-3, 8))
    axes[0].legend(fontsize=8, loc='center')
    fig.tight_layout()
    fig.savefig(filename, dpi=110)
    print('Saved', filename)
