"""Pictures and numbers about a run. No filter maths here. A helper: just import it."""
import os

import matplotlib
import numpy as np

LIVE = bool(os.environ.get('DISPLAY'))      # a screen: show the run live
matplotlib.use('TkAgg' if LIVE else 'Agg')  # no screen: only save the picture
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


def make_track(ax, name='EKF', known=True, blind=True):
    """Empty top view: pillars, and one line each for truth, odometry and my filter.
    known=False (SLAM): the robot is not told where the pillars are; it draws its own map."""
    for number, p in PILLARS.items():
        if known:
            ax.plot(*p, 'o', color='tab:orange', markersize=12)
            ax.annotate(str(number), p, ha='center', va='center', fontsize=7)
        else:
            ax.plot(*p, '+', color='0.3', markersize=11, markeredgewidth=2)
    parts = {
        'truth': ax.plot([], [], color='0.6', linewidth=6, label='true path')[0],
        'odom': ax.plot([], [], color='tab:red', label='noisy odometry')[0],
        'mine': ax.plot([], [], color='tab:blue', label=name)[0],
        'ellipse': ax.plot([], [], color='tab:blue', linewidth=1.5)[0],
        'rays': ax.plot([], [], color='tab:green', linewidth=1, label='pillars I see')[0],
        'map': ax.plot([], [], color='tab:purple', linewidth=1.2)[0],
        'ax': ax, 'name': name, 'label': None, 'blind': blind}  # label: a text to write the title into
    if not known:
        parts['map'].set_label('my map: pillars, 95%')
        ax.plot([], [], '+', color='0.3', label='true pillars (not told)')
    ax.set(xlim=(-2, 10), ylim=(-2.2, 7), xlabel='x [m]', ylabel='y [m]')
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=4, fontsize=8, frameon=False)
    return parts


def show_track(parts, log, seen=(), grow=1.0, landmarks=()):
    """Move the lines to the newest log. seen: pillar numbers in the last reading.
    grow: draw the ellipse bigger than it is, so a small one can be seen.
    landmarks: SLAM only, my map as a list of (mu, sigma) of each pillar."""
    if not log:
        return
    rings = [np.c_[ellipse(np.asarray(m), np.asarray(s)), [np.nan, np.nan]] for m, s in landmarks]
    parts['map'].set_data(*(np.hstack(rings) if rings else ([], [])))
    truth, odom, mu = (np.array([row[i] for row in log]) for i in range(3))
    parts['truth'].set_data(*truth[:, :2].T)
    parts['odom'].set_data(*odom[:, :2].T)
    parts['mine'].set_data(*mu[:, :2].T)
    m, s = log[-1][2], log[-1][3]
    parts['ellipse'].set_data(*ellipse(m, grow ** 2 * s))
    rays = [[truth[-1][0], PILLARS[n][0], np.nan] for n in seen], [[truth[-1][1], PILLARS[n][1], np.nan] for n in seen]
    parts['rays'].set_data(np.ravel(rays[0]), np.ravel(rays[1]))
    error = lambda a: np.hypot(*(a[-1] - truth[-1])[:2])
    blind = '   (sensor off)' if parts['blind'] and len(log) in BLIND_STEPS else ''
    title = (f'step {len(log)}: error odometry {error(odom):.2f} m, '
                          f'{parts["name"]} {error(mu):.2f} m{blind}')
    if parts['label'] is None:
        parts['ax'].set_title(title, loc='left', fontsize=10)
    else:
        parts['label'].set_text(title)


class TrackPlot:
    """Live window while the node runs, if there is a screen. Reads the node's log."""

    def __init__(self, node, log, name='EKF', known=True, blind=True):
        self.log, self.seen, self.landmarks = log, [], []
        if LIVE:
            self.fig, ax = plt.subplots(figsize=(7, 6))
            self.parts = make_track(ax, name, known, blind)
            self.fig.tight_layout()
            plt.show(block=False)
            node.create_timer(0.2, self.update)

    def update(self):
        show_track(self.parts, self.log, self.seen, landmarks=self.landmarks)
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
