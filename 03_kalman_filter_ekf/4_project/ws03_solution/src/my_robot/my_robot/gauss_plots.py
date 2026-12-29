"""Animations for gaussians.py and kalman_filter.py. No filter maths here. A helper: just import it.

Each make_... gets MY function, and returns (figure, update, number of frames, frames per second).
play() shows it live, or saves a GIF when there is no screen.
"""
import os

import matplotlib
import numpy as np

LIVE = bool(os.environ.get('DISPLAY'))
matplotlib.use('TkAgg' if LIVE else 'Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

CHI2_95 = 5.99


def bell(x, mu, var):
    return np.exp(-0.5 * (x - mu) ** 2 / var) / np.sqrt(2 * np.pi * var)


def ellipse(mu, sigma):
    values, vectors = np.linalg.eigh(np.asarray(sigma)[:2, :2])
    a = np.linspace(0, 2 * np.pi, 60)
    return np.asarray(mu)[:2, None] + vectors @ (np.sqrt(CHI2_95 * np.maximum(values, 0))[:, None]
                                                 * np.array([np.cos(a), np.sin(a)]))


def note(ax, text, color='black', y=0.97):
    return ax.text(0.02, y, text, transform=ax.transAxes, va='top', fontsize=9, color=color,
                   family='monospace', bbox=dict(facecolor='white', alpha=0.85, edgecolor='none'))


def play(made, name):
    fig, update, frames, fps = made
    animation = FuncAnimation(fig, update, frames=frames, interval=1000 / fps, repeat=LIVE)
    if LIVE:
        plt.show()
    else:
        animation.save(f'{name}.gif', writer=PillowWriter(fps=fps))
        print(f'No screen: saved {name}.gif')


def make_multiply(multiply):
    """Belief and sensor: two bell curves. My multiply() gives the green one."""
    x = np.linspace(-6, 9, 600)
    fig, ax = plt.subplots(figsize=(9, 4.5))
    prior, = ax.plot(x, bell(x, 0, 4), color='tab:blue', linewidth=2, label='my belief: mean 0, variance 4')
    sensor, = ax.plot([], [], color='tab:orange', linewidth=2, label='the sensor says')
    mine, = ax.plot([], [], color='tab:green', linewidth=3, label='my multiply(): the new belief')
    brute, = ax.plot([], [], ':', color='black', linewidth=1.5,
                     label='check: the two curves multiplied point by point')
    ax.set(xlim=(-6, 9), ylim=(0, 0.75), xlabel='x [m]', yticks=[])
    ax.legend(loc='upper right', fontsize=8)
    text = note(ax, '')
    ax.set_title('Correct = multiply two bell curves  (Murphy eqs 108-110, lecture 4 slide 16)',
                 loc='left', fontsize=10)
    means = np.r_[np.linspace(-4, 6, 50), np.full(40, 6.0)]
    variances = np.r_[np.full(50, 1.0), np.geomspace(1.0, 0.05, 20), np.geomspace(0.05, 12, 20)]

    def update(k):
        mu2, var2 = means[k], variances[k]
        mu, var = multiply(0.0, 4.0, mu2, var2)
        both = bell(x, 0, 4) * bell(x, mu2, var2)
        sensor.set_data(x, bell(x, mu2, var2))
        mine.set_data(x, bell(x, mu, var))
        brute.set_data(x, both / (both.sum() * (x[1] - x[0])))
        text.set_text(f'sensor: mean {mu2:5.2f}  var {var2:5.2f}\n'
                      f'new:    mean {mu:5.2f}  var {var:5.2f}')
        return sensor, mine, brute, text

    return fig, update, len(means), 12


def make_transform(transform):
    """Position and speed. After dt seconds: position += speed * dt. My transform() gives the red ellipse."""
    rng = np.random.default_rng(0)
    mu, sigma = np.array([0.0, 1.0]), np.diag([0.1, 0.2])
    dots = rng.multivariate_normal(mu, sigma, 300)
    R = np.diag([0.05, 0.02])
    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.plot(*ellipse(mu, sigma), color='0.6', linewidth=1.5, label='start')
    moved = ax.scatter(*dots.T, s=6, color='tab:blue', alpha=0.5, label='300 samples, each moved by hand')
    mine, = ax.plot([], [], color='tab:red', linewidth=2.5, label='my transform(): 95% ellipse')
    ax.set(xlim=(-1.5, 6.5), ylim=(-0.8, 2.8), xlabel='position [m]', ylabel='speed [m/s]')
    ax.legend(loc='lower right', fontsize=8)
    text = note(ax, '')
    ax.set_title('Predict = push the Gaussian through A, then add noise R  (Murphy eq 105, slide 15)',
                 loc='left', fontsize=10)
    steps = np.r_[np.linspace(0, 3, 60), np.full(15, 3.0)]
    noise = rng.multivariate_normal([0, 0], R, len(dots))

    def update(k):
        dt = steps[k]
        A = np.array([[1, dt], [0, 1]])
        r = R * min(1, max(0, (k - 60) / 8))  # the noise comes at the end
        new_mu, new_sigma = transform(mu, sigma, A, R=r)
        moved.set_offsets(dots @ A.T + noise * np.sqrt(r.diagonal() / R.diagonal()))
        mine.set_data(*ellipse(new_mu, new_sigma))
        text.set_text(f'A = [[1, {dt:.1f}], [0, 1]]   (position += speed * {dt:.1f} s)'
                      + ('\n+ R: the motion is not perfect' if k > 60 else '')
                      + '\nfast samples go further: position and speed become linked')
        return moved, mine, text

    return fig, update, len(steps), 12


def make_condition(condition):
    """Robot x and pillar x, linked. I learn the robot x exactly: what about the pillar?"""
    mu, sigma = np.array([3.0, 2.0]), np.array([[1.0, 0.8], [0.8, 1.0]])  # (pillar, robot)
    fig, (ax, side) = plt.subplots(1, 2, figsize=(9, 4.5), gridspec_kw={'width_ratios': [1.4, 1]})
    e = ellipse(mu[::-1], sigma[::-1, ::-1])
    ax.plot(*e, color='tab:purple', linewidth=2, label='the joint belief (95%)')
    line = ax.axvline(0, color='tab:orange', linewidth=2, label='I learn: the robot is here')
    dot, = ax.plot([], [], 'o', color='tab:green', markersize=8)
    ax.set(xlim=(-1.5, 5.5), ylim=(-0.5, 6.5), xlabel='robot x [m]', ylabel='pillar x [m]')
    ax.legend(loc='upper left', fontsize=8)
    ax.set_aspect('equal')
    y = np.linspace(-0.5, 6.5, 400)
    side.plot(bell(y, mu[0], sigma[0, 0]), y, color='0.6', label='pillar before')
    mine, = side.plot([], [], color='tab:green', linewidth=3, label='my condition()')
    brute, = side.plot([], [], ':', color='black', label='check: slice of the 2D bell')
    side.set(xlim=(0, 1.0), ylim=(-0.5, 6.5), xticks=[], ylabel='pillar x [m]')
    side.legend(loc='upper right', fontsize=8)
    text = note(side, '', y=0.3)
    text.set_x(0.6)
    fig.suptitle('Condition: knowing the robot also moves the pillar  (Murphy eqs 68-69)', x=0.02,
                 ha='left', fontsize=10)
    values = np.r_[np.linspace(0.5, 3.8, 60), np.full(10, 3.8)]
    inverse = np.linalg.inv(sigma)

    def update(k):
        robot = values[k]
        m, v = condition(mu, sigma, robot)
        line.set_xdata([robot, robot])
        dot.set_data([robot], [m])
        mine.set_data(bell(y, m, v), y)
        d = np.array([y - mu[0], np.full_like(y, robot - mu[1])])
        slice_ = np.exp(-0.5 * np.sum(d * (inverse @ d), axis=0))
        brute.set_data(slice_ / (slice_.sum() * (y[1] - y[0])), y)
        text.set_text(f'robot  {robot:4.2f} m\npillar {m:4.2f} m\nvariance {v:.2f}\n(was 1.00)')
        return line, dot, mine, brute, text

    return fig, update, len(values), 12


def make_kalman(filters, truth, sensor, every):
    """filters: {name: (color, list of (mu, sigma) per step)}. sensor: measured (x, y) per step."""
    fig = plt.figure(figsize=(9, 4.8))
    ax = fig.add_axes([0.07, 0.1, 0.5, 0.85])
    ax.plot(*truth[:, :2].T, color='0.8', linewidth=6, label='true path')
    seen = ax.scatter([], [], s=25, marker='x', color='tab:orange', label=f'position sensor (every {every} steps)')
    drawn = {}
    for name, (color, _) in filters.items():
        drawn[name] = (ax.plot([], [], color=color, linewidth=1.8, label=name)[0],
                       ax.plot([], [], color=color, linewidth=1)[0])
    robot, = ax.plot([], [], 'o', color='0.3', markersize=6)
    every_point = np.vstack([truth[:, :2]] + [np.array([m[:2] for m, _ in log]) for _, log in filters.values()])
    low, high = every_point.min(0) - 0.7, every_point.max(0) + 0.7
    middle, half = (low + high) / 2, max(high[1] - low[1], 4.5) / 2  # at least 4.5 m high
    low[1], high[1] = middle[1] - half, middle[1] + half
    ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), xlabel='x [m]', ylabel='y [m]')
    ax.set_aspect('equal')
    ax.legend(loc='upper left', bbox_to_anchor=(1.03, 1), fontsize=9)
    text = fig.text(0.62, 0.5, '', va='top', fontsize=10, family='monospace')
    steps = range(0, len(truth), 2)

    def update(k):
        k = steps[k]
        rows = []
        for name, (color, log) in filters.items():
            mus = np.array([m for m, _ in log[:k + 1]])
            drawn[name][0].set_data(mus[:, 0], mus[:, 1])
            drawn[name][1].set_data(*ellipse(*log[k]))
            rows.append(f'{name}:\n   {np.hypot(*(mus[-1, :2] - truth[k, :2])):.2f} m off')
        robot.set_data([truth[k, 0]], [truth[k, 1]])
        seen.set_offsets(sensor[:k + 1:every])
        text.set_text(f'step {k}\n' + '\n'.join(rows))
        return text, robot, seen

    return fig, update, len(steps), 15
