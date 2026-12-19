"""A landmark seen at 5 m, with a very uncertain angle. Where is it in x and y? No robot needed."""
import matplotlib
import numpy as np

from my_robot.unscented import sigma_points

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def to_xy(p):
    return np.array([p[0] * np.cos(p[1]), p[0] * np.sin(p[1])])


def ring(mu, sigma):
    a = np.linspace(0, 2 * np.pi, 60)
    return mu[:, None] + 2 * np.linalg.cholesky(sigma) @ np.array([np.cos(a), np.sin(a)])


def main():
    mu, sigma = np.array([5.0, np.pi / 2]), np.diag([0.1 ** 2, 0.5 ** 2])  # range [m], bearing [rad]
    samples = np.array([to_xy(p) for p in np.random.default_rng(1).multivariate_normal(mu, sigma, 5000)])

    J = np.array([[np.cos(mu[1]), -mu[0] * np.sin(mu[1])], [np.sin(mu[1]), mu[0] * np.cos(mu[1])]])
    ekf = to_xy(mu), J @ sigma @ J.T

    points, w = sigma_points(mu, sigma)
    moved = np.array([to_xy(p) for p in points])
    mean = w @ moved
    unscented = mean, (moved - mean).T @ (w[:, None] * (moved - mean))

    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot(*samples.T, '.', color='0.8', markersize=2)
    truth = samples.mean(0), np.cov(samples.T)
    for (m, s), color, name in ((truth, 'k', 'truth (5000 samples)'), (ekf, 'tab:red', 'EKF: straight line'),
                                (unscented, 'tab:blue', 'unscented: 5 points')):
        ax.plot(*m, 'o', color=color)
        ax.plot(*ring(m, s), color=color, label=name)
        print(f'{name:22s} mean ({m[0]:5.2f}, {m[1]:5.2f})')
    ax.plot(*moved.T, 'x', color='tab:blue', markersize=9)
    ax.set(xlabel='x [m]', ylabel='y [m]', title='Range and bearing to x and y (rings: 2 sigma)')
    ax.axis('equal')
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig('unscented.png', dpi=110)
    print('Saved unscented.png')


if __name__ == '__main__':
    main()
