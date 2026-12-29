"""Step 09 explainer: the particle filter on the corridor of step 02, one phase at a time.

predict: every particle drives with its own noise. weight: the door sensor says door or
wall, particles that agree get big. resample: the real low variance wheel of
particle_filter.py copies the big ones and drops the small ones. No ROS.

    python3 misc/draw_particles_1d.py

Writes 09_particle_filter/4_project/images/particles_1d.gif.
"""
import os
import sys
from types import SimpleNamespace

import numpy as np
from matplotlib.figure import Figure

import explain

explain.use_step('09_particle_filter')
from my_robot.particle_filter import ParticleFilter  # noqa: E402

sys.path.insert(0, os.path.join(explain.REPO, '02_bayes_filter', '4_project', 'ws02_solution', 'src', 'my_robot'))
sys.modules.pop('my_robot', None)
from my_robot.corridor import DOOR_WIDTH, DOORS, LENGTH, at_door, likelihood  # noqa: E402

OUT = os.path.join(explain.REPO, '09_particle_filter', '4_project', 'images', 'particles_1d.gif')
N, MOVE, NOISE = 150, 0.5, 0.1  # particles, metres per step, noise of each move


def main(seed=9, save=True):
    rng = np.random.default_rng(seed)
    particles = rng.uniform(0, LENGTH, N)
    weights = np.ones(N) / N
    true_x = 1.2
    fig = Figure(figsize=(11, 3.6), dpi=100)
    gif = explain.Gif(fig, fps=3)
    ax = fig.add_axes([0.03, 0.22, 0.65, 0.62])
    words = fig.add_axes([0.71, 0.05, 0.28, 0.9])

    def draw(phase, text, door=None, hold=2):
        ax.clear()
        for d in DOORS:
            ax.axvspan(d - DOOR_WIDTH / 2, d + DOOR_WIDTH / 2, color='0.88')
        sizes = 6 + 60 * N * weights ** 1.5 * N ** 0.5  # equal weights: small dots
        ax.scatter(particles, np.full(N, 0.5), s=sizes, color='tab:red', alpha=0.5, edgecolor='none')
        ax.plot(true_x, 0.15, '^', color='tab:green', markersize=12)
        ax.text(true_x, -0.1, 'true robot', ha='center', fontsize=8, color='tab:green')
        if door is not None:
            ax.text(true_x, 0.95, 'sensor: DOOR' if door else 'sensor: wall', ha='center', fontsize=10,
                    weight='bold', color='tab:blue')
        ax.set(xlim=(0, LENGTH), ylim=(-0.2, 1.1), yticks=[], xlabel='position in the corridor [m]')
        best = np.average(particles, weights=weights)
        ax.set_title(f'{phase}', loc='left', fontsize=12, weight='bold')
        words.clear()
        words.axis('off')
        words.text(0, 0.95, text, fontsize=10, va='top', wrap=True)
        words.text(0, 0.12, f'{N} particles. grey: doors.\ndot size = weight', fontsize=8, color='0.4', va='top')
        gif.add(hold)

    draw('start', 'No idea where I am:\nparticles everywhere,\nall the same weight.', hold=4)
    for step in range(12):
        true_x += MOVE
        particles = particles + MOVE + rng.normal(0, NOISE, N)
        out = (particles < 0) | (particles > LENGTH)  # left the corridor: try a random place
        particles[out] = rng.uniform(0, LENGTH, out.sum())
        draw('1. predict', 'Every particle drives 0.5 m,\neach with its own noise.\n\nparticle_filter.py: predict()')
        door = bool(at_door(true_x)) if rng.random() < 0.8 else not bool(at_door(true_x))
        weights = likelihood(door, particles)
        weights = weights / weights.sum()
        draw('2. weight', ('The sensor says door.\nParticles at a door get big,\nthe others small.' if door else
                           'The sensor says wall.\nParticles at a wall get big.') +
             '\n\nparticle_filter.py: weights()', door)
        pf = SimpleNamespace(rng=rng, poses=particles)
        ParticleFilter.resample(pf, weights)  # the real low variance wheel
        particles = pf.poses
        weights = np.ones(N) / N
        draw('3. resample', 'Big particles are copied,\nsmall ones disappear.\nAll weights equal again.\n\n'
             'particle_filter.py: resample()')
    gif.save(OUT) if save else gif.discard()
    return abs(np.mean(particles) - true_x), np.std(particles)


if __name__ == '__main__':
    main()
