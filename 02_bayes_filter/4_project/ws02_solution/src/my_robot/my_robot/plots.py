"""All the drawing for corridor_filter.py. A helper: just import it."""
import os

import matplotlib
import numpy as np

from my_robot.corridor import DOOR_WIDTH, DOORS, LENGTH

LIVE = bool(os.environ.get('DISPLAY'))      # a screen: show the belief live
matplotlib.use('TkAgg' if LIVE else 'Agg')  # no screen: only save belief.png
import matplotlib.pyplot as plt  # noqa: E402


def draw_doors(ax, shade='0.88'):
    for door in DOORS:
        ax.axvspan(door - DOOR_WIDTH / 2, door + DOOR_WIDTH / 2, color=shade)


def make_plot(ax):
    """The doors in grey, then the belief (blue) and the true position (red)."""
    draw_doors(ax)
    truth = ax.axvline(0, color='tab:red', linewidth=2, label='true position')
    ax.set(xlim=(0, LENGTH), xlabel='position in the corridor [m]', ylabel='belief')
    ax.plot([], [], color='tab:blue', linewidth=6, alpha=0.6, label='belief')
    ax.legend(loc='lower right', bbox_to_anchor=(1, 1), ncol=2, frameon=False)
    return {'ax': ax, 'truth': truth, 'fill': None}


def show_belief(parts, positions, belief, true_x, steps):
    """Draw the newest belief. Small, so the filter misses no message."""
    ax = parts['ax']
    if parts['fill'] is not None:
        parts['fill'].remove()
    parts['fill'] = ax.fill_between(positions, belief, color='tab:blue', alpha=0.6)
    parts['truth'].set_xdata([true_x, true_x])
    ax.set_ylim(0, max(0.03, 1.15 * belief.max()))
    best = positions[belief.argmax()]
    ax.set_title(f'after {steps} steps: best guess {best:.2f} m, true {true_x:.2f} m'
                 if steps else 'start: no idea where I am', loc='left')


class BeliefPlot:
    """Live window while the node runs (if there is a screen), belief.png at the end.

    It only reads history, a list of (belief, true x), so the node just appends to it.
    """

    def __init__(self, node, positions, history):
        self.positions, self.history = positions, history
        if LIVE:
            self.fig, ax = plt.subplots(figsize=(9, 3.5))
            self.parts = make_plot(ax)
            self.fig.tight_layout()
            plt.show(block=False)
            node.create_timer(0.2, self.update)

    def update(self):
        if self.history:
            belief, true_x = self.history[-1]
            show_belief(self.parts, self.positions, belief, true_x, len(self.history) - 1)
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()

    def save(self):
        """Five moments of the run, one under the other."""
        if len(self.history) < 5:
            return
        rows = np.linspace(0, len(self.history) - 1, 5).astype(int)
        fig, axes = plt.subplots(5, 1, figsize=(8, 8), sharex=True)
        for ax, i in zip(axes, rows):
            belief, true_x = self.history[i]
            draw_doors(ax, '0.9')
            ax.fill_between(self.positions, belief, color='tab:blue', alpha=0.6)
            ax.axvline(true_x, color='tab:red', linewidth=2)
            ax.set_ylim(0, max(0.03, 1.15 * belief.max()))
            ax.set_title(f'after {i} steps' if i else 'start: no idea', loc='left', fontsize=10)
            ax.set_ylabel('belief')
        axes[-1].set_xlabel('position in the corridor [m]    '
                            '(blue: belief, red: true position, grey: doors)')
        fig.tight_layout()
        fig.savefig('belief.png', dpi=120)
        print('Saved belief.png')
