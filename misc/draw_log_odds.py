"""Step 08 explainer: one lidar beam, 12 cells, the log-odds sums of grid_map.py.

Every scan: cells the beam passes get log_odds(P_FREE) added, the cell where it ends
gets log_odds(P_HIT). For a few scans a person stands in the beam: the map changes its
mind, and changes it back when the person leaves. Uses the real numbers, no ROS.

    python3 misc/draw_log_odds.py

Writes 08_grid_maps/4_project/images/log_odds.gif.
"""
import os

import numpy as np
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle

import explain

explain.use_step('08_grid_maps')
from my_robot.grid_map import P_FREE, P_HIT, log_odds, probability  # noqa: E402

OUT = os.path.join(explain.REPO, '08_grid_maps', '4_project', 'images', 'log_odds.gif')
CELLS, WALL, PERSON = 12, 9, 5
PERSON_SCANS = range(8, 12)  # the person stands in the beam for these scans
SCANS = 20
WATCH = PERSON  # the cell whose sum is written out


def main():
    l = np.zeros(CELLS)
    fig = Figure(figsize=(11, 4.6), dpi=100)
    gif = explain.Gif(fig, fps=4)
    beam = fig.add_axes([0.05, 0.62, 0.9, 0.26])
    bars = fig.add_axes([0.05, 0.1, 0.55, 0.42])
    words = fig.add_axes([0.65, 0.05, 0.34, 0.5])
    history = []
    for scan in range(SCANS + 1):
        end = PERSON if scan in PERSON_SCANS else WALL
        if scan:
            l[:end] += log_odds(P_FREE)
            l[end] += log_odds(P_HIT)
            l = np.clip(l, -10, 10)
        history.append(l[WATCH])

        beam.clear()
        beam.axis('off')
        for c in range(CELLS):
            grey = 1 - probability(l[c])
            beam.add_patch(Rectangle((c, 0), 1, 1, facecolor=str(grey), edgecolor='0.6'))
            beam.text(c + 0.5, -0.35, f'{probability(l[c]):.2f}', ha='center', fontsize=8)
        beam.add_patch(Rectangle((WALL + 0.2, 0.05), 0.6, 0.9, facecolor='none', edgecolor='tab:orange',
                                 linewidth=2, linestyle='--'))
        if scan in PERSON_SCANS:
            beam.plot(PERSON + 0.5, 0.5, 'o', color='tab:purple', markersize=22)
            beam.text(PERSON + 0.5, 1.15, 'a person', ha='center', color='tab:purple', fontsize=9)
        if scan:
            beam.annotate('', xy=(end + 0.5, 0.5), xytext=(-0.6, 0.5),
                          arrowprops=dict(arrowstyle='->', color='tab:red', linewidth=2))
        beam.plot(-0.8, 0.5, 's', color='tab:blue', markersize=16)
        beam.text(-0.8, 1.15, 'robot', ha='center', fontsize=9)
        beam.text(WALL + 0.5, 1.15, 'wall', ha='center', color='tab:orange', fontsize=9)
        beam.text(CELLS + 0.1, -0.35, 'p(occupied)', fontsize=8)
        beam.set(xlim=(-1.5, CELLS + 1.5), ylim=(-0.6, 1.5))
        beam.set_title(f'scan {scan}' + ('   (no scan yet: every cell 0.5, I don\'t know)' if not scan else ''),
                       loc='left', fontsize=11)

        bars.clear()
        colors = ['tab:purple' if c == WATCH else 'tab:gray' for c in range(CELLS)]
        bars.bar(np.arange(CELLS) + 0.5, l, color=colors)
        bars.axhline(0, color='k', linewidth=0.8)
        bars.set(xlim=(0, CELLS), ylim=(-11, 11), ylabel='log odds l (self.l)', xticks=[])
        bars.grid(axis='y', alpha=0.3)
        bars.text(0.1, 8.5, 'sure: occupied', fontsize=8, color='0.4')
        bars.text(0.1, -9.8, 'sure: free', fontsize=8, color='0.4')

        words.clear()
        words.axis('off')
        step = (f'+ log_odds({P_HIT}) = +{log_odds(P_HIT):.2f}' if end == WATCH
                else f'+ log_odds({P_FREE}) = {log_odds(P_FREE):.2f}' if scan else '')
        lines = [
            ('grid_map.py, update():', 11, 'bold', 'black'),
            ('self.l[free] += log_odds(P_FREE)', 9.5, 'normal', 'mono'),
            ('self.l[occupied] += log_odds(P_HIT)', 9.5, 'normal', 'mono'),
            ('', 6, 'normal', 'black'),
            (f'purple cell: l = {l[WATCH]:+.2f}   {step}', 10, 'bold', 'tab:purple'),
            (f'p = {probability(l[WATCH]):.2f}', 10, 'bold', 'tab:purple'),
            ('', 6, 'normal', 'black'),
            ('Adding is the whole Bayes filter of a cell.', 10, 'normal', 'black'),
            ('Clipping at ±10 lets it change its mind.', 10, 'normal', 'black'),
        ]
        y = 1.0
        for text, size, weight, color in lines:
            words.text(0, y, text, fontsize=size, weight=weight, va='top',
                       family='monospace' if color == 'mono' else None,
                       color='black' if color == 'mono' else color)
            y -= 0.12 if text else 0.05
        gif.add(hold=3 if scan in (0, PERSON_SCANS[0], PERSON_SCANS[-1] + 1, SCANS) else 1)
    gif.save(OUT)


if __name__ == '__main__':
    main()
