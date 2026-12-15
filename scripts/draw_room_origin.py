#!/usr/bin/env python3
"""Figure of a room_walls.json in the map frame: walls, ArUco markers (bar on the wall, arrow =
facing side, label = map x, y and size) and the map origin with +X / +Y.

  python3 scripts/draw_room_origin.py docker/nano_autonomy/room_walls_old_map.json \
      --title "old_map room coordinate origin" --out captures/old_map-20261214/old_map_origin.png
"""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

COLORS = ['#1f6fd1', '#1a9a4a', '#8e44c9', '#c9780b', '#c0392b', '#16a2a8', '#7f8c3a']


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('room')
    ap.add_argument('--title', default='room coordinate origin')
    ap.add_argument('--marker-size-cm', type=float, default=15.)
    ap.add_argument('--note', action='append', default=[])
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    d = json.loads(Path(a.room).read_text())
    walls, markers = d['walls'], d.get('markers', {})
    xs = [p[0] for w in walls for p in w]
    ys = [p[1] for w in walls for p in w]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    fig, ax = plt.subplots(figsize=(11.5, 7.2), dpi=110)
    ax.set_facecolor('#d9dee5')
    outline = [walls[0][0]]                  # the room outline: walls chained end to start
    for w in walls:
        if w[0] == outline[-1] and w[1] != outline[0]:
            outline.append(w[1])
        elif w[0] == outline[-1]:
            break
    ax.fill(*zip(*outline), color='#faf8f5', zorder=0)
    for (ax_, ay_), (bx, by) in walls:
        ax.plot([ax_, bx], [ay_, by], color='#232833', lw=7, solid_capstyle='projecting', zorder=2)
    # origin
    L = .5
    ax.annotate('', (L, 0), (0, 0), arrowprops=dict(arrowstyle='-|>', color='#b5441d', lw=2.5, mutation_scale=18), zorder=5)
    ax.annotate('', (0, L), (0, 0), arrowprops=dict(arrowstyle='-|>', color='#b5441d', lw=2.5, mutation_scale=18), zorder=5)
    ax.plot(0, 0, 'o', color='#b5441d', ms=11, zorder=6)
    ax.text(L + .08, 0, '+X', color='#9c3a17', fontsize=16, fontweight='bold', va='center')
    ax.text(0, L + .08, '+Y', color='#9c3a17', fontsize=16, fontweight='bold', ha='center')
    ax.text(.08, -.13, '(0, 0)', color='#9c3a17', fontsize=14, fontweight='bold', va='top')
    # markers
    for i, (mid, m) in enumerate(sorted(markers.items())):
        c = COLORS[i % len(COLORS)]
        x, y, yaw = m['x_m'], m['y_m'], math.radians(m['normal_yaw_deg'])
        nx, ny = math.cos(yaw), math.sin(yaw)
        h = a.marker_size_cm / 100 / 2
        ax.plot([x - ny * h, x + ny * h], [y + nx * h, y - nx * h], color=c, lw=7, zorder=4)
        ax.annotate('', (x + nx * .25, y + ny * .25), (x + nx * .03, y + ny * .03),
                    arrowprops=dict(arrowstyle='-|>', color=c, lw=2, mutation_scale=14), zorder=4)
        tx, ty = x + nx * .32, y + ny * .32
        ha = 'left' if nx > .5 else 'right' if nx < -.5 else 'center'
        va = 'bottom' if ny > .5 else 'top' if ny < -.5 else 'center'
        label = 'ArUco %s\n(%.2f, %.2f) %g cm' % (mid, x, y, a.marker_size_cm)
        t = ax.text(tx, ty, label, color=c, fontsize=10, ha=ha, va=va, zorder=7, linespacing=1.4,
                    bbox=dict(facecolor='white', edgecolor='none', alpha=.85, pad=2))
        t.set_fontweight('bold')
    if markers or a.note:
        lines = ['ArUco markers (DICT_4X4_50), map frame'] + a.note + ['Bar = marker on wall, arrow = facing side']
        ax.text(.98, .03, '\n'.join(lines), transform=ax.transAxes, fontsize=9, va='bottom', ha='right', linespacing=1.6,
                bbox=dict(facecolor='white', edgecolor='#555', pad=6), zorder=8)
    ax.set_xlim(x0 - .4, x1 + .4)
    ax.set_ylim(y0 - .35, y1 + .35)
    ax.set_aspect('equal')
    ax.set_xlabel('Map X (m)', fontsize=13)
    ax.set_ylabel('Map Y (m)', fontsize=13)
    ax.set_title(a.title, fontsize=16)
    ax.tick_params(labelsize=12)
    fig.tight_layout()
    fig.savefig(a.out)
    print(a.out)


if __name__ == '__main__':
    main()
