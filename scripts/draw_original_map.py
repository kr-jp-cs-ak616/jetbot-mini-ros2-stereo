#!/usr/bin/env python3
"""The owner's "원본지도" figure of the old_map room: walls, drawer cabinet, Naro100 parking,
ArUco markers 26-30 with their map x, y, and the map origin.

  python3 scripts/draw_original_map.py --out captures/old_map-20261214/원본지도.png
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parent.parent
ROOM = ROOT / 'docker/nano_autonomy/room_walls_old_map.json'
WALL, FLOOR, OUTSIDE, ORIGIN = '#262a33', '#f8f7f4', '#d9dee5', '#b5441b'
COLORS = {'26': '#1f77b4', '27': '#2ca02c', '28': '#e07b00', '29': '#9b30f0', '30': '#d62728'}
# label offset from the marker (m) and alignment, per marker
LABELS = {'26': (.25, 0, 'left'), '27': (.13, -.2, 'left'), '28': (-.3, 0, 'right'),
          '29': (.15, .3, 'left'), '30': (.12, .3, 'left')}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--room', default=str(ROOM))
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    d = json.loads(Path(a.room).read_text())
    ox, oy = d['plan_to_map']['x'], d['plan_to_map']['y']

    def m(px, py):          # plan -> map (no rotation)
        return px + ox, py + oy

    fig, ax = plt.subplots(figsize=(12.8, 8.3), dpi=100)
    fig.subplots_adjust(left=.16, right=.83, bottom=.08, top=.94)
    ax.set_facecolor(OUTSIDE)
    room = [m(*p) for p in ((0, 0), (2.5, 0), (2.5, .7), (4.9, .7), (4.9, 4.1), (0, 4.1))]
    ax.fill(*zip(*room), color=FLOOR, zorder=1)
    ax.plot(*zip(*(room + room[:1])), color=WALL, lw=9, solid_joinstyle='round', zorder=3)
    x0, y0 = m(0, 1.8)                                  # drawer cabinet 300 x 2300
    ax.add_patch(Rectangle((x0, y0), .3, 2.3, color=WALL, zorder=3))
    ax.text(x0 + .15, y0 + 1.5, 'drawer cabinet', rotation=90, color='white', ha='center', va='center',
            fontsize=9, zorder=4)
    x0, y0 = m(1.0, 2.7)                                # Naro100 parking 700 x 1000
    ax.add_patch(Rectangle((x0, y0), .7, 1.0, fill=False, ec=WALL, lw=6, zorder=3))
    ax.text(x0 + .35, y0 + .5, 'Naro100\nparking\n(movable)', color='#555', ha='center', va='center',
            fontsize=9, zorder=4)
    ax.text(*m(.08, .12), 'layout (0,0)', fontsize=8, color='#555', zorder=4)

    for mid, mk in sorted(d['markers'].items()):
        c = COLORS.get(mid, '#333')
        x, y, yaw = mk['x_m'], mk['y_m'], mk['normal_yaw_deg']
        horiz = yaw % 180 == 90                          # marker on a wall along x
        w = .15
        if horiz:
            ax.add_patch(Rectangle((x - w / 2, y - .035), w, .07, color=c, zorder=5))
        else:
            ax.add_patch(Rectangle((x - .035, y - w / 2), .07, w, color=c, zorder=5))
        nx, ny = {0: (1, 0), 90: (0, 1), 180: (-1, 0), -90: (0, -1), 270: (0, -1)}[round(yaw) % 360 if round(yaw) % 360 != 270 else -90]
        ax.annotate('', xy=(x + nx * .22, y + ny * .22), xytext=(x + nx * .06, y + ny * .06),
                    arrowprops=dict(arrowstyle='-|>', color=c, lw=2), zorder=5)
        dx, dy, ha = LABELS.get(mid, (.15, .2, 'left'))
        box = dict(fc='white', ec='none', pad=1, alpha=.9)
        ax.text(x + dx, y + dy + .05, 'ArUco %s' % mid, color=c, fontsize=11, fontweight='bold', ha=ha, zorder=6, bbox=box)
        ax.text(x + dx, y + dy - .1, '(%.2f, %.2f) 15 cm' % (x, y), color=c, fontsize=8.5, ha=ha, zorder=6, bbox=box)

    ax.plot(0, 0, 'o', color=ORIGIN, ms=11, zorder=7)
    ax.annotate('', xy=(.55, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='-|>', color=ORIGIN, lw=2.5), zorder=7)
    ax.annotate('', xy=(0, .55), xytext=(0, 0), arrowprops=dict(arrowstyle='-|>', color=ORIGIN, lw=2.5), zorder=7)
    ax.text(.62, .05, '+X', color=ORIGIN, fontsize=14, fontweight='bold', zorder=7)
    ax.text(.06, .62, '+Y', color=ORIGIN, fontsize=14, fontweight='bold', zorder=7)
    ax.text(.08, -.17, '(0, 0)', color=ORIGIN, fontsize=14, fontweight='bold', zorder=7)
    ax.text(.95, -.13, 'ArUco markers (DICT_4X4_50), map frame = TurtleBot old_map\n'
            '26-30: 2026-12-14 tape survey (all 15 cm); 28, 29, 30 re-measured 2026-12-21\n'
            'layout (0,0) = map (%.3f, %.3f), no rotation\n'
            'Bar = marker on wall, arrow = facing side' % (ox, oy),
            fontsize=8.5, va='top', zorder=8, bbox=dict(fc='white', ec='#777', pad=5))

    ax.set_xlim(-1.05, 4.6)
    ax.set_ylim(-2.6, 2.15)
    ax.set_aspect('equal')
    ax.set_xlabel('Map X (m)', fontsize=12)
    ax.set_ylabel('Map Y (m)', fontsize=12)
    ax.set_title('old_map coordinate origin', fontsize=15)
    fig.savefig(a.out)
    print(a.out)


if __name__ == '__main__':
    main()
