#!/usr/bin/env python3
"""room_walls.json for the old_map room from the owner's floor plan (강의실 전면 배치도, 2026-12-14).

Plan frame: (0, 0) = south-west inner corner, x east, y north, metres. The plan is placed on the
TurtleBot map (maps/old_map-20261214/old_map.yaml) by fitting its walls to the occupied cells:
map = R(yaw) * plan + (x, y), PLAN_TO_MAP (rms 6 cm, one map cell).
Markers are given in plan coordinates (the owner measures them from the walls) and stored in map
coordinates.

  python3 scripts/walls_from_plan.py --out docker/nano_autonomy/room_walls_old_map.json
"""
import argparse
import json
import math
from pathlib import Path

PLAN_TO_MAP = (-0.676, -2.268, 0.0)       # x, y, yaw_deg: fit of the plan walls to old_map.pgm

WALLS = [   # plan m
    ((0, 0), (2.5, 0)), ((2.5, 0), (2.5, .7)), ((2.5, .7), (4.9, .7)),     # south wall, 구역 밖 notch
    ((4.9, .7), (4.9, 4.1)), ((4.9, 4.1), (0, 4.1)), ((0, 4.1), (0, 0)),    # east, north, west
    ((.3, 4.1), (.3, 1.8)), ((.3, 1.8), (0, 1.8)),                          # 서랍장 300 x 2300
]
OBSTACLES = {   # plan m, closed outlines that may move
    'nargo_parking': [(1.0, 3.7), (1.7, 3.7), (1.7, 2.7), (1.0, 2.7)],     # 나르고 정차 구역 700 x 1000
}
MARKERS = {     # id: plan x, y (marker centre on the wall), normal yaw (deg, plan), centre height (m)
    # owner's tape measurements 2026-12-14, 150 mm markers; "left/right" as seen facing the wall,
    # measured from that end of the wall to the marker's centre or near edge (+75 mm)
    26: (0., 1.8 - .498, 0., .148),               # west wall, 498 from the cabinet corner to the centre
    27: (4.9 - 1.795, 4.1, -90., .052 + .075),     # north wall, 1795 from the east corner to the centre
    28: (4.9, 4.1 - 1.213 - .075, 180., .040 + .075),  # east wall, 1213 from the north corner to its edge
    # 29, 30 re-measured 2026-12-17 (owner): from the corner on the right (facing the marker) to
    # the marker's right edge
    29: (2.5 + .870 + .075, .7, 90., .036 + .075),  # notch wall, 870 from the inner corner to its edge
    30: (1.190 + .075, 0., 90., .034 + .075),      # south wall, 1190 from the west wall to its edge
}


def to_map(p, t=PLAN_TO_MAP):
    c, s = math.cos(math.radians(t[2])), math.sin(math.radians(t[2]))
    return [round(t[0] + c * p[0] - s * p[1], 4), round(t[1] + s * p[0] + c * p[1], 4)]


def room(skip=()):
    walls = [[to_map(a), to_map(b)] for a, b in WALLS]
    for name, poly in OBSTACLES.items():
        if name not in skip:
            walls += [[to_map(a), to_map(b)] for a, b in zip(poly, poly[1:] + poly[:1])]
    markers = {str(k): dict(x_m=to_map(v[:2])[0], y_m=to_map(v[:2])[1], normal_yaw_deg=v[2] + PLAN_TO_MAP[2],
                            z_m=round(v[3], 3), plan_xy=[round(v[0], 3), round(v[1], 3)]) for k, v in MARKERS.items()}
    xs = [p[0] for w in walls for p in w]
    ys = [p[1] for w in walls for p in w]
    return dict(frame_id='map', source='walls_from_plan.py (floor plan 2026-12-14 on old_map.pgm)',
                plan_to_map=dict(zip(('x', 'y', 'yaw_deg'), PLAN_TO_MAP)), walls=walls, markers=markers,
                survey_regions=[[min(xs), max(xs), min(ys), max(ys)]], obstacles={},
                movable=sorted(set(OBSTACLES) - set(skip)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--without', action='append', default=[], help='leave out a movable obstacle (nargo_parking)')
    a = ap.parse_args()
    data = room(a.without)
    Path(a.out).write_text(json.dumps(data, indent=1))
    print('%d walls, %d markers -> %s' % (len(data['walls']), len(data['markers']), a.out))


if __name__ == '__main__':
    main()
