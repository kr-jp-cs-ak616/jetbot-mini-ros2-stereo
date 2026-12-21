#!/usr/bin/env python3
"""Marker survey from a nano_localizer --trust log: where each marker stands, against the
marker file. Partition markers (28-30) move with the partitions; 26 and 27 are on fixed walls.

  python3 scripts/marker_survey.py LOG.jsonl --markers old_map-markers.json [--write NEW.json]

Only views with a good pose are used (std <= --max-std, no driving since the trusted fix,
range <= --max-range). A trusted marker measured against itself shows how good the survey is.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

LENS_AHEAD_M, LENS_LEFT_M = .03, .05   # left lens from the rotation centre (nano_autonomy.axle_pose)


def turned_lens(fix, yaw_deg):
    """The left lens after turning in place from the fix pose (x, y, yaw deg) to yaw_deg: the
    localizer keeps the lens position through IMU turns, but it swings round the axle (~6 cm)."""
    def off(yaw):
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        return LENS_AHEAD_M * c - LENS_LEFT_M * s, LENS_AHEAD_M * s + LENS_LEFT_M * c
    ox, oy = off(fix[2])
    nx, ny = off(yaw_deg)
    return fix[0] - ox + nx, fix[1] - oy + ny


def correct_turns(rows):
    """marker_seen x, y moved by where the lens really was (see turned_lens)."""
    last = None
    for r in rows:
        if r.get('event') == 'marker_fix':
            last = (r['x_m'], r['y_m'], r['yaw_deg'])
        elif r.get('event') == 'marker_seen' and last is not None and r.get('pose'):
            lx, ly = turned_lens(last, r['pose'][2])
            r['x_m'] += lx - r['pose'][0]
            r['y_m'] += ly - r['pose'][1]
    return rows


def survey(rows, max_std=.08, max_range=2.5, max_driving_s=.3):
    out = {}
    for r in rows:
        if r.get('event') != 'marker_seen' or r.get('std_m', 1.) > max_std or r.get('range_m', 9.) > max_range:
            continue
        if r.get('driving_s', 9.) > max_driving_s or r.get('fixed_by') in (None, 'seed'):
            continue
        out.setdefault(str(r['marker_id']), []).append(r)
    result = {}
    for k, rs in out.items():
        xy = np.array([(r['x_m'], r['y_m']) for r in rs])
        med = np.median(xy, axis=0)
        yaw = [math.radians(r['normal_yaw_deg']) for r in rs]
        result[k] = dict(x_m=round(float(med[0]), 3), y_m=round(float(med[1]), 3),
                         normal_yaw_deg=round(math.degrees(math.atan2(np.mean(np.sin(yaw)), np.mean(np.cos(yaw)))), 1),
                         views=len(rs), spread_m=round(float(np.median(np.linalg.norm(xy - med, axis=1))), 3),
                         range_m=round(float(np.median([r['range_m'] for r in rs])), 2),
                         from_markers=sorted({str(r['fixed_by']) for r in rs}))
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('logs', nargs='+', type=Path)
    ap.add_argument('--markers', type=Path, required=True)
    ap.add_argument('--max-std', type=float, default=.08)
    ap.add_argument('--max-range', type=float, default=2.5)
    ap.add_argument('--min-views', type=int, default=3)
    ap.add_argument('--write', type=Path, help='the marker file with the moved markers updated (x, y only)')
    ap.add_argument('--normal', action='store_true', help='also the facing (normal_yaw_deg): a partition turned')
    ap.add_argument('--ids', default='', help='only update these ids (default: all surveyed but the trusted)')
    args = ap.parse_args()
    rows = [json.loads(l) for p in args.logs for l in p.read_text().splitlines() if l.strip()]
    res = survey(correct_turns(rows), args.max_std, args.max_range)
    data = json.loads(args.markers.read_text())
    print('id   now (x, y)        surveyed (x, y)    moved   views spread range normal(now/seen) from')
    for k in sorted(data['markers'], key=int):
        m = data['markers'][k]
        r = res.get(k)
        if not r:
            print('%-4s (%6.3f, %6.3f)   not seen well' % (k, m['x_m'], m['y_m']))
            continue
        moved = math.hypot(r['x_m'] - m['x_m'], r['y_m'] - m['y_m'])
        print('%-4s (%6.3f, %6.3f)  (%6.3f, %6.3f)  %4.1f cm  %4d  %4.1fcm %4.2fm  %6.1f/%6.1f  %s' % (
            k, m['x_m'], m['y_m'], r['x_m'], r['y_m'], moved * 100, r['views'], r['spread_m'] * 100,
            r['range_m'], m['normal_yaw_deg'], r['normal_yaw_deg'], ','.join(r['from_markers'])))
    if args.write:
        ids = {v.strip() for v in args.ids.split(',') if v.strip()}
        trusted = {f for r in res.values() for f in r['from_markers']}
        for k, r in res.items():
            if k in data['markers'] and r['views'] >= args.min_views and (k in ids if ids else k not in trusted):
                data['markers'][k]['x_m'], data['markers'][k]['y_m'] = r['x_m'], r['y_m']
                if args.normal:
                    data['markers'][k]['normal_yaw_deg'] = r['normal_yaw_deg']
        data['description'] = data.get('description', '') + '; x, y of %s re-surveyed (scripts/marker_survey.py)' % (
            ','.join(sorted(ids or set(res) - trusted, key=int)))
        args.write.write_text(json.dumps(data, indent=1, ensure_ascii=False) + '\n')
        print('wrote', args.write)


if __name__ == '__main__':
    main()
