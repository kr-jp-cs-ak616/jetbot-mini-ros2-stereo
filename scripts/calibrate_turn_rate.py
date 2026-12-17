#!/usr/bin/env python3
"""Calibrate nano_localizer's full-PWM turn rates from its own pose log.

Turn in place (A/D) between two marker sightings, e.g. one slow full circle
that starts and ends facing a marker.  For each pair of consecutive marker
fixes the log gives the marker yaw change and how many seconds the motors
spent turning left/right in between (from the 5 Hz 'pose' records, so old
logs work too).  The true rotation is the marker yaw change plus the whole
number of turns that best matches the current rate guess; the left/right
rates are then fitted by least squares:

    true_delta_deg = left_rate * left_s - right_rate * right_s

Pairs with forward/backward driving or too little turning are skipped.

    python3 scripts/calibrate_turn_rate.py ~/nano_pose_logs/nano-pose-*.jsonl
    python3 scripts/calibrate_turn_rate.py LOG --left-rate 90 --right-rate 90
"""
import argparse
import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np


def parse_time(text):
    return datetime.strptime(text, '%Y-%m-%dT%H:%M:%S.%fZ').timestamp()


def read_events(paths):
    events = []
    for path in paths:
        for line in Path(path).read_text().splitlines():
            try:
                item = json.loads(line)
            except ValueError:
                continue
            if isinstance(item, dict) and 'time_utc' in item:
                item['t'] = parse_time(item['time_utc'])
                events.append(item)
    events.sort(key=lambda e: e['t'])
    return events


def segments(events, max_gap_s=1.):
    """(start fix, end fix, seconds per motion state) for consecutive fixes."""
    out, start, seconds, last = [], None, {}, None
    for event in events:
        if event['event'] in ('start', 'stop'):
            start, seconds, last = None, {}, None
        elif event['event'] == 'pose':
            if last is not None and start is not None:
                dt = event['t'] - last['t']
                if dt <= max_gap_s:
                    motion = last.get('motion', 'stop')
                    seconds[motion] = seconds.get(motion, 0.) + dt
                else:
                    seconds['gap'] = seconds.get('gap', 0.) + dt
            last = event
        elif event['event'] == 'marker_fix':
            if start is not None:
                out.append((start, event, seconds))
            start, seconds = event, {}
    return out


def wrap_deg(a):
    return (a + 180.) % 360. - 180.


def true_delta(observed_deg, predicted_deg):
    """Observed yaw change plus the whole turns closest to the prediction."""
    turns = round((predicted_deg - observed_deg) / 360.)
    return observed_deg + 360. * turns


def fit(rows, left_rate, right_rate):
    rows = list(rows)
    if not rows:
        return None
    a = np.array([[r['left_s'], -r['right_s']] for r in rows])
    b = np.array([r['true_deg'] for r in rows])
    if all(r['right_s'] == 0 for r in rows):
        return float(b @ a[:, 0] / (a[:, 0] @ a[:, 0])), right_rate
    if all(r['left_s'] == 0 for r in rows):
        return left_rate, float(-(b @ a[:, 1]) / (a[:, 1] @ a[:, 1]))
    rates, *_ = np.linalg.lstsq(a, b, rcond=None)
    return float(rates[0]), float(rates[1])


def analyse(events, left_rate, right_rate, min_turn_s=1., max_drive_s=.3):
    rows = []
    for start, end, seconds in segments(events):
        left_s, right_s = seconds.get('left', 0.), seconds.get('right', 0.)
        drive_s = seconds.get('forward', 0.) + seconds.get('backward', 0.)
        if left_s + right_s < min_turn_s or drive_s > max_drive_s or seconds.get('gap', 0.) > 0:
            continue
        predicted = left_rate * left_s - right_rate * right_s
        observed = wrap_deg(end['yaw_deg'] - start['yaw_deg'])
        rows.append(dict(start_marker=start['marker_id'], end_marker=end['marker_id'],
                         left_s=round(left_s, 2), right_s=round(right_s, 2),
                         predicted_deg=round(predicted, 1),
                         true_deg=round(true_delta(observed, predicted), 1)))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('logs', nargs='+', type=Path)
    parser.add_argument('--left-rate', type=float, default=90., help='current deg/s guess for A (left)')
    parser.add_argument('--right-rate', type=float, default=90., help='current deg/s guess for D (right)')
    parser.add_argument('--min-turn-s', type=float, default=1.)
    args = parser.parse_args()
    rows = analyse(read_events(args.logs), args.left_rate, args.right_rate, args.min_turn_s)
    for row in rows:
        print(json.dumps(row))
    result = fit(rows, args.left_rate, args.right_rate)
    if result is None:
        print('No usable turn between two marker fixes. Turn in place from one marker sighting to the next.')
        return
    left, right = result
    print('turns used: %d' % len(rows))
    print('--turn-left-rate %.1f --turn-right-rate %.1f' % (left, right))


if __name__ == '__main__':
    main()
