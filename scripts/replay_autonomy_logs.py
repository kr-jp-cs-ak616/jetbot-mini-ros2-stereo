#!/usr/bin/env python3
"""Feed recorded nano_autonomy logs (autonomy-go-*.jsonl) and saved left frames into the
pure parts of nano_autonomy.py and report any exception.

Not a full replay (the logs keep no stereo pairs): it drives Policy with the logged checks,
MovingTracker with the logged depth marks at their poses (plus views inside each turn's
settle, the 2026-12-23 15:55 IndexError case), caution_ahead with the marks so far,
last_turn_end with the logged pulses, and face_spread with every saved frame.

  PYTHONPATH=src/jetbot_stereo:scripts python3 scripts/replay_autonomy_logs.py LOG... [--frames DIR] [--module FILE]
"""
import argparse
import collections
from datetime import datetime
import glob
import importlib.util
import json
import math
import traceback


def load_module(path):
    spec = importlib.util.spec_from_file_location('nano_autonomy_under_test', path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def read_events(path):
    out = []
    for line in open(path, errors='replace'):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        try:
            e['_t'] = datetime.fromisoformat(e['time_utc'].rstrip('Z')).timestamp()
        except (KeyError, ValueError):
            continue
        out.append(e)
    return out


def replay_run(m, events):
    """Returns (counts, errors)."""
    counts = collections.Counter()
    errors = []

    def guard(what, fn, *a, **k):
        try:
            return fn(*a, **k)
        except Exception:
            errors.append((what, events and events[0]['time_utc'], traceback.format_exc(limit=-2)))
            return None

    t0 = events[0]['_t']
    policy = m.Policy(continuous=True)
    tracker = m.MovingTracker()
    pulses, marks = [], collections.deque(maxlen=400)
    open_pulse = None
    for e in events:
        t = e['_t'] - t0 + 10.
        ev = e['event']
        pose = e.get('pose')
        # pulses as the robot issued them: a move until the next stop decision
        if ev == 'decision':
            cmd = e.get('command')
            if open_pulse and cmd == 'stop':
                pulses.append((open_pulse[0], open_pulse[1], max(.05, t - open_pulse[0])))
                open_pulse = None
            if cmd in ('forward', 'reverse', 'left', 'right') and (open_pulse is None or open_pulse[1] != cmd):
                if open_pulse:
                    pulses.append((open_pulse[0], open_pulse[1], max(.05, t - open_pulse[0])))
                open_pulse = (t, cmd)
            if cmd in ('left', 'right'):
                # a view inside this turn's settle: the case that emptied the track history
                for tr in list(tracker.tracks):
                    if not tr['hist']:
                        errors.append(('tracker history emptied', e['time_utc'], 'IndexError: track with no views\n'))
                        tracker.tracks.remove(tr)
                        continue
                    _, x, y, n = tr['hist'][-1]
                    if isinstance(pose, dict) and pose.get('x_m') is not None:
                        cp = m.centreline_pose((pose['x_m'], pose['y_m'], math.radians(pose['yaw_deg'])))
                        c, s_ = math.cos(cp[2]), math.sin(cp[2])
                        dx, dy = x - cp[0], y - cp[1]
                        pts = [(dx * s_ - dy * c, dx * c + dy * s_)] * max(n, m.MOVING_MIN_CELLS)
                        guard('tracker.update in turn', tracker.update, t + .05, cp,
                              [(r + .01 * i, f) for i, (r, f) in enumerate(pts)], since=t + 1.)
                        counts['tracker_in_turn'] += 1
                    break
        if isinstance(pose, dict) and pose.get('x_m') is not None and ev == 'decision':
            axle = m.axle_pose((pose['x_m'], pose['y_m'], math.radians(pose['yaw_deg'])))
            caution = guard('caution_ahead', m.caution_ahead, axle, list(marks), t)
            counts['caution' if caution else 'no_caution'] += 1
            result = dict(state=e.get('corridor') or 'unknown', source=e.get('source'),
                          clearance_m=e.get('clearance_m'), turn_hint=e.get('turn_hint'),
                          goal=tuple(e['goal']) if e.get('goal') else None, map=e.get('map') or {},
                          path_forward_m=e.get('path_forward_m'))
            if caution and result['state'] == 'clear' and (e.get('stereo') != 'clear'):
                result['caution'] = True
            policy.on_status(dict(battery_voltage=12.), t)
            policy.on_image(t)
            guard('policy.on_check', policy.on_check, result, t)
            for k in range(8):
                r = guard('policy.step', policy.step, t + .06 * k)
                if r:
                    counts['step'] += 1
            if policy.ended:
                policy = m.Policy(continuous=True)
            guard('last_turn_end', m.last_turn_end, pulses, t)
        if ev in ('depth_marked',) and isinstance(pose, list) and e.get('map_xy'):
            x, y, yaw = pose[0], pose[1], math.radians(pose[2])
            cp = m.centreline_pose((x, y, yaw))
            c, s_ = math.cos(cp[2]), math.sin(cp[2])
            pts = []
            for mx, my in e['map_xy']:
                dx, dy = mx - cp[0], my - cp[1]
                pts.append((dx * s_ - dy * c, dx * c + dy * s_))      # (right +, forward)
                marks.append((t, mx, my))
            since = guard('last_turn_end', m.last_turn_end, pulses, t)
            movers = guard('tracker.update', tracker.update, t, cp, pts,
                           since=since if since is not None else -math.inf)
            counts['tracker'] += 1
            if movers:
                counts['movers'] += len(movers)
                guard('drop_moving', m.drop_moving, pts, cp, movers)
                guard('as_robots', m.MovingTracker.as_robots, movers)
            guard('moving_now', tracker.moving_now, t)
        if ev == 'avoid_contact_marked' and e.get('pose'):
            hx, hy, hyaw = m.axle_pose(tuple(e['pose'][:3]))
            marks.append((t, hx + .28 * math.cos(hyaw), hy + .28 * math.sin(hyaw)))
    return counts, errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('logs', nargs='+')
    ap.add_argument('--frames', default=None, help='folder with patrol-go-*/ *-left.jpg')
    ap.add_argument('--module', default='scripts/nano_autonomy.py')
    a = ap.parse_args()
    m = load_module(a.module)
    total, all_errors, lines = collections.Counter(), [], 0
    for path in a.logs:
        events = read_events(path)
        lines += len(events)
        if not events:
            continue
        counts, errors = replay_run(m, events)
        total.update(counts)
        all_errors += [(path.split('/')[-1],) + err for err in errors]
    if a.frames:
        import cv2
        frames = sorted(glob.glob(a.frames + '/*/*-left.jpg'))
        flagged = []
        for f in frames:
            g = cv2.imread(f, cv2.IMREAD_REDUCED_GRAYSCALE_8)
            if g is None:
                continue
            try:
                if m.face_spread(g) < m.FACE_RANGE:
                    flagged.append(f.split('/')[-2][-6:] + '/' + f.split('/')[-1])
            except Exception:
                all_errors.append((f, 'face_spread', '', traceback.format_exc(limit=-2)))
        total['frames'] = len(frames)
        print('face flagged:', len(flagged), flagged)
    print('runs', len(a.logs), 'events', lines, dict(total))
    print('errors', len(all_errors))
    seen = set()
    for path, what, when, tb in all_errors:
        key = (what, tb.strip().splitlines()[-1])
        if key in seen:
            continue
        seen.add(key)
        print('---', path, what, when)
        print(tb)
    return 1 if all_errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
