#!/usr/bin/env python3
"""Before/after comparison of stereo plan #1 (high-pass before matching) and #2 (floor plane
held near the mounting values) on saved nano pairs. Nothing runs on the robot.

Frames
  labelled  captures/floor-model/labels.json: hand-marked floor end per column (where a wall,
            box or cabinet stands on the floor), 'fake' marks a floor reflection / tape edge.
  box       saved pairs from the 12-15/12-16 box runs with a box in view (picked by eye).

Each pair goes through the same stereo half as the robot (scripts/nano_autonomy.image_checks:
filtered disparity, ArUco boards left out, standing points under the colour floor line dropped,
assess), once per variant:
  base     today
  hp       #1 high-pass, sigma 20 px
  fix      #2 floor plane within +-6 deg pitch, +-4 deg roll, +-2 cm
  hp+fix   #1 and #2

    python3 scripts/compare_stereo_prefilter.py [--out captures/stereo-prefilter]
"""

import argparse
import glob
import json
import math
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(HERE), str(ROOT / 'src/jetbot_stereo')]
import nano_autonomy as na  # noqa: E402
import stereo_obstacle as so  # noqa: E402

LABELS = ROOT / 'captures/floor-model/labels.json'
LABEL_INFOS = ROOT / 'captures/floor-line-rec/stereo_infos.json'      # 12-11 calibration, labels drawn in it
NEW_CALIB = (ROOT / 'calibration/left.yaml', ROOT / 'calibration/right.yaml')   # 12-18 recalibration
LOGS = ROOT / 'captures/nano-logs/nano_autonomy_logs'
BOX_RUNS = ('20261215-151926 20261215-155250 20261215-163921 20261216-003635 20261216-004109 '
            '20261216-115716 20261216-120545 20261216-121102 20261216-123833 20261216-124214 '
            '20261216-124403').split()
# indices into the BOX_RUNS pairs (sorted, those with both sides) that show a box, picked by eye
BOX_PICK = ([0, 1, 2, 3, 4, 6, 14] + list(range(34, 50)) + list(range(74, 86)) + list(range(117, 122))
            + [128, 129] + list(range(132, 146)) + [167, 168] + list(range(172, 181)) + [184]
            + list(range(191, 197)) + [202, 203, 207] + list(range(212, 219)) + [223]
            + list(range(245, 249)) + list(range(252, 259)) + [267, 268] + list(range(272, 278)))
VARIANTS = {'base': (0., False, False), 'hp': (20., False, False), 'fix': (0., True, False),
            'hp+fix': (20., True, False), 'hp+fix+guard': (20., True, True)}
CHECK_M = .5
# A foot's distance comes from its image row and the mounting height/tilt: past ~0.8 m a 1 deg tilt
# error moves it 10 %+, so distances are checked against it only this near.
NEAR_TRUTH_M = .8
CAMERA_HEIGHT, PITCH = .103, 1.


class Args:
    camera_height, camera_pitch, check_distance = CAMERA_HEIGHT, PITCH, CHECK_M


def yaml_info(path):
    d = yaml.safe_load(open(path))
    return dict(k=d['camera_matrix']['data'], d=d['distortion_coefficients']['data'],
                r=d['rectification_matrix']['data'], p=d['projection_matrix']['data'],
                size=(d['image_width'], d['image_height']))


def calibrations():
    old = json.load(open(LABEL_INFOS))
    for v in old.values():
        v['size'] = tuple(v['size'])
    new = dict(left=yaml_info(NEW_CALIB[0]), right=yaml_info(NEW_CALIB[1]))
    return dict(old=old, new=new)


def calib_for(path):
    """Left camera module swapped and recalibrated 2026-12-18 09:43 KST. The saved 'live' pairs
    (12-18 10:37) still line up with the old calibration (rows -1.4 px vs +4..7 px with the new)."""
    import re
    p = str(path)
    if '/floor-model/live/' in p:
        return 'old'
    m = re.search(r'(2026\d{4})', p)
    return 'new' if m and int(m.group(1)) >= 20261218 else 'old'


def map_points(pts, old, new):
    """Pixel (u, v) in the old-calibration rectified left image -> same raw pixel rectified with new."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    p_old = np.asarray(old['p'], float).reshape(3, 4)[:, :3]
    ray = np.linalg.solve(p_old, np.column_stack((pts, np.ones(len(pts)))).T).T
    cam = ray @ np.asarray(old['r'], float).reshape(3, 3)              # R^T applied to row vectors
    raw, _ = cv2.projectPoints(cam.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
                               np.asarray(old['k'], float).reshape(3, 3), np.asarray(old['d'], float))
    out = cv2.undistortPoints(raw, np.asarray(new['k'], float).reshape(3, 3), np.asarray(new['d'], float),
                              R=np.asarray(new['r'], float).reshape(3, 3),
                              P=np.asarray(new['p'], float).reshape(3, 4)[:, :3])
    return out.reshape(-1, 2)


def foot_xz(u, v, g, offset):
    """Floor point under pixel (u, v) of the rectified left image: (lateral from the robot
    centreline, forward), level frame; None above the horizon."""
    ry, rx = (v - g['cy']) / g['fy'], (u - g['cx']) / g['fx']
    c, s = math.cos(math.radians(PITCH)), math.sin(math.radians(PITCH))
    ly, lz = ry * c + s, -ry * s + c
    if ly <= 1e-3:
        return None
    t = CAMERA_HEIGHT / ly
    return rx * t - offset, lz * t


def stereo_half(checker, geometry, info, color, gray_r):
    """image_checks() up to the stereo result, without the wall model and floor-line cells."""
    disparity = checker.filtered_disparity(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY), gray_r)
    xyz, rows, cols = so.points_from_disparity(disparity, geometry)
    boards = na.marker_board_mask(cv2, color, disparity.shape)
    if boards is not None and len(xyz):
        on = boards[rows, cols] & (xyz[:, 2] >= na.SPECK_KEEP_NEAR_M)
        xyz, rows, cols = xyz[~on], rows[~on], cols[~on]
    offset = geometry['baseline'] / 2
    edges = na.floor_line(color, info['p'], CAMERA_HEIGHT, PITCH, offset)
    if edges and len(xyz):
        height, _ = so.floor_heights(so.level_points(xyz, PITCH), CAMERA_HEIGHT)
        drop = na.below_floor_line(rows, cols, edges) & (height >= so.OBSTACLE_MIN_HEIGHT_M)
        xyz, rows, cols = xyz[~drop], rows[~drop], cols[~drop]
    stereo = na.assess(xyz, CAMERA_HEIGHT, offset, CHECK_M, PITCH)
    so.guard_clear(stereo, color, gray_r, geometry, CAMERA_HEIGHT, PITCH)
    return stereo, disparity, (xyz, rows, cols)


def judge(stereo, disparity, pts, fake, g, offset):
    """Scores against the hand-marked floor end (full-size rectified pixels)."""
    real = [(u, v) for (u, v), f in zip(pts, fake) if not f]
    feet = [foot_xz(u, v, g, offset) for u, v in real]
    keep = [(uv, f) for uv, f in zip(real, feet) if f is not None and .25 < f[1] < 3.]
    out = dict(columns=len(keep))
    if not keep:
        return out
    h, w = disparity.shape
    xyz_full = None
    measured = right = near_measured = near_cols = 0
    for (u, v), (fx_, fz) in keep:
        c0, c1 = int(u * so.SCALE) - 1, int(u * so.SCALE) + 2
        r1 = int(v * so.SCALE) - 2
        r0 = max(0, r1 - 25)
        band = disparity[r0:max(r0, r1), max(0, c0):min(w, c1)]
        d = band[np.isfinite(band) & (band > .5)]
        if d.size >= 3:
            measured += 1
            if fz <= NEAR_TRUTH_M:
                z = g['fx'] * so.SCALE * g['baseline'] / float(np.median(d))
                near_measured += 1
                right += abs(z - fz) <= max(.05, .10 * fz)
        near_cols += fz <= NEAR_TRUTH_M
    out.update(measured=measured, right=int(right), near_columns=int(near_cols), near_measured=near_measured)
    # depth cells on the route map (stereo only, within 1 m): on the marked object or on its floor
    feet_xz = np.array([f for _, f in keep])
    on = before = 0
    lat_on = set()
    for x, z in stereo.get('depth_xz') or []:
        dist = np.hypot(feet_xz[:, 0] - x, feet_xz[:, 1] - z).min()
        if dist <= max(.08, .12 * z):
            on += 1
            lat_on.add(round(x / .04))
            continue
        near = np.abs(feet_xz[:, 0] - x) <= .04
        if near.any() and z < feet_xz[near, 1].min() - max(.10, .15 * z):
            before += 1
    out.update(cells_on=on, cells_before=before, width_on_m=round(.04 * len(lat_on), 2))
    # the corridor: nearest marked foot inside +-9 cm of the centreline
    corridor = feet_xz[np.abs(feet_xz[:, 0]) <= so.CORRIDOR_HALF_WIDTH_M]
    if len(corridor) >= 2:
        out['true_m'] = round(float(corridor[:, 1].min()), 3)
    return out


def run(item):
    """item = (set, left path, label pts or None, fake flags) -> per-variant results."""
    kind, left_path, pts, fake = item
    cal = CAL[calib_for(left_path)]
    rect = na.Rectifier(cv2, cal, cal['left']['size'])
    color = rect('left', cv2.imread(left_path))
    gray_r = rect('right', cv2.imread(left_path.replace('-left.jpg', '-right.jpg'), cv2.IMREAD_GRAYSCALE))
    if SHIFT_ROWS:      # right image moved down this many px: a camera knocked out of line
        gray_r = cv2.warpAffine(gray_r, np.float32([[1, 0, 0], [0, 1, SHIFT_ROWS]]), gray_r.shape[::-1],
                                borderMode=cv2.BORDER_REPLICATE)
    geometry = so.stereo_geometry(cal['left']['p'], cal['right']['p'], np.eye(3).ravel())
    offset = geometry['baseline'] / 2
    row, _ = na.stereo_row_offset(cv2, cv2.cvtColor(color, cv2.COLOR_BGR2GRAY), gray_r)
    if pts is not None and calib_for(left_path) == 'new':
        pts = map_points(pts, CAL['old']['left'], cal['left']).tolist()
    res = dict(kind=kind, file=left_path, calib=calib_for(left_path), row_offset_px=row)
    for name, (hp, fixed, guard) in VARIANTS.items():
        so.NEAR_GUARD = guard
        so.FLOOR_PLANE_LIMITS = so.FIXED_FLOOR_LIMITS if fixed else ORIGINAL_LIMITS
        checker = so.StereoObstacle(geometry, CAMERA_HEIGHT, PITCH, highpass_px=hp)
        t0 = time.perf_counter()
        stereo, disparity, _ = stereo_half(checker, geometry, cal['left'], color, gray_r)
        ms = (time.perf_counter() - t0) * 1000
        r = dict(state=stereo['state'], clearance_m=stereo.get('clearance_m'),
                 valid=round(float(np.isfinite(disparity).mean()), 4),
                 cells=len(stereo.get('depth_xz') or []), ms=round(ms, 1),
                 depth_xz=stereo.get('depth_xz') or [])
        if pts is not None:
            r.update(judge(stereo, disparity, pts, fake, geometry, offset))
        res[name] = r
        if name in ('base', 'hp+fix', 'hp+fix+guard') and SHEET_DIR and kind in ('box', 'run'):
            np.save(SHEET_DIR / ('%s-%s.npy' % (Path(left_path).stem, name)), disparity.astype(np.float16))
    return res


CAL, ORIGINAL_LIMITS, SHEET_DIR, SHIFT_ROWS = calibrations(), so.FLOOR_PLANE_LIMITS, None, 0.


def items():
    out = []
    for e in json.load(open(LABELS)):
        if os.path.exists(e['path'].replace('-left.jpg', '-right.jpg')):
            out.append(('labelled', e['path'], e['pts'], e['fake']))
    pairs = []
    for run_name in BOX_RUNS:
        pairs += [f for f in sorted(glob.glob(str(LOGS / ('patrol-go-%s/*-left.jpg' % run_name))))
                  if os.path.exists(f.replace('-left.jpg', '-right.jpg'))
        and all(cv2.imread(x) is not None for x in (f, f.replace('-left.jpg', '-right.jpg')))]   # a few are cut off
    labelled = {e[1] for e in out}
    for i in BOX_PICK:
        out.append(('box', pairs[i], None, None))
        if pairs[i] in labelled:                       # also scored against its labels
            e = next(x for x in out if x[1] == pairs[i] and x[0] == 'labelled')
            out[-1] = ('box', pairs[i], e[2], e[3])
    return out


def summary(results):
    lines = []
    for kind in ('labelled', 'box', 'run'):
        rs = [r for r in results if r['kind'] == kind]
        if kind == 'box':
            sets = [('box', rs), ('box with labels', [r for r in rs if 'columns' in r['base']])]
        else:
            sets = [(kind, rs)]
        for title, group in sets:
            if not group:
                continue
            lines.append('== %s: %d pairs ==' % (title, len(group)))
            rows = [r['row_offset_px'] for r in group if r['row_offset_px'] is not None]
            if rows:
                lines.append('row offset |median| %.2f px, 95%% %.2f px' % (
                    np.median(np.abs(rows)), np.percentile(np.abs(rows), 95)))
            for name in VARIANTS:
                v = [r[name] for r in group]
                states = {s: sum(x['state'] == s for x in v) for s in ('clear', 'blocked', 'unknown')}
                text = '%-7s valid %.1f%%  cells(1 m) %.1f  states %s  %.0f ms' % (
                    name, 100 * np.mean([x['valid'] for x in v]), np.mean([x['cells'] for x in v]), states,
                    np.median([x['ms'] for x in v]))
                if name != 'base':
                    # cells this variant puts nearer than anything today's puts in the same column
                    new_near = 0
                    for r in group:
                        base = {}
                        for x, z in r['base']['depth_xz']:
                            base[x] = min(base.get(x, 9.), z)
                        new_near += sum(1 for x, z in r[name]['depth_xz'] if z < base.get(x, 9.) - .12)
                    text += '  cells nearer than today\'s %.2f /frame' % (new_near / len(group))
                scored = [x for x in v if x.get('columns')]
                if scored:
                    cols = sum(x['columns'] for x in scored)
                    meas = sum(x['measured'] for x in scored)
                    ncols = max(1, sum(x['near_columns'] for x in scored))
                    nmeas = sum(x['near_measured'] for x in scored)
                    right = sum(x['right'] for x in scored)
                    text += ('\n        object columns with a distance %.1f%%; within %.1f m: %.1f%% (right within '
                             '10%%: %.1f%%, off: %.1f%%)  map width on the object %.1f cm/frame  cells on it %.2f, '
                             'in front of it (false) %.2f /frame' % (
                                 100 * meas / cols, NEAR_TRUTH_M, 100 * nmeas / ncols, 100 * right / ncols,
                                 100 * (nmeas - right) / ncols,
                                 100 * np.mean([x['width_on_m'] for x in scored]),
                                 np.mean([x['cells_on'] for x in scored]),
                                 np.mean([x['cells_before'] for x in scored])))
                    truth = [x for x in scored if 'true_m' in x]
                    false_stop = sum(x['state'] == 'blocked' and x['clearance_m'] < x['true_m'] - .10 for x in truth)
                    far = [x for x in truth if x['true_m'] > CHECK_M + .10]
                    near = [x for x in truth if x['true_m'] <= CHECK_M]
                    text += ('\n        corridor truth %d: blocked too near (false) %d; truth > %.1f m: %d, '
                             'blocked %d; truth <= %.1f m: %d, blocked %d, clear (missed) %d' % (
                                 len(truth), false_stop, CHECK_M + .1, len(far),
                                 sum(x['state'] == 'blocked' for x in far), CHECK_M, len(near),
                                 sum(x['state'] == 'blocked' for x in near), sum(x['state'] == 'clear' for x in near)))
                lines.append(text)
    return '\n'.join(lines)


def sheet(results, out_path, n=12):
    """Box views: left image, today's depth, #1+#2 depth (blue near ... light far, grey none)."""
    box = [r for r in results if r['kind'] == 'box']
    if not box:
        return
    pick = [box[int(i)] for i in np.linspace(0, len(box) - 1, n)]
    rows = []
    for r in pick:
        cal = CAL[r['calib']]
        rect = na.Rectifier(cv2, cal, cal['left']['size'])
        color = rect('left', cv2.imread(r['file']))
        tiles = [cv2.resize(color, (320, 240))]
        for name in ('base', 'hp+fix'):
            d = np.load(SHEET_DIR / ('%s-%s.npy' % (Path(r['file']).stem, name))).astype(np.float32)
            g = so.stereo_geometry(cal['left']['p'], cal['right']['p'], np.eye(3).ravel())
            z = g['fx'] * so.SCALE * g['baseline'] / np.where(np.isfinite(d) & (d > .5), d, np.nan)
            t = np.clip((z - .4) / 1.6, 0, 1)
            gray = cv2.cvtColor(cv2.resize(color, (d.shape[1], d.shape[0])), cv2.COLOR_BGR2GRAY)
            view = cv2.cvtColor((gray * .5 + 100).astype(np.uint8), cv2.COLOR_GRAY2BGR)
            ok = np.isfinite(z)
            view[ok] = np.stack([200 + 55 * t[ok], 60 + 160 * t[ok], 20 + 180 * t[ok]], 1).astype(np.uint8)
            res = r[name]
            label = '%s %s %s valid %.0f%%' % ('today' if name == 'base' else '#1+#2', res['state'],
                                               '' if res['clearance_m'] is None else '%.2fm' % res['clearance_m'],
                                               100 * res['valid'])
            cv2.putText(view, label, (4, 14), 0, .42, (0, 0, 0), 3)
            cv2.putText(view, label, (4, 14), 0, .42, (255, 255, 255), 1)
            tiles.append(view)
        rows.append(np.hstack(tiles))
    cv2.imwrite(str(out_path), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])


def main():
    global SHEET_DIR
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', default=str(ROOT / 'captures/stereo-prefilter'))
    parser.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    parser.add_argument('--limit', type=int, default=0)
    parser.add_argument('--shift-rows', type=float, default=0., help='move the right image down this many px')
    parser.add_argument('--pairs', help='instead: every saved pair under this folder (e.g. a day of runs)')
    parser.add_argument('--every', type=int, default=1, help='use every n-th pair')
    args = parser.parse_args()
    out = Path(args.out)
    SHEET_DIR = out / 'disparity'
    SHEET_DIR.mkdir(parents=True, exist_ok=True)
    todo = items() if not args.pairs else [
        ('run', f, None, None) for f in sorted(glob.glob(str(Path(args.pairs) / '**/*-left.jpg'), recursive=True))
        if os.path.exists(f.replace('-left.jpg', '-right.jpg'))
        and all(cv2.imread(x) is not None for x in (f, f.replace('-left.jpg', '-right.jpg')))]   # a few are cut off
    todo = todo[::args.every]
    if args.limit:
        todo = todo[:args.limit] + [t for t in todo if t[0] == 'box'][:args.limit]
    import multiprocessing
    with multiprocessing.Pool(args.jobs, initializer=_init, initargs=(str(SHEET_DIR), args.shift_rows)) as pool:
        results = pool.map(run, todo, chunksize=4)
    (out / 'results.json').write_text(json.dumps(results, indent=1, default=float))
    text = summary(results)
    (out / 'summary.txt').write_text(text + '\n')
    print(text)
    if not args.shift_rows:
        sheet(results, out / 'box-sheet.jpg')


def _init(sheet_dir, shift_rows):
    global SHEET_DIR, SHIFT_ROWS
    SHEET_DIR, SHIFT_ROWS = Path(sheet_dir), shift_rows
    cv2.setNumThreads(1)


if __name__ == '__main__':
    main()
