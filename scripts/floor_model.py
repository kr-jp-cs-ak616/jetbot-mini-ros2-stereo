#!/usr/bin/env python3
"""Learned floor model for the nano's left camera: floor or not, per image block.

The school floor (grey, fine speckle, glossy) mirrors dark furniture and has dark patches
whose edges the colour-edge floor line took for wall feet (2026-12-16). This model learns
what floor looks like from the nano's own saved runs, labelled by the surveyed room walls:

    labels     the wall feet of room_walls.json projected into each saved left image at the
               pose logged with it (snapped to the strongest colour edge within SNAP_PX rows,
               so pose error does not move the label); below = floor, above = not floor,
               a band of MARGIN_PX rows either side is left out.
    features   per BLOCK_PX block: Lab mean and spread, edge energy, row, and the block's
               brightness and colour relative to the near floor of the same image (lighting).
    model      OpenCV random forest (cv2.ml.RTrees: no extra packages; loads on the Nano).

    python3 scripts/floor_model.py train  [--out models/floor_rtrees.xml]
    python3 scripts/floor_model.py sheet  RUN_DIR OUT.jpg   # predictions drawn on a run's photos
"""

import argparse
import glob
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
LOGS = ROOT / 'captures/nano-logs/nano_autonomy_logs'
INFOS = ROOT / 'captures/floor-line-rec/stereo_infos.json'
WALLS = ROOT / 'docker/nano_autonomy/room_walls_old_map.json'
MODEL = ROOT / 'models/floor_rtrees.xml'
CAMERA_HEIGHT_M = .103
PITCH_DEG = 1.0
BLOCK_PX = 8
SNAP_PX = 14            # projected wall foot snapped to the strongest edge this close
MARGIN_PX = 6           # rows either side of the foot not labelled
MAX_STD_M = .12         # poses less sure than this are not used
SCHOOL_MARKERS = (26, 27, 28, 29, 30)
UNMAPPED_RUNS = ('124214', '123833')     # boxes on the floor: labels from the map are wrong there
MAX_TRAIN = 120000      # training blocks sampled
OBSTACLE_GAP_PX = 10    # colour edge this far under the wall foot: something may stand there
STANDING_MIN = 3        # standing stereo points in its column that make it so
NEAR_ROWS = 40          # bottom rows of the image taken as this image's near floor


def load_infos():
    infos = json.load(open(INFOS))
    for v in infos.values():
        v['size'] = tuple(v['size'])
    return infos


class Rect:
    def __init__(self, infos):
        self.maps = {}
        for side, info in infos.items():
            k = np.asarray(info['k'], float).reshape(3, 3)
            p = np.asarray(info['p'], float).reshape(3, 4)
            r = np.asarray(info['r'], float).reshape(3, 3)
            self.maps[side] = cv2.initUndistortRectifyMap(k, np.asarray(info['d'], float), r, p[:, :3],
                                                          info['size'], cv2.CV_16SC2)

    def __call__(self, side, img):
        a, b = self.maps[side]
        return cv2.remap(img, a, b, cv2.INTER_LINEAR)


def wall_foot_rows(pose, walls, p, shape, h=CAMERA_HEIGHT_M, pitch_deg=PITCH_DEG):
    """Per image column, the row of the nearest wall foot seen there (-1: none)."""
    H, W = shape[:2]
    fx, cx, fy, cy = p[0, 0], p[0, 2], p[1, 1], p[1, 2]
    c, s = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    x0, y0, yaw = pose
    cy_, sy_ = math.cos(yaw), math.sin(yaw)
    rows = np.full(W, -1.)
    for (ax, ay), (bx, by) in walls:
        n = max(2, int(math.hypot(bx - ax, by - ay) / .005))
        t = np.linspace(0, 1, n)
        X, Y = ax + t * (bx - ax), ay + t * (by - ay)
        f = cy_ * (X - x0) + sy_ * (Y - y0)
        r = sy_ * (X - x0) - cy_ * (Y - y0)
        zc = h * s + f * c
        ok = zc > .15
        u = fx * r[ok] / zc[ok] + cx
        v = fy * (h * c - f[ok] * s) / zc[ok] + cy
        ui = np.round(u).astype(int)
        keep = (ui >= 0) & (ui < W)
        np.maximum.at(rows, ui[keep], v[keep])
    return rows


def snap(rows, lab):
    """Move each projected foot row to the strongest vertical colour step within SNAP_PX."""
    H, W = lab.shape[:2]
    blur = cv2.blur(lab, (5, 1))
    out = rows.copy()
    for u in range(W):
        v = int(round(rows[u]))
        if v < 0:
            continue
        lo, hi = max(3, v - SNAP_PX), min(H - 4, v + SNAP_PX)
        if hi <= lo:
            out[u] = -1
            continue
        rr = np.arange(lo, hi)
        step = np.abs(blur[rr - 3, u] - blur[rr + 3, u]).max(1)
        out[u] = rr[int(np.argmax(step))]
    return out


def features(color):
    """(rows, cols) grid of block features, and the block centres."""
    lab = cv2.cvtColor(color, cv2.COLOR_BGR2LAB).astype(np.float32)
    gray = lab[:, :, 0]
    gx, gy = cv2.Sobel(gray, cv2.CV_32F, 1, 0), cv2.Sobel(gray, cv2.CV_32F, 0, 1)
    hp = gray - cv2.GaussianBlur(gray, (0, 0), 1.5)
    H, W = gray.shape
    B = BLOCK_PX
    hb, wb = H // B, W // B

    def pool(a, f=np.mean):
        return f(a[:hb * B, :wb * B].reshape(hb, B, wb, B), axis=(1, 3))
    L, A, Bc = pool(lab[:, :, 0]), pool(lab[:, :, 1]), pool(lab[:, :, 2])
    Ls = pool(lab[:, :, 0], np.std)
    ex, ey = pool(np.abs(gx)), pool(np.abs(gy))
    tex = pool(hp, np.std)
    near = slice(hb - NEAR_ROWS // B, hb)
    Lr, Ar, Br = np.median(L[near]), np.median(A[near]), np.median(Bc[near])
    row = np.repeat((np.arange(hb)[:, None] + .5) / hb, wb, 1)
    col = np.repeat((np.arange(wb)[None, :] + .5) / wb, hb, 0)
    # the block above and below (context: a foot has floor under it and something over it)
    up = np.vstack([L[:1], L[:-1]])
    dn = np.vstack([L[1:], L[-1:]])
    f = np.stack([L, A, Bc, Ls, ex, ey, tex, row, col, L - Lr, A - Ar, Bc - Br, L / max(Lr, 1),
                  up - L, dn - L], -1)
    centres = ((np.arange(hb) + .5) * B, (np.arange(wb) + .5) * B)
    return f.astype(np.float32), centres


EDGE_BANDS = ((4, 16), (-16, -4), (-40, -16), (-80, -40))   # rows around a floor-line point
EDGE_MODEL = ROOT / 'models/floor_edges_human.xml'
EDGE_FAKE_SHARE = .6    # trees voting "reflection / tape" that drop a floor-line point


def edge_features(color, pts):
    """Per floor-line point (u, v): the colour, spread and fine texture of bands below and
    above it, relative to the near floor of its column. Box sums on integral images: the
    per-point slicing took ~330 ms a frame on the Nano."""
    lab8 = cv2.cvtColor(color, cv2.COLOR_BGR2LAB)
    g = lab8[:, :, 0].astype(np.float32)
    hp = np.abs(g - cv2.GaussianBlur(g, (0, 0), 1.5))
    H, W = g.shape
    sums, squares = cv2.integral2(lab8, sdepth=cv2.CV_64F, sqdepth=cv2.CV_64F)
    ii = np.dstack([sums, squares[:, :, :1], cv2.integral(hp, sdepth=cv2.CV_64F)])   # L a b L^2 hp
    lab = lab8
    pts = np.asarray(pts, int).reshape(-1, 2)
    if not len(pts):
        return np.zeros((0, 1 + 6 * len(EDGE_BANDS) + 3), np.float32)
    u, v = pts[:, 0], pts[:, 1]
    u0, u1 = np.maximum(0, u - 6), np.minimum(W, u + 7)

    def box(r0, r1):
        r0, r1 = np.clip(r0, 0, H), np.clip(r1, 0, H)
        s = ii[r1, u1] - ii[r0, u1] - ii[r1, u0] + ii[r0, u0]
        n = ((r1 - r0) * (u1 - u0))[:, None].astype(float)
        return s, n
    ref = lab[H - 40:].reshape(-1, 3).astype(float).mean(0)
    s, n = box(np.full(len(u), H - 40), np.full(len(u), H))
    refc = s[:, :3] / n
    cols = [v / H]
    for a, b in EDGE_BANDS:
        r0 = np.clip(v + min(a, b), 0, H - 1)
        r1 = np.clip(v + max(a, b), 1, H)
        s, n = box(r0, r1)
        ok = n[:, 0] > 0
        nn = np.where(n > 0, n, 1)
        m = np.where(ok[:, None], s[:, :3] / nn, refc)
        var = np.where(ok, s[:, 3] / nn[:, 0] - m[:, 0] ** 2, 0)
        t = np.where(ok, s[:, 4] / nn[:, 0], 0)
        d = m - refc
        cols += [d[:, 0], d[:, 1], d[:, 2], m[:, 0] / np.maximum(refc[:, 0], 1), np.sqrt(np.maximum(var, 0)), t]
    d = refc - ref
    cols += [d[:, 0], d[:, 1], d[:, 2]]
    return np.stack(cols, 1).astype(np.float32)


def edge_fake_share(model, color, pts):
    """Share of the trees calling each floor-line point a reflection or floor tape."""
    votes = model.getVotes(edge_features(color, pts), 0)
    labels = list(votes[0])
    counts = votes[1:].astype(float)
    return counts[:, labels.index(0)] / counts.sum(1) if 0 in labels else np.zeros(len(pts))


def train_edges(args):
    """Train the reflection / tape model on the hand labels of floor_label_server.py."""
    data = json.load(open(ROOT / 'captures/floor-model/labels.json'))
    rect = Rect(load_infos())
    X, Y, G = [], [], []
    for n, f in enumerate(data):
        X.append(edge_features(rect('left', cv2.imread(f['path'])), [tuple(p) for p in f['pts']]))
        Y += [0 if q else 1 for q in f['fake']]
        G += [n % 5 == 0] * len(f['pts'])
    X, Y, G = np.concatenate(X), np.array(Y, np.int32), np.array(G)

    def fit(m):
        rt = cv2.ml.RTrees_create()
        rt.setMaxDepth(8)
        rt.setMinSampleCount(5)
        rt.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER, 80, 0))
        rt.train(X[m], cv2.ml.ROW_SAMPLE, Y[m])
        return rt
    rt = fit(~G)
    votes = rt.getVotes(X[G], 0)
    share = votes[1:, list(votes[0]).index(0)] / votes[1:].sum(1)
    drop, y = share >= EDGE_FAKE_SHARE, Y[G]
    print('held-out frames: fake caught %.2f, real dropped %.3f (%d fake, %d real)' % (
        (drop & (y == 0)).sum() / max(1, (y == 0).sum()), (drop & (y == 1)).sum() / max(1, (y == 1).sum()),
        (y == 0).sum(), (y == 1).sum()))
    fit(np.ones(len(Y), bool)).save(str(args.out))
    print('saved', args.out)


def frame_records(dates=('2026-12-15', '2026-12-16')):
    for f in sorted(glob.glob(str(LOGS / 'autonomy-*.jsonl'))):
        for line in open(f):
            if '_frames"' not in line:
                continue
            d = json.loads(line)
            if d['time_utc'][:10] not in dates:
                continue
            p = d.get('pose') or {}
            if p.get('x_m') is None or (p.get('std_m') or 1) > MAX_STD_M:
                continue
            if p.get('marker_id') not in SCHOOL_MARKERS:     # home runs (seeded pose) are another room
                continue
            left = LOGS / (d['file'].split('nano_autonomy_logs/')[1] + '-left.jpg')
            if left.exists() and not any(r in str(left) for r in UNMAPPED_RUNS):
                yield left, (p['x_m'], p['y_m'], math.radians(p['yaw_deg'])), d


class Stereo:
    """Standing stereo points of a saved pair (the nano's own stereo, run here)."""
    def __init__(self, infos):
        sys.path[:0] = [str(ROOT / 'src/jetbot_stereo'), str(ROOT / 'src/jetbot_stereo/jetbot_stereo'), str(HERE)]
        import nano_autonomy as na
        self.na, self.so = na, na.so
        self.geo = na.so.stereo_geometry(infos['left']['p'], infos['right']['p'], np.eye(3).ravel())
        self.chk = na.so.StereoObstacle(self.geo, CAMERA_HEIGHT_M, PITCH_DEG)
        self.p = infos['left']['p']

    def __call__(self, color, gray_right):
        so = self.so
        disp = self.chk.filtered_disparity(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY), gray_right)
        xyz, rows, cols = so.points_from_disparity(disp, self.geo)
        if not len(xyz):
            return rows, cols, np.zeros(0)
        h, _ = so.floor_heights(so.level_points(xyz, PITCH_DEG), CAMERA_HEIGHT_M)
        stand = h >= so.OBSTACLE_MIN_HEIGHT_M
        return rows[stand] / so.SCALE, cols[stand] / so.SCALE

    def colour_line(self, color):
        """Per image column, the colour-edge floor line row (-1: none)."""
        line = self.na.floor_line(color, self.p, CAMERA_HEIGHT_M, PITCH_DEG, self.geo['baseline'] / 2)
        out = np.full(color.shape[1], -1.)
        if line:
            u = np.array([q[0] for q in line], float)
            v = np.array([q[1] for q in line], float)
            o = np.argsort(u)
            cols = np.arange(color.shape[1])
            near = np.abs(cols[:, None] - u[None, :]).min(1) <= 6
            out[near] = np.interp(cols[near], u[o], v[o])
        return out


def labelled(rect, p, walls, path, pose, stereo=None):
    color = rect('left', cv2.imread(str(path)))
    lab = cv2.cvtColor(color, cv2.COLOR_BGR2LAB).astype(np.float32)
    rows = snap(wall_foot_rows(pose, walls, p, color.shape), lab)
    if stereo is not None:
        # Something not on the map (a box, a person, the other robot) stands in front of the
        # wall where the colour edge lies clearly nearer than the wall foot and stereo has
        # standing points between the two: its foot is the label there. Without standing
        # points such an edge is a reflection or a floor patch, and stays floor.
        right = rect('right', cv2.imread(str(path).replace('-left.jpg', '-right.jpg'), cv2.IMREAD_GRAYSCALE))
        sr, sc = stereo(color, right)
        edge = stereo.colour_line(color)
        for u in np.nonzero((edge > 0) & ((rows < 0) | (edge > rows + OBSTACLE_GAP_PX)))[0]:
            top = rows[u] if rows[u] >= 0 else edge[u] - 60
            n = int(((np.abs(sc - u) <= 8) & (sr >= top) & (sr <= edge[u])).sum())
            if n >= STANDING_MIN:
                rows[u] = edge[u]
            elif n:
                rows[u] = -1                      # unsure: not labelled
    f, (rc, cc) = features(color)
    hb, wb = f.shape[:2]
    y = np.full((hb, wb), -1, np.int32)
    for j, u in enumerate(cc.astype(int)):
        v = rows[u]
        if v < 0:
            continue
        y[rc > v + MARGIN_PX, j] = 1          # floor
        y[rc < v - MARGIN_PX, j] = 0          # not floor
    return color, f, y, rows


def train(args):
    infos = load_infos()
    rect = Rect(infos)
    p = np.asarray(infos['left']['p'], float).reshape(3, 4)
    walls = json.load(open(WALLS))['walls']
    X, Y, G = [], [], []
    stereo = Stereo(infos)
    for path, pose, d in frame_records():
        _, f, y, _ = labelled(rect, p, walls, path, pose, stereo)
        m = y >= 0
        X.append(f[m])
        Y.append(y[m])
        G.append(np.full(m.sum(), 1 if args.test_run in str(path) else 0))
    X, Y, G = np.concatenate(X), np.concatenate(Y), np.concatenate(G)
    rng = np.random.default_rng(0)
    tr, te = G == 0, G == 1
    idx = np.nonzero(tr)[0]
    if len(idx) > MAX_TRAIN:                     # RTrees on 1M+ blocks took over 20 minutes
        tr = np.zeros(len(G), bool)
        tr[rng.choice(idx, MAX_TRAIN, replace=False)] = True
    print('blocks: train %d (floor %.0f%%), test %d' % (tr.sum(), 100 * Y[tr].mean(), te.sum()))
    rt = cv2.ml.RTrees_create()
    rt.setMaxDepth(14)
    rt.setMinSampleCount(10)
    rt.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER, 40, 0))
    rt.train(X[tr], cv2.ml.ROW_SAMPLE, Y[tr])
    for name, m in (('train', tr), ('test', te)):
        if m.any():
            _, pred = rt.predict(X[m])
            pred = pred.ravel().astype(int)
            acc = (pred == Y[m]).mean()
            fn = ((pred == 1) & (Y[m] == 0)).sum() / max(1, (Y[m] == 0).sum())   # wall called floor
            fp = ((pred == 0) & (Y[m] == 1)).sum() / max(1, (Y[m] == 1).sum())   # floor called wall
            print('%s: accuracy %.3f, wall->floor %.3f, floor->wall %.3f' % (name, acc, fn, fp))
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    rt.save(str(out))
    print('saved', out)


def floor_line_from_model(rt, color):
    """Per block column, the row where floor ends walking up from the bottom: [(u, v)]."""
    f, (rc, cc) = features(color)
    hb, wb = f.shape[:2]
    _, pred = rt.predict(f.reshape(-1, f.shape[-1]))
    floor = pred.reshape(hb, wb) > .5
    out = []
    for j in range(wb):
        i = hb - 1
        while i >= 0 and floor[i, j]:
            i -= 1
        if 0 <= i < hb - 1:
            out.append((int(cc[j]), int(rc[i] + BLOCK_PX / 2)))
    return out, floor


def sheet(args):
    infos = load_infos()
    rect = Rect(infos)
    p = np.asarray(infos['left']['p'], float).reshape(3, 4)
    walls = json.load(open(WALLS))['walls']
    rt = cv2.ml.RTrees_load(str(args.model))
    poses = {str(path): pose for path, pose, _ in frame_records()}
    tiles = []
    for path in sorted(glob.glob(str(Path(args.run) / '*-left.jpg'))):
        color = rect('left', cv2.imread(path))
        line, floor = floor_line_from_model(rt, color)
        tint = color.copy()
        hb, wb = floor.shape
        mask = cv2.resize((~floor).astype(np.uint8), (wb * BLOCK_PX, hb * BLOCK_PX), interpolation=cv2.INTER_NEAREST)
        tint[:mask.shape[0], :mask.shape[1]][mask > 0] = (.6 * tint[:mask.shape[0], :mask.shape[1]][mask > 0]
                                                          + (0, 0, 100)).astype(np.uint8)
        for u, v in line:
            cv2.circle(tint, (u, v), 3, (0, 255, 0), -1)
        if path in poses:
            rows = wall_foot_rows(poses[path], walls, p, color.shape)
            for u in range(0, len(rows), 6):
                if rows[u] >= 0:
                    cv2.circle(tint, (u, int(rows[u])), 1, (255, 255, 0), -1)
        cv2.putText(tint, Path(path).name[:16], (5, 25), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 255), 2)
        tiles.append(cv2.resize(tint, (320, 240)))
    while len(tiles) % 4:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(args.out, np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]))
    print(len(tiles), 'tiles ->', args.out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    t = sub.add_parser('train')
    t.add_argument('--out', default=str(MODEL))
    t.add_argument('--test-run', default='patrol-go-20261216-164828', help='held out for the test score')
    e = sub.add_parser('edges', help='train the reflection / tape model on the hand labels')
    e.add_argument('--out', default=str(EDGE_MODEL))
    s = sub.add_parser('sheet')
    s.add_argument('run')
    s.add_argument('out')
    s.add_argument('--model', default=str(MODEL))
    args = ap.parse_args()
    dict(train=train, edges=train_edges, sheet=sheet)[args.cmd](args)


if __name__ == '__main__':
    main()
