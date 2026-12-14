#!/usr/bin/env python3
"""Wall segments for nano_autonomy (room_walls.json) from a map_server occupancy map.

The largest free region is the room; every non-free cell touching it (occupied or unknown)
becomes wall: contours of that boundary mask, simplified to straight segments (map frame, m).
Markers are not in the map: survey them and add them to the "markers" table.

  python3 scripts/walls_from_map.py maps/old_map-20261214/old_map.yaml --out docker/nano_autonomy/room_walls_old_map.json
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml


def walls_from_map(yaml_path, epsilon_px=1.0, min_len_m=.04, blocks=()):
    meta = yaml.safe_load(Path(yaml_path).read_text())
    image = cv2.imread(str(Path(yaml_path).parent / meta['image']), cv2.IMREAD_GRAYSCALE)
    res, (ox, oy) = float(meta['resolution']), meta['origin'][:2]
    free_v = 255 * (1 - meta.get('free_thresh', .196))
    free = (image >= free_v).astype(np.uint8)
    h = image.shape[0]
    for x0, y0, x1, y1 in blocks:     # closed by hand: openings the robot must not use
        a = (int((x0 - ox) / res), int(h - 1 - (y0 - oy) / res))
        b = (int((x1 - ox) / res), int(h - 1 - (y1 - oy) / res))
        cv2.line(free, a, b, 0, 2)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(free, connectivity=4)
    room = labels == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    boundary = cv2.dilate(room.astype(np.uint8), np.ones((3, 3), np.uint8)) & (~room).astype(np.uint8)

    def to_map(c, r):
        return [round(ox + (c + .5) * res, 3), round(oy + (h - 1 - r + .5) * res, 3)]
    walls = []
    contours, _ = cv2.findContours(boundary, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    for cnt in contours:
        poly = cv2.approxPolyDP(cnt, epsilon_px, True)[:, 0]
        if len(poly) == 1:
            poly = np.vstack([poly, poly + [1, 0]])
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            pa, pb = to_map(*a), to_map(*b)
            if np.hypot(pb[0] - pa[0], pb[1] - pa[1]) >= min_len_m or len(poly) <= 2:
                walls.append([pa, pb])
    ys, xs = np.nonzero(room)
    region = [round(ox + xs.min() * res, 2), round(ox + (xs.max() + 1) * res, 2),
              round(oy + (h - 1 - ys.max()) * res, 2), round(oy + (h - ys.min()) * res, 2)]
    return walls, region


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_yaml')
    ap.add_argument('--out', required=True)
    ap.add_argument('--keep-markers', help='copy "markers" from this room_walls.json')
    ap.add_argument('--block', action='append', default=[], metavar='X0,Y0,X1,Y1',
                    help='close an opening with a wall line (map m); repeat for more')
    a = ap.parse_args()
    blocks = [tuple(float(v) for v in b.split(',')) for b in a.block]
    walls, region = walls_from_map(a.map_yaml, blocks=blocks)
    markers = json.loads(Path(a.keep_markers).read_text())['markers'] if a.keep_markers else {}
    out = dict(frame_id='map', source='walls_from_map.py %s' % a.map_yaml, walls=walls, markers=markers,
               survey_regions=[region], obstacles={}, blocks=blocks,
               note='boundary of the largest free region of the occupancy map (occupied and unknown cells)')
    Path(a.out).write_text(json.dumps(out, indent=1))
    print('%d wall segments, room box x %.2f..%.2f y %.2f..%.2f, %d markers' % ((len(walls),) + tuple(region) + (len(markers),)))


if __name__ == '__main__':
    main()
