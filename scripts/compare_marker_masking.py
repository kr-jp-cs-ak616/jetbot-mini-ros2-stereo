#!/usr/bin/env python3
"""Count partition walls found with and without painting ArUco markers out first.

Runs the same wall model as start_reference_localization.sh (height 0.094 m,
pitch 2.8°, partition 0.203 m, pitch tolerance 3°, min luma 100) on rectified
left images: image files, directories of images, or RTAB-Map databases (the
left image of every node). No ROS needed.

  python3 scripts/compare_marker_masking.py maps/fixedwall-20261208-150535.db
  python3 scripts/compare_marker_masking.py captures/some_folder --save-diff /tmp/marker-diff
"""

import argparse
import json
from pathlib import Path
import sqlite3
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/jetbot_stereo'))
from jetbot_stereo.boundary_walls import fill_markers, model_partitions  # noqa: E402
from jetbot_stereo.calibration import load_calibration  # noqa: E402


def images(paths):
    for path in paths:
        if path.suffix == '.db':
            connection = sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)
            for node_id, blob in connection.execute('select id, image from Data where image is not null'):
                image = cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    yield f'{path.name}#{node_id}', image
            connection.close()
        else:
            files = sorted(p for p in (path.rglob('*') if path.is_dir() else [path])
                           if p.suffix.lower() in ('.png', '.jpg', '.jpeg'))
            for file in files:
                image = cv2.imread(str(file), cv2.IMREAD_COLOR)
                if image is not None:
                    yield str(file), image


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('inputs', nargs='+', type=Path)
    parser.add_argument('--calibration', type=Path, default=ROOT / 'calibration/left.yaml')
    parser.add_argument('--camera-height', type=float, default=.094)
    parser.add_argument('--camera-pitch', type=float, default=2.8)
    parser.add_argument('--partition-height', type=float, default=.203)
    parser.add_argument('--pitch-tolerance', type=float, default=3.)
    parser.add_argument('--min-panel-luma', type=float, default=100.)
    parser.add_argument('--save-diff', type=Path, help='write side-by-side previews of frames that changed')
    args = parser.parse_args()
    cal = load_calibration(args.calibration, 640, 480)
    projection, rectification = cal['projection_matrix']['data'], cal['rectification_matrix']['data']
    kwargs = dict(partition_height_m=args.partition_height or None, partition_pitch_tolerance_deg=args.pitch_tolerance,
                  min_panel_luma=args.min_panel_luma)
    if args.save_diff:
        args.save_diff.mkdir(parents=True, exist_ok=True)
    stats = dict(frames=0, frames_with_marker=0, walls_before=0, walls_after=0,
                 frames_gained=0, frames_lost=0, marker_frames_walls_before=0, marker_frames_walls_after=0)
    for name, image in images(args.inputs):
        if image.shape[:2] != (480, 640):
            continue
        stats['frames'] += 1
        before = model_partitions(image, projection, rectification, args.camera_height, args.camera_pitch, **kwargs)
        after = model_partitions(image, projection, rectification, args.camera_height, args.camera_pitch,
                                 mask_markers=True, **kwargs)
        b, a = len(before['walls']), len(after['walls'])
        stats['walls_before'] += b
        stats['walls_after'] += a
        has_marker = bool(fill_markers(image)[1])
        if has_marker:
            stats['frames_with_marker'] += 1
            stats['marker_frames_walls_before'] += b
            stats['marker_frames_walls_after'] += a
        stats['frames_gained'] += int(a > 0 and b == 0)
        stats['frames_lost'] += int(b > 0 and a == 0)
        if args.save_diff and a != b:
            safe = name.replace('/', '_').replace('#', '_')
            cv2.imwrite(str(args.save_diff / f'{safe}.jpg'), np.hstack([before['preview'], after['preview']]))
    print(json.dumps(stats, ensure_ascii=False))


if __name__ == '__main__':
    main()
