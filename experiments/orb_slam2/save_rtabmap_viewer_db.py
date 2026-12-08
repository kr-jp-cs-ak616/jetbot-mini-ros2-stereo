#!/usr/bin/env python3
"""Attach one stationary stereo pair per recording to a surveyed mesh database."""

import argparse
import json
from pathlib import Path
import shlex
import subprocess
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from prepare_stereo import camera_models, synchronized


def representative_pair(recording):
    events = [json.loads(line) for line in (recording / 'events.jsonl').read_text().splitlines()]
    pivoted = any(event['kind'] == 'pivot_start' for event in events)
    stops = [event['received'] for event in events if event['kind'] == 'pivot_stop']
    if pivoted and not stops:
        raise ValueError(f'No recorded end of rotation in {recording}')
    settle_ns = round((max(stops) + .25) * 1e9) if stops else 0
    pairs = [pair for pair in synchronized(recording, 0, 35_000_000) if pair[0] >= settle_ns]
    if not pairs:
        raise ValueError(f'No time-matched stationary stereo frames in {recording}')
    stamp, _, left, right = pairs[len(pairs) // 2]
    return stamp, recording, left, right


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mesh_db', type=Path, help='Input mesh-only RTAB-Map database')
    parser.add_argument('calibration', type=Path, help='Calibration folder with left.yaml and right.yaml')
    parser.add_argument('output_db', type=Path, help='New database path')
    parser.add_argument('recordings', nargs='+', type=Path, help='Stationary or pivot MJPEG recording folders')
    parser.add_argument('--rtabmap-prefix', type=Path, default=Path('/opt/ros/jazzy'))
    args = parser.parse_args()
    if args.output_db.exists():
        parser.error('Output database already exists')
    args.output_db.parent.mkdir(parents=True, exist_ok=True)

    models = camera_models(args.calibration)
    projections = [model[3] for model in models]
    left, right = projections
    if not np.allclose(left[:, :3], right[:, :3], atol=1e-4) or abs(left[1, 3] - right[1, 3]) > 1e-5:
        raise ValueError('Expected common rectified intrinsics and a horizontal baseline')
    fx, fy, cx, cy = left[0, 0], left[1, 1], left[0, 2], left[1, 2]
    baseline = (left[0, 3] - right[0, 3]) / fx
    if baseline <= 0:
        raise ValueError('Expected positive stereo baseline')
    cv2.setNumThreads(2)
    maps = [cv2.initUndistortRectifyMap(*model, (640, 480), cv2.CV_16SC2) for model in models]
    frames = sorted((representative_pair(folder) for folder in args.recordings), key=lambda row: row[0])

    prefix = args.rtabmap_prefix
    include = next((path for path in sorted((prefix / 'include').glob('rtabmap-*'))
                    if (path / 'rtabmap/core/DBDriver.h').is_file()), None)
    library = next((path.parent for path in sorted((prefix / 'lib').glob('*/librtabmap_core.so'))), None)
    if include is None or library is None:
        raise ValueError(f'RTAB-Map development headers or library missing under {prefix}')
    flags = shlex.split(subprocess.check_output(['pkg-config', '--cflags', 'pcl_common', 'opencv4'], text=True))
    source = Path(__file__).resolve().with_name('add_rtabmap_camera_nodes.cc')
    with TemporaryDirectory(prefix='.viewer-db-', dir=args.output_db.parent) as tmp:
        work = Path(tmp)
        with (work / 'nodes.txt').open('w') as manifest:
            print(fx, fy, cx, cy, baseline, file=manifest)
            for index, (stamp, recording, left_row, right_row) in enumerate(frames, 1):
                label = '-'.join(recording.name.split())
                print(index, f'{stamp / 1e9:.9f}', f'{index}-{label}', file=manifest)
                for side, row, grid in zip(('left', 'right'), (left_row, right_row), maps):
                    with (recording / f'{side}.mjpeg').open('rb') as stream:
                        stream.seek(row['offset'])
                        raw = cv2.imdecode(np.frombuffer(stream.read(row['length']), np.uint8), cv2.IMREAD_COLOR)
                    if raw is None or raw.shape[:2] != (480, 640):
                        raise ValueError(f'Invalid {side} frame in {recording}')
                    image = cv2.remap(raw, *grid, cv2.INTER_LINEAR)
                    if not cv2.imwrite(str(work / f'{index}-{side}.png'), image):
                        raise OSError(f'Could not save {side} image {index}')
        helper = work / 'add_camera_nodes'
        subprocess.run(['g++', '-std=c++17', '-O2', f'-I{include}', *flags, str(source),
                        f'-L{library}', f'-Wl,-rpath,{library}', '-lrtabmap_core',
                        '-lopencv_imgcodecs', '-lopencv_core', '-o', str(helper)], check=True)
        result = work / 'viewer.db'
        subprocess.run([str(helper), str(args.mesh_db), str(work), str(result)], check=True)
        result.rename(args.output_db)
    print(f'Saved {args.output_db}')


if __name__ == '__main__':
    main()
