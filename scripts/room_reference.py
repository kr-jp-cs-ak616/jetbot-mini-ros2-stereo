#!/usr/bin/env python3
"""The room reference from the 3d-marker model: wall panels and ArUco marker priors.

The 3d-marker folder (maps/top-wall-panorama-122110-kBYSON/wall-db-to-c/observed-panorama/
pose-Klfyyz/3d-marker) holds the most accurate room model: marker.mesh.txt has the
partition panels as thin boxes in the plain wall colour (239, 239, 237), 0.005-0.2045 m
high, and the markers as black squares on them. The surveyed markers in
docs/markers/map2-markers.json lie on these panels within 2 mm, while map2_room.pgm
is off by 2-4 cm on several walls (drawn walls are a few cm thick).

* wall_segments(): one 2D centre line per panel box.
* reference_points(): points every --step along those lines, for wall_consolidator.py.
* marker_priors(): RTAB-Map Marker/Priors and Marker/Lengths strings, so RTAB-Map's own
  ArUco detections pin the graph to the known marker poses.

    python3 scripts/room_reference.py            # print the walls and the RTAB-Map strings
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
MESH = PROJECT / ('maps/top-wall-panorama-122110-kBYSON/wall-db-to-c/observed-panorama/'
                  'pose-Klfyyz/3d-marker/marker.mesh.txt')
MARKERS = PROJECT / 'docs/markers/map2-markers.json'
WALL_COLOUR = (239, 239, 237)
MARKER_COLOUR = (20, 20, 20)


def read_mesh_vertices(path=MESH):
    with open(path) as f:
        count, _ = map(int, f.readline().split())
        return np.array([list(map(float, f.readline().split())) for _ in range(count)])


def wall_boxes(vertices):
    """(x0, x1, y0, y1) of each 8-vertex panel box in the wall colour."""
    walls = vertices[np.all(np.rint(vertices[:, 3:6]) == WALL_COLOUR, axis=1)]
    return [(b[:, 0].min(), b[:, 0].max(), b[:, 1].min(), b[:, 1].max())
            for b in (walls[i:i + 8] for i in range(0, len(walls) - 7, 8))]


def wall_segments(vertices):
    """Centre line ((xa, ya), (xb, yb)) of each panel box, along its long side."""
    segments = []
    for x0, x1, y0, y1 in wall_boxes(vertices):
        if x1 - x0 >= y1 - y0:
            y = (y0 + y1) / 2
            segments.append(((x0, y), (x1, y)))
        else:
            x = (x0 + x1) / 2
            segments.append(((x, y0), (x, y1)))
    return segments


def reference_points(segments, step=.01):
    points = []
    for a, b in segments:
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(math.ceil(np.linalg.norm(b - a) / step)) + 1)
        points.append(a + np.linspace(0, 1, n)[:, None] * (b - a))
    return np.vstack(points)


def marker_heights(vertices, markers):
    """Centre height of each marker's black square in the mesh (None if not found)."""
    black = vertices[np.all(np.rint(vertices[:, 3:6]) == MARKER_COLOUR, axis=1)]
    heights = {}
    for marker_id, m in markers.items():
        near = black[np.hypot(black[:, 0] - m['x_m'], black[:, 1] - m['y_m']) < m['side_m'] / 2 + .01]
        heights[marker_id] = float((near[:, 2].min() + near[:, 2].max()) / 2) if len(near) else None
    return heights


def marker_rpy(normal_yaw_rad):
    """RPY of an OpenCV/ArUco marker frame (x right, y up, z out of the face) on an upright wall.

    The face points along normal_yaw in the map: z = (cos n, sin n, 0), y = up,
    x = y cross z. That rotation is Rz(n + pi/2) * Rx(pi/2).
    """
    yaw = math.atan2(math.sin(normal_yaw_rad + math.pi / 2), math.cos(normal_yaw_rad + math.pi / 2))
    return math.pi / 2, 0., yaw


def marker_priors(markers, heights, default_height=.11):
    priors, lengths = [], []
    for marker_id in sorted(markers, key=int):
        m = markers[marker_id]
        z = heights.get(marker_id) or default_height
        roll, pitch, yaw = marker_rpy(math.radians(m['normal_yaw_deg']))
        priors.append(f"{marker_id} {m['x_m']:.4f} {m['y_m']:.4f} {z:.4f} {roll:.6f} {pitch:.6f} {yaw:.6f}")
        lengths.append(f"{marker_id} {m['side_m']:.3f}")
    return '|'.join(priors), '|'.join(lengths)


def load_markers(path=MARKERS):
    return json.loads(Path(path).read_text())['markers']


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--mesh', type=Path, default=MESH)
    parser.add_argument('--markers', type=Path, default=MARKERS)
    parser.add_argument('--rtabmap', action='store_true', help='print only "priors<TAB>lengths" for scripts')
    args = parser.parse_args()
    vertices = read_mesh_vertices(args.mesh)
    markers = load_markers(args.markers)
    priors, lengths = marker_priors(markers, marker_heights(vertices, markers))
    if args.rtabmap:
        print(f'{priors}\t{lengths}')
        return
    for a, b in wall_segments(vertices):
        print(f'wall ({a[0]:.4f}, {a[1]:.4f}) -> ({b[0]:.4f}, {b[1]:.4f})')
    print('Marker/Priors:', priors)
    print('Marker/Lengths:', lengths)


if __name__ == '__main__':
    main()
