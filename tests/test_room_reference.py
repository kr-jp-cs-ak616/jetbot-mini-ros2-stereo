import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('room_reference', ROOT / 'scripts/room_reference.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


@pytest.mark.parametrize('normal_deg', [0., 90., 180., -90.])
def test_marker_frame_faces_out_of_the_wall_with_y_up(normal_deg):
    r = rot(*m.marker_rpy(math.radians(normal_deg)))
    n = math.radians(normal_deg)
    assert r[:, 2] == pytest.approx([math.cos(n), math.sin(n), 0], abs=1e-9)   # z out of the face
    assert r[:, 1] == pytest.approx([0, 0, 1], abs=1e-9)                       # y up


def box(x0, x1, y0, y1):
    return [[x, y, z, 239, 239, 237] for z in (.005, .2045) for x, y in ((x0, y0), (x0, y1), (x1, y1), (x1, y0))]


def test_wall_boxes_become_centre_lines_and_points():
    vertices = np.array(box(-.4265, -.4235, -.403, .453) + box(-.4235, 1.3545, -.403, -.400)
                        + [[0, 0, 0, 20, 20, 20]])
    segments = m.wall_segments(vertices)
    assert np.ravel(segments[0]) == pytest.approx([-.425, -.403, -.425, .453])
    assert np.ravel(segments[1]) == pytest.approx([-.4235, -.4015, 1.3545, -.4015])
    points = m.reference_points(segments, step=.01)
    assert len(points) > 250 and np.all(np.abs(points[:87, 0] + .425) < 1e-9)


def test_priors_string_lists_every_marker_with_its_length():
    markers = {'24': dict(x_m=.9815, y_m=-.4, normal_yaw_deg=90., side_m=.15),
               '22': dict(x_m=-.4235, y_m=.061, normal_yaw_deg=0., side_m=.1)}
    priors, lengths = m.marker_priors(markers, {'24': .1225, '22': None})
    assert priors.split('|')[0].split()[:4] == ['22', '-0.4235', '0.0610', '0.1100']
    assert lengths == '22 0.100|24 0.150'
