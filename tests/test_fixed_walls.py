import importlib.util
import math
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
spec = importlib.util.spec_from_file_location('fixed_walls', ROOT / 'scripts/fixed_walls.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def test_occupied_cells_follow_map_server_convention():
    image = np.full((4, 5), 254, np.uint8)
    image[0, 1] = 0          # top row -> largest y
    image[3, 4] = 0          # bottom row -> smallest y
    xy = m.occupied_cells(image, .1, [-1., -2., 0.])
    assert sorted(map(tuple, np.round(xy, 3))) == [(-.85, -1.65), (-.55, -1.95)]


def test_surveyed_segments_are_extruded_to_panel_height():
    xy = m.segment_xy([[(0., 0.), (1., 0.)]], step=.1)
    assert len(xy) == 11 and xy[-1] == pytest.approx((1., 0.))
    points = m.extrude(xy, step=.05)
    assert points[:, 2].min() == pytest.approx(m.PANEL_BASE_M)
    assert points[:, 2].max() == pytest.approx(m.PANEL_TOP_M)
    assert len(points) == 11 * len(np.unique(points[:, 2]))


def test_marker_ties_rtabmap_map_to_reference_map():
    truth = (.7, -.3, math.radians(35))                   # reference_map pose inside RTAB-Map map
    camera_in_reference = (.40, 1.04, math.radians(-2))
    camera_in_map = m.compose(truth, camera_in_reference)
    found = m.map_from_reference(camera_in_map, camera_in_reference)
    assert found[:2] == pytest.approx(truth[:2], abs=1e-9)
    assert found[2] == pytest.approx(truth[2], abs=1e-9)
    assert m.median_transform([truth, truth, (5., 5., 0.)])[:2] == pytest.approx(truth[:2])


def test_walls_load_from_survey_without_reference_map(tmp_path):
    class Args:
        reference_map = tmp_path / 'missing.yaml'
        survey = ROOT / 'docs/results/2026-11-25/wall-and-position-results.json'
        height_step = .05
    points = m.load_walls(Args)
    assert len(points) > 100
    assert points[:, 0].min() == pytest.approx(-.425, abs=.01)
    assert points[:, 0].max() == pytest.approx(1.3545, abs=.01)
