import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('wall_scan_panels', ROOT / 'scripts/wall_scan_panels.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def test_each_valid_beam_becomes_a_floor_to_top_column():
    ranges = [.5, math.inf, .05, 1.0]           # second missing, third below range_min
    pts = m.panel_points(ranges, -math.pi / 4, math.pi / 4, .15, 3., camera_height=.099, step=.05)
    columns = {(round(float(x), 4), round(float(y), 4)) for x, y in pts[:, :2]}
    assert columns == {(round(.5 * math.cos(-math.pi / 4), 4), round(.5 * math.sin(-math.pi / 4), 4)),
                       (round(1.0 * math.cos(math.pi / 2), 4), 1.0)}
    assert pts[:, 2].min() == pytest.approx(m.PANEL_BASE_M - .099)
    assert pts[:, 2].max() == pytest.approx(m.PANEL_TOP_M - .099)


def test_beam_stride_thins_columns():
    pts = m.panel_points(np.full(10, 1.), 0., .01, .1, 3., beam_stride=5)
    assert len(np.unique(pts[:, 1].round(5))) == 2
