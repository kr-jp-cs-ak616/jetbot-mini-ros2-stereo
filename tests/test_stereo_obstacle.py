import importlib.util
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('stereo_obstacle', ROOT / 'scripts/stereo_obstacle.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

HEIGHT = .099


def geometry():
    cal = {s: yaml.safe_load((ROOT / f'calibration/{s}.yaml').read_text()) for s in ('left', 'right')}
    return m.stereo_geometry(cal['left']['projection_matrix']['data'],
                             cal['right']['projection_matrix']['data'],
                             cal['left']['rectification_matrix']['data'])


def render(g, wall_m=None, floor=True, scale=m.SCALE, pitch_deg=0.):
    """Half-resolution disparity of the floor and an optional wall straight ahead,
    seen by a camera tilted down by pitch_deg."""
    h, w = int(480 * scale), int(640 * scale)
    rows, cols = np.indices((h, w))
    rays = np.stack(((cols - g['cx'] * scale) / (g['fx'] * scale),
                     (rows - g['cy'] * scale) / (g['fy'] * scale), np.ones((h, w))), axis=-1)
    physical = m.level_points((rays @ g['rotation']).reshape(-1, 3), pitch_deg).reshape(h, w, 3)
    depth = np.full((h, w), np.inf)
    if floor:
        down = physical[..., 1]
        t = np.where(down > 1e-6, HEIGHT / np.maximum(down, 1e-6), np.inf)
        depth = np.minimum(depth, t)
    if wall_m is not None:
        t = np.where(physical[..., 2] > 1e-6, wall_m / physical[..., 2], np.inf)
        depth = np.minimum(depth, t)
    disparity = g['fx'] * scale * g['baseline'] / depth
    disparity[~np.isfinite(depth) | (disparity >= m.NUM_DISPARITIES)] = np.nan
    return disparity


def classify(g, disparity, distance=.60, pitch_deg=0.):
    xyz, _, _ = m.points_from_disparity(disparity, g)
    return m.corridor_clearance(xyz, HEIGHT, g['baseline'] / 2, distance, pitch_deg)


def test_geometry_from_calibration():
    g = geometry()
    assert g['baseline'] == pytest.approx(.109, abs=.002)
    assert g['fx'] > 800


def test_open_floor_is_clear():
    g = geometry()
    assert classify(g, render(g))['state'] == 'clear'


def test_wall_close_ahead_blocks_with_distance():
    g = geometry()
    result = classify(g, render(g, wall_m=.50))
    assert result['state'] == 'blocked'
    assert result['clearance_m'] == pytest.approx(.50, abs=.04)


def test_far_wall_still_clear():
    g = geometry()
    assert classify(g, render(g, wall_m=1.2))['state'] == 'clear'


def test_textureless_view_is_unknown_not_clear():
    g = geometry()
    empty = np.full((240, 320), np.nan)
    assert classify(g, empty)['state'] == 'unknown'
    # A plain wall at 0.5 m that gives no depth hides the floor beyond it.
    disparity = render(g, wall_m=.50)
    wall_only = render(g, wall_m=.50, floor=False)
    disparity[np.isfinite(wall_only) & (np.abs(disparity - wall_only) < 1e-9)] = np.nan
    assert classify(g, disparity)['state'] == 'unknown'


def test_newest_synchronized_pair():
    lefts = [(1.00, 'L1'), (1.066, 'L2'), (1.133, 'L3')]
    rights = [(1.01, 'R1'), (1.07, 'R2')]
    assert m.newest_pair(lefts, rights) == ((1.066, 'L2'), (1.07, 'R2'))
    assert m.newest_pair([(1.0, 'L')], [(1.2, 'R')]) is None


@pytest.mark.parametrize('true_pitch, assumed_pitch', [(3.5, 3.5), (3.5, 0.), (6., 3.5), (0., 3.5)])
def test_tilted_camera_floor_is_not_an_obstacle(true_pitch, assumed_pitch):
    """12-08 real run: floor read as blocked at 0.34-0.38 m with a 3.5 deg tilt assumed as 0."""
    g = geometry()
    result = classify(g, render(g, pitch_deg=true_pitch), pitch_deg=assumed_pitch)
    assert result['state'] == 'clear'
    assert result['floor_fitted']
    blocked = classify(g, render(g, wall_m=.5, pitch_deg=true_pitch), pitch_deg=assumed_pitch)
    assert blocked['state'] == 'blocked'
    assert blocked['clearance_m'] == pytest.approx(.5, abs=.05)
