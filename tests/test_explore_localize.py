import importlib.util
import math
from pathlib import Path
import random

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('explore_localize', ROOT / 'scripts/explore_localize.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

SURVEY = ROOT / 'docs/results/2026-11-25/wall-and-position-results.json'


def test_survey_markers_load_in_map_frame():
    markers = m.load_markers(SURVEY)
    assert set(markers) >= {22, 23, 24}
    assert markers[22]['normal_yaw_deg'] == pytest.approx(0.)
    assert markers[23]['normal_yaw_deg'] == pytest.approx(180.)
    assert markers[24]['normal_yaw_deg'] == pytest.approx(90.)
    assert markers[22]['side_m'] == pytest.approx(.10)


def scan(front=1.0, left=2.0, right=1.0):
    angles = np.radians(np.arange(-45, 46))
    ranges = np.where(np.abs(np.degrees(angles)) <= 20, front,
                      np.where(angles > 0, left, right)).astype(float)
    return ranges, math.radians(-45), math.radians(1), .15, 5.


def test_front_clearance_requires_complete_forward_view():
    ranges, *geometry = scan(front=.8)
    assert m.front_clearance(ranges, *geometry) == pytest.approx(.8)
    ranges[45] = math.inf
    assert m.front_clearance(ranges, *geometry) is None


def test_step_choice():
    rng = random.Random(0)
    ranges, a0, da, _, rmax = scan(front=1., left=2., right=.5)
    assert m.choose_step(1., m.side_openness(ranges, a0, da, rmax), 0, rng) == ('forward', 0)
    assert m.choose_step(.5, m.side_openness(ranges, a0, da, rmax), 0, rng) == ('turn', 1)
    assert m.choose_step(None, None, -1, rng) == ('turn', -1)
    assert m.choose_step(None, None, 0, rng)[1] in (-1, 1)


def synthetic_observation(cam_x, cam_y, cam_yaw, anchor, cv2, noise_px=0.):
    forward = np.array([math.cos(cam_yaw), math.sin(cam_yaw), 0.])
    right = np.array([math.sin(cam_yaw), -math.cos(cam_yaw), 0.])
    map_from_optical = np.column_stack((right, [0, 0, -1.], forward))
    n = math.radians(anchor['normal_yaw_deg'])
    normal = np.array([math.cos(n), math.sin(n), 0.])
    map_from_tag = np.column_stack((np.cross([0, 0, 1.], normal), [0, 0, 1.], normal))
    rvec = cv2.Rodrigues(map_from_optical.T @ map_from_tag)[0].ravel()
    t = map_from_optical.T @ (np.array([anchor['x_m'], anchor['y_m'], .07]) - [cam_x, cam_y, .099])
    return dict(rotation_vector_rad=rvec.tolist(), center_optical_m=t.tolist(),
                corners_px=[[100 + noise_px, 100], [150, 100], [150, 150], [100, 150]],
                range_m=float(np.linalg.norm(t)))


def test_rodrigues_and_fix_match_known_pose():
    cv2 = pytest.importorskip('cv2')
    vec = [.3, -1.1, .4]
    assert np.allclose(m.rodrigues(vec), cv2.Rodrigues(np.array(vec))[0])
    anchor = m.load_markers(SURVEY)[22]
    obs = [synthetic_observation(.55, .04, math.radians(-176), anchor, cv2) for _ in range(8)]
    fix, reason = m.stable_fix(obs, anchor)
    assert reason is None
    assert (fix['x'], fix['y']) == pytest.approx((.55, .04), abs=1e-6)
    assert math.degrees(fix['yaw']) == pytest.approx(-176, abs=1e-6)


def test_fix_rejects_few_or_moving_observations():
    cv2 = pytest.importorskip('cv2')
    anchor = m.load_markers(SURVEY)[22]
    obs = [synthetic_observation(.55, .04, math.pi, anchor, cv2) for _ in range(3)]
    assert m.stable_fix(obs, anchor) == (None, 'too_few_observations')
    obs = [synthetic_observation(.55, .04, math.pi, anchor, cv2, noise_px=i * 3) for i in range(8)]
    assert m.stable_fix(obs, anchor) == (None, 'marker_moving_in_image')
