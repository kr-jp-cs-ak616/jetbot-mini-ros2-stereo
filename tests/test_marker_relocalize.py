import importlib.util
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'tests'))
spec = importlib.util.spec_from_file_location('marker_relocalize', ROOT / 'scripts/marker_relocalize.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
from test_explore_localize import synthetic_observation  # noqa: E402

MARKERS = ROOT / 'docs/markers/map2-markers.json'


def test_marker_list_includes_25_facing_minus_x():
    markers = m.load_markers(MARKERS)
    assert set(markers) == {22, 23, 24, 25}
    assert (markers[25]['x_m'], markers[25]['y_m']) == pytest.approx((1.355, 1.023))
    assert markers[25]['normal_yaw_deg'] == pytest.approx(180.)


def test_gate_publishes_then_waits_and_skips_when_amcl_agrees():
    gate = m.FixGate(min_interval=3., min_correction=.03, min_yaw_correction_deg=3.)
    fix = dict(x=.40, y=1.04, yaw=0.)
    assert gate.decide(fix, (.31, 1.03, math.radians(24)), 10.)[0] == 'publish'
    assert gate.decide(fix, (.31, 1.03, math.radians(24)), 11.)[0] == 'recent'
    assert gate.decide(fix, (.41, 1.04, math.radians(1)), 14.)[0] == 'agrees'
    # yaw alone off by more than the threshold still resets
    assert gate.decide(fix, (.40, 1.04, math.radians(8)), 14.)[0] == 'publish'
    # no AMCL pose yet: always publish once the interval passed
    assert gate.decide(fix, None, 20.)[0] == 'publish'


def test_best_fix_prefers_the_closer_stable_marker():
    cv2 = pytest.importorskip('cv2')
    markers = m.load_markers(MARKERS)
    near = [(0., synthetic_observation(.40, 1.04, 0., markers[25], cv2)) for _ in range(8)]
    far = [(0., synthetic_observation(.40, 1.04, math.radians(-90), markers[24], cv2)) for _ in range(8)]
    (marker_id, fix), reasons = m.best_fix({25: near, 24: far}, markers)
    assert reasons is None and marker_id == 25
    assert (fix['x'], fix['y']) == pytest.approx((.40, 1.04), abs=1e-6)
    best, reasons = m.best_fix({25: near[:3]}, markers)
    assert best is None and reasons == {25: 'too_few_observations'}
