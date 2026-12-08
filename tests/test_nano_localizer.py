import importlib.util
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
spec = importlib.util.spec_from_file_location('nano_localizer', ROOT / 'scripts/nano_localizer.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
from test_explore_localize import synthetic_observation  # noqa: E402

MARKERS = ROOT / 'docs/markers/map2-markers.json'
RATES = dict(forward=.1, backward=.1, left=90., right=90.)


def test_marker_fix_matches_the_camera_pose():
    cv2 = pytest.importorskip('cv2')
    markers = m.load_markers(MARKERS)
    obs = [synthetic_observation(.61, .84, math.radians(-64), markers[24], cv2) for _ in range(5)]
    fix, reason = m.stable_fix(obs, markers[24])
    assert reason is None
    assert (fix['x'], fix['y']) == pytest.approx((.61, .84), abs=1e-6)
    assert math.degrees(fix['yaw']) == pytest.approx(-64, abs=1e-6)
    assert m.stable_fix(obs[:3], markers[24]) == (None, 'too_few_observations')


def test_tracker_holds_still_turns_in_place_and_resets_on_marker():
    t = m.PoseTracker(RATES)
    t.advance(1.)
    assert t.report(0.)['source'] == 'none'
    t.fix(24, dict(x=.6, y=.8, yaw=0.), now=10.)
    t.set_motion('stop')
    t.advance(5.)
    assert t.pose == (.6, .8, 0.) and t.report(15.)['source'] == 'marker'
    t.set_motion('left')
    for _ in range(10):
        t.advance(.1)
    assert t.pose[:2] == pytest.approx((.6, .8)) and math.degrees(t.pose[2]) == pytest.approx(90.)
    report = t.report(16.)
    assert report['source'] == 'motor' and report['since_marker_s'] == 6.
    assert report['std_m'] > .03
    t.set_motion('forward')
    t.advance(.2)
    assert t.pose[:2] == pytest.approx((.6, .82))
    t.fix(25, dict(x=.45, y=1.03, yaw=0.), now=20.)
    assert t.report(20.)['std_m'] == pytest.approx(.03)


def test_long_status_gaps_are_capped():
    t = m.PoseTracker(RATES)
    t.fix(24, dict(x=0., y=0., yaw=0.), now=0.)
    t.set_motion('forward')
    t.advance(10.)              # Wi-Fi or status gap: integrate at most 0.3 s
    assert t.pose[0] == pytest.approx(.03)


def test_ambiguous_marker_solution_follows_the_tracked_yaw():
    cv2 = pytest.importorskip('cv2')
    anchor = m.load_markers(MARKERS)[24]
    good = synthetic_observation(.99, .41, math.radians(-90), anchor, cv2)
    flip = synthetic_observation(.68, .62, math.radians(-73), anchor, cv2)
    cands = [(.40, good['rotation_vector_rad'], good['center_optical_m']),
             (.45, flip['rotation_vector_rad'], flip['center_optical_m'])]
    assert m.choose_solution(cands, anchor) is None                       # ambiguous, nothing tracked yet
    pick = m.choose_solution(cands, anchor, previous_yaw=math.radians(-70))
    assert math.degrees(pick[3][2]) == pytest.approx(-73, abs=1e-6)
    pick = m.choose_solution(cands, anchor, previous_yaw=math.radians(-88))
    assert math.degrees(pick[3][2]) == pytest.approx(-90, abs=1e-6)
    clear = [(.3, good['rotation_vector_rad'], good['center_optical_m']),
             (1.5, flip['rotation_vector_rad'], flip['center_optical_m'])]
    assert m.choose_solution(clear, anchor)[3][:2] == pytest.approx((.99, .41), abs=1e-6)
