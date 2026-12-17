import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('wall_consolidator', ROOT / 'scripts/wall_consolidator.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def wall_points(y=1.37, x0=-.2, x1=.4, offset=0.):
    xs = np.arange(x0, x1, .01)
    return np.column_stack((xs, np.full(len(xs), y + offset)))


def test_beams_are_placed_in_the_map_by_the_scan_pose():
    pts = m.beams_in_map([1., math.inf, .5], -math.pi / 2, math.pi / 2, .1, 3., (1., 2., math.pi / 2))
    assert pts == pytest.approx(np.array([[2., 2.], [.5, 2.]]))   # beam -90°→+x, beam +90°→-x
    assert len(m.beams_in_map([2.], 0., 1., .1, 3., (0, 0, 0), max_range=1.25)) == 0


def test_cells_are_fixed_only_after_repeated_sightings():
    walls = m.WallCells(min_hits=3)
    for _ in range(2):
        assert walls.add_scan(wall_points()) == []
    assert walls.add_scan(wall_points())
    fixed = set(walls.confirmed)
    assert fixed
    # once fixed, more sightings neither move nor duplicate it
    for _ in range(5):
        walls.add_scan(wall_points())
    assert walls.confirmed == fixed


def test_the_same_wall_seen_a_few_cm_off_is_not_duplicated():
    walls = m.WallCells(min_hits=3, merge_radius=.06)
    for _ in range(3):
        walls.add_scan(wall_points())
    before = len(walls.confirmed)
    for _ in range(10):
        walls.add_scan(wall_points(offset=.04))       # 4 cm off: same wall
    assert len(walls.confirmed) == before
    for _ in range(3):
        walls.add_scan(wall_points(offset=.30))       # 30 cm away: a different wall
    assert len(walls.confirmed) > before


def test_a_single_wall_line_is_one_cell_thick():
    walls = m.WallCells(min_hits=2, resolution=.02)
    for _ in range(2):
        walls.add_scan(wall_points(y=1.371))
    ys = {c[1] for c in walls.confirmed}
    assert len(ys) == 1


def test_save_and_load_keep_the_fixed_walls():
    walls = m.WallCells(min_hits=2)
    for _ in range(2):
        walls.add_scan(wall_points())
    again = m.WallCells(min_hits=2)
    again.load(walls.serialize())
    assert again.confirmed == walls.confirmed
    with pytest.raises(ValueError):
        m.WallCells(resolution=.05).load(walls.serialize())
    points = m.extrude(walls.xy(), step=.05)
    assert points[:, 2].min() == pytest.approx(m.PANEL_BASE_M) and points[:, 2].max() == pytest.approx(m.PANEL_TOP_M)


def test_detections_far_from_room_map_walls_are_never_fixed():
    room = wall_points(y=1.37)                                # the room map has only this wall
    walls = m.WallCells(min_hits=2, reference_xy=room, max_reference_distance=.15)
    diagonal = np.column_stack((np.linspace(0, .4, 40), np.linspace(.16, -.33, 40)))
    for _ in range(5):
        walls.add_scan(diagonal)
        walls.add_scan(wall_points(y=1.27))                   # real wall seen 10 cm short: still allowed
    ys = {round(c[1] * walls.resolution, 2) for c in walls.confirmed}
    assert ys and all(1.25 <= y <= 1.29 for y in ys)               # only the real wall, no diagonal
    loaded = m.WallCells(min_hits=2, reference_xy=room)
    loaded.load(dict(frame_id='map', resolution_m=.02, confirmed_cells=[[10, 5], [10, 68]]))
    assert loaded.prune_outside_reference() == 1 and loaded.confirmed == {(10, 68)}


def test_fresh_nano_marker_fix_confirms_but_stale_or_uncertain_does_not():
    fresh = dict(x_m=.87, y_m=.23, yaw_deg=-87., source='marker', since_marker_s=.4, std_m=.03)
    assert m.nano_fix_confirms(fresh)
    assert not m.nano_fix_confirms(dict(fresh, since_marker_s=5.))
    assert not m.nano_fix_confirms(dict(fresh, std_m=.2))
    assert not m.nano_fix_confirms(dict(source='none'))
    assert not m.nano_fix_confirms(None)
