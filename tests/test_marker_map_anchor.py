import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from marker_map_anchor import anchor, compose  # noqa: E402


def test_anchor_maps_odom_pose_onto_marker_pose():
    map_base = (0.6, 0.84, math.radians(-64))
    odom_base = (0.2, -0.1, math.radians(30))
    result = compose(anchor(map_base, odom_base), odom_base)
    assert np.allclose(result[:2], map_base[:2]) and math.isclose(result[2], map_base[2])
