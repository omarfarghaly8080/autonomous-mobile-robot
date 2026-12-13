from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from cv_bridge import CvBridge
from mct443_perception.lane_detector import LaneDetector
from mct443_perception.obstacle_detector import ObstacleDetector
from sensor_msgs.msg import LaserScan


@pytest.mark.parametrize('offset, expected', [(-10, 0.03), (0, 0.0), (10, -0.03)])
def test_camera_detects_tape_center_and_error_sign(offset, expected):
    frame = np.full((240, 320, 3), 220, dtype=np.uint8)
    for boundary in (100, 220):
        cv2.line(frame, (boundary + offset, 0), (boundary + offset, 239), (0, 0, 0), 10)
    bridge = CvBridge()
    published = []
    detector = SimpleNamespace(
        bridge=bridge,
        get_parameter=lambda key: SimpleNamespace(value={
            'roi_top_ratio': 0.55, 'black_threshold': 80, 'min_contour_area': 50,
            'lane_width_px_nominal': 120, 'px_to_m': 0.003,
        }[key]),
        pub=SimpleNamespace(publish=published.append),
        debug_pub=SimpleNamespace(publish=lambda msg: None),
        _band_centers=LaneDetector._band_centers,
    )
    LaneDetector.cb(detector, bridge.cv2_to_imgmsg(frame, encoding='bgr8'))
    assert published[0].lane_detected
    assert published[0].lateral_error_m == pytest.approx(expected, abs=0.003)


@pytest.mark.parametrize('ranges, expected', [
    ([float('inf'), 0.6, 1.1], 0.6),
    ([float('inf')] * 3, 3.0),
    ([float('-inf'), 0.6, 1.1], 0.0),
    ([float('nan'), 0.6, 1.1], None),
])
def test_obstacle_scan_handles_near_and_invalid_returns(ranges, expected):
    published = []
    detector = SimpleNamespace(
        get_parameter=lambda key: SimpleNamespace(value={
            'distance_threshold_m': 1.5, 'min_valid_range_m': 0.03,
        }[key]),
        pub=SimpleNamespace(publish=published.append),
    )
    scan = LaserScan(range_min=0.02, range_max=3.0, ranges=ranges)
    ObstacleDetector.cb(detector, scan)
    if expected is None:
        assert published == []
    else:
        assert published[0].distance_m == pytest.approx(expected)
        assert published[0].obstacle_detected == (expected < 1.5)
