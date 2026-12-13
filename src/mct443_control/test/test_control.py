from types import SimpleNamespace

import pytest
from mct443_control.motion_controller import MotionController, PID
from mct443_control.task_state_machine import LaneBehavior
from rclpy.time import Time


def test_pid_bounds_output_and_prevents_integral_windup():
    pid = PID(1.0, 2.0, 0.0, 0.5)
    for _ in range(20):
        assert pid.step(2.0, 0.1) == 0.5
    assert pid.step(0.0, 0.1) == 0.0
    pid.reset()
    assert pid.step(-0.1, 0.1) == pytest.approx(-0.12)


def test_lane_changes_require_range_and_rearm_after_clearance():
    behavior = LaneBehavior(True)
    centers = {'RIGHT_LANE': 0.0, 'LEFT_LANE': 0.4}

    def update(y, distance, now):
        behavior.update(y, distance, now, centers, 1.05, 1.2, 0.45)

    update(0.0, 2.0, 0.0)
    assert behavior.target == 'RIGHT_LANE'
    update(0.0, 0.9, 0.1)
    assert behavior.target == 'LEFT_LANE'
    update(0.4, 0.5, 1.5)
    assert behavior.target == 'LEFT_LANE'
    update(0.4, 2.0, 2.0)
    update(0.4, 2.0, 2.5)
    update(0.4, 0.8, 2.6)
    assert behavior.target == 'RIGHT_LANE'


def test_single_lane_ignores_lane_switch_triggers():
    behavior = LaneBehavior(False)
    behavior.update(0.0, 0.3, 0.0, {}, 1.05, 1.2, 0.45)
    assert behavior.target == 'CENTER'


@pytest.mark.parametrize('latched,distance,stale', [
    (True, 3.0, False),
    (False, 0.12, False),
    (False, float('nan'), False),
    (False, 3.0, True),
])
def test_motion_controller_inhibits_unsafe_commands(latched, distance, stale):
    now = Time(seconds=2)
    fresh = Time(seconds=1.9)
    stop_calls = []
    controller = SimpleNamespace(
        wall_clock=SimpleNamespace(now=lambda: now),
        previous=fresh,
        stop_latched=latched,
        param={'sensor_timeout_sec': 0.55, 'emergency_distance_m': 0.16}.__getitem__,
        samples={
            'pose': (Time(seconds=1) if stale else fresh, None),
            'lane': (fresh, None),
            'range': (fresh, SimpleNamespace(distance_m=distance)),
            'state': (fresh, SimpleNamespace(data='CENTER')),
        },
        stop=lambda: stop_calls.append(True),
    )
    MotionController.step(controller)
    assert stop_calls == [True]
