import math

import numpy as np
import pytest
from mct443_localization.pose_estimator import PlanarEKF


def test_ekf_predicts_forward_motion_and_applies_imu_correction():
    ekf = PlanarEKF()
    ekf.predict(0.4, 0.0, 0.1, [0.0001, 0.0001, 0.02])
    assert ekf.state[0] == pytest.approx(0.04)
    assert ekf.state[1] == pytest.approx(0.0)
    before = ekf.covariance[2, 2]
    ekf.correct_heading(0.1, 0.0025)
    assert 0 < ekf.state[2] < 0.1
    assert 0 < ekf.covariance[2, 2] < before
    assert np.all(np.linalg.eigvalsh(ekf.covariance) > 0)


def test_ekf_wraps_heading_innovation():
    ekf = PlanarEKF()
    ekf.state[2] = math.pi - 0.01
    ekf.correct_heading(-math.pi + 0.01, 0.0025)
    assert abs(ekf.state[2]) > 3.1
