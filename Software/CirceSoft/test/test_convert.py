"""Conversions between ROS conventions and the CirceSoft protocol (circebot_values_ros)."""

import math

from circe_comm.circebot_values_ros import _finite as finite
from circe_comm.circebot_values_ros import body_to_world, yaw_from_quat, yaw_to_heading_deg
import pytest


def test_heading_is_clockwise_from_plus_y():
    assert yaw_to_heading_deg(0.0) == pytest.approx(90.0)               # facing +x
    assert yaw_to_heading_deg(math.pi / 2) == pytest.approx(0.0)        # facing +y
    assert yaw_to_heading_deg(-math.pi / 2) == pytest.approx(180.0)     # facing -y
    assert yaw_to_heading_deg(math.pi) == pytest.approx(270.0)          # facing -x
    assert 0.0 <= yaw_to_heading_deg(1.0e-9 + math.pi / 2) < 360.0


def test_body_velocity_rotates_into_world():
    vx, vy, vz = body_to_world(1.0, 0.0, 0.2, math.pi / 2)     # forward while facing +y
    assert (vx, vy, vz) == pytest.approx((0.0, 1.0, 0.2))
    vx, vy, _ = body_to_world(0.0, 1.0, 0.0, math.pi / 2)      # sliding left while facing +y
    assert (vx, vy) == pytest.approx((-1.0, 0.0))


def test_yaw_from_quaternion():
    for yaw in (0.0, 0.3, math.pi / 2, -2.5):
        assert yaw_from_quat(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(yaw)


def test_finite_replaces_nan_and_inf():
    assert finite(1.5) == 1.5
    assert finite(float('nan')) == 0.0
    assert finite(float('inf'), 7.0) == 7.0
    assert finite(None, -1.0) == -1.0
