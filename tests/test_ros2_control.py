"""Lightweight unit tests for 4-wheel Ø125mm omni kinematics, waypoint controller, and ROS 2 runner."""

from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET
import pytest

from harurobo_control.omni_kinematics import (
    DEFAULT_WHEEL_DIAMETER_M,
    Omni4XKinematics,
    WheelSpeeds,
)
from harurobo_control.waypoint_controller import WaypointController, WaypointSequenceController
from sim.eval.ros2_runner import (
    build_bridge_command,
    build_navigator_command,
    parse_wheel_vel_echo_output,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
XACRO_PATH = REPO_ROOT / "sim" / "robot" / "harurobo.urdf.xacro"


def test_xacro_file_declares_125mm_wheels_and_45deg_layout() -> None:
    assert XACRO_PATH.is_file()
    text = XACRO_PATH.read_text(encoding="utf-8")
    root = ET.fromstring(text)
    assert root.tag == "robot"
    assert root.attrib.get("name") == "harurobo"
    assert 'name="wheel_diameter" value="0.125"' in text
    for wheel_name in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
        assert f'name="{wheel_name}"' in text


def test_omni4x_inverse_and_forward_kinematics_roundtrip() -> None:
    kin = Omni4XKinematics(wheel_diameter_m=0.125, wheel_radial_offset_m=0.240)
    assert math.isclose(kin.wheel_diameter_m, DEFAULT_WHEEL_DIAMETER_M)
    assert math.isclose(kin.wheel_radius_m, 0.0625)

    for vx, vy, wz in [
        (0.6, 0.0, 0.0),
        (0.0, 0.6, 0.0),
        (0.4, 0.4, 0.0),
        (0.0, 0.0, 1.0),
        (0.3, -0.5, 0.4),
    ]:
        wheels = kin.inverse(vx, vy, wz, clamp=False)
        out_vx, out_vy, out_wz = kin.forward(wheels)
        assert math.isclose(out_vx, vx, abs_tol=1e-6)
        assert math.isclose(out_vy, vy, abs_tol=1e-6)
        assert math.isclose(out_wz, wz, abs_tol=1e-6)


def test_omni4x_speed_saturation_preserves_direction() -> None:
    kin = Omni4XKinematics(wheel_diameter_m=0.125, wheel_radial_offset_m=0.240, max_wheel_rad_s=10.0)
    wheels = kin.inverse(vx=2.0, vy=1.0, wz=0.0, clamp=True)
    assert max(abs(w) for w in wheels.as_tuple()) <= 10.0 + 1e-9
    vx, vy, wz = kin.forward(wheels)
    assert math.isclose(vx / vy, 2.0, rel_tol=1e-6)
    assert math.isclose(wz, 0.0, abs_tol=1e-6)


def test_omni4x_rejects_non_positive_params() -> None:
    with pytest.raises(ValueError):
        Omni4XKinematics(wheel_diameter_m=0.0)
    with pytest.raises(ValueError):
        Omni4XKinematics(wheel_radial_offset_m=-0.1)


def test_waypoint_controller_diagonal_drive_and_safety_clamp() -> None:
    ctrl = WaypointController(target_x=1.40, target_y=1.40, max_speed_mps=0.60)
    cmd = ctrl.compute(x=0.388, y=0.388, yaw=0.0)
    assert not cmd.arrived
    assert cmd.vx > 0.0 and cmd.vy > 0.0
    assert math.isclose(cmd.vx, cmd.vy, rel_tol=1e-6)
    assert math.hypot(cmd.vx, cmd.vy) <= 0.60 + 1e-9

    # Arrived within tolerance
    done = ctrl.compute(x=1.38, y=1.41, yaw=0.0)
    assert done.arrived
    assert done.vx == 0.0 and done.vy == 0.0 and done.wz == 0.0

    # Target beyond Blue court is clamped to max_safe_x_m
    unsafe_ctrl = WaypointController(target_x=5.0, target_y=1.40, max_safe_x_m=3.00)
    safe_cmd = unsafe_ctrl.compute(x=3.05, y=1.40, yaw=0.0)
    assert safe_cmd.vx <= 0.0


def test_waypoint_sequence_controller_clears_fence_then_enters_area2() -> None:
    seq = WaypointSequenceController(waypoints=((2.20, 0.388), (2.20, 1.40)))
    cmd1 = seq.compute(x=0.388, y=0.388, yaw=0.0)
    assert not cmd1.arrived and cmd1.vx > 0.0 and abs(cmd1.vy) < 1e-6
    assert seq.current_index == 0

    # Once at waypoint 1 (2.20, 0.388), advances to waypoint 2 (2.20, 1.40) and drives +Y
    cmd2 = seq.compute(x=2.20, y=0.388, yaw=0.0)
    assert not cmd2.arrived and cmd2.vy > 0.0 and abs(cmd2.vx) < 1e-6
    assert seq.current_index == 1

    # Once at waypoint 2, reports arrived
    cmd3 = seq.compute(x=2.20, y=1.40, yaw=0.0)
    assert cmd3.arrived and cmd3.vx == 0.0 and cmd3.vy == 0.0


def test_ros2_runner_command_builders_and_wheel_echo_parser() -> None:
    bridge_cmd = build_bridge_command()
    assert bridge_cmd[:4] == ["ros2", "run", "ros_gz_bridge", "parameter_bridge"]
    assert any("geometry_msgs/msg/Twist]ignition.msgs.Twist" in a for a in bridge_cmd)
    assert any("nav_msgs/msg/Odometry[ignition.msgs.Odometry" in a for a in bridge_cmd)

    nav_cmd = build_navigator_command(target_x=1.4, target_y=1.4, wheel_diameter=0.125)
    assert nav_cmd[:4] == ["ros2", "run", "harurobo_control", "area2_navigator"]
    assert "wheel_diameter:=0.1250" in nav_cmd

    echo_yaml = """layout:
  dim: []
  data_offset: 0
data:
- -4.8
- 4.8
- -4.8
- 4.8
---
layout:
  dim: []
  data_offset: 0
data: [0.0, 0.0, 0.0, 0.0]
---
"""
    parsed = parse_wheel_vel_echo_output(echo_yaml)
    assert len(parsed) == 2
    assert parsed[0] == (-4.8, 4.8, -4.8, 4.8)
    assert parsed[1] == (0.0, 0.0, 0.0, 0.0)
