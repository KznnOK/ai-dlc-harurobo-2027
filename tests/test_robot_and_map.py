"""Lightweight unit tests for robot SDF limits, field_map zones, and robot_runner helpers."""

from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET
import pytest

from sim.eval.robot_runner import (
    OdometryStreamParser,
    RobotPose,
    build_publish_twist_command,
    build_read_odometry_command,
    build_stream_odometry_command,
    format_twist_msg,
    is_upright_on_floor,
    parse_odometry_text,
    quaternion_to_rpy,
)
from sim.eval.world_runner import build_gazebo_env
from sim.worlds.field_map import (
    BLUE_COURT,
    COMMON_ZONES,
    MAX_INITIAL_SIZE_M,
    MAX_ROBOT_MASS_KG,
    RED_AREA2,
    RED_SPAWN_XY,
    RED_START_ZONE,
    is_in_blue_court,
    is_in_red_area2,
    is_in_red_start_zone,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
ROBOT_SDF = REPO_ROOT / "sim" / "robot" / "harurobo" / "model.sdf"
ROBOT_CONFIG = REPO_ROOT / "sim" / "robot" / "harurobo" / "model.config"
ROBOT_WORLD_SDF = REPO_ROOT / "sim" / "worlds" / "field_with_robot.sdf"


def test_robot_model_respects_rulebook_initial_size_and_mass_limits() -> None:
    assert ROBOT_CONFIG.is_file()
    assert ROBOT_SDF.is_file()

    root = ET.parse(ROBOT_SDF).getroot()
    assert root.tag == "sdf"
    model = root.find("model[@name='harurobo']")
    assert model is not None

    total_mass = sum(float(m.text) for m in model.findall(".//inertial/mass") if m.text)
    assert math.isclose(total_mass, 10.0, abs_tol=1e-6)
    assert 0.0 < total_mass <= MAX_ROBOT_MASS_KG

    size_text = model.findtext(".//collision[@name='chassis_collision']/geometry/box/size")
    assert size_text is not None
    dims = [float(v) for v in size_text.split()]
    assert len(dims) == 3
    assert all(0.0 < d <= MAX_INITIAL_SIZE_M for d in dims)

    # 4 omni wheels with diameter 125mm (radius 0.0625m)
    wheel_radii = [
        float(r.text)
        for r in model.findall(".//visual/geometry/cylinder/radius")
        if r.text and math.isclose(float(r.text), 0.0625, abs_tol=1e-4)
    ]
    assert len(wheel_radii) == 4

    plugins = {
        (p.attrib.get("filename"), p.attrib.get("name"))
        for p in model.findall("plugin")
    }
    assert (
        "ignition-gazebo-velocity-control-system",
        "ignition::gazebo::systems::VelocityControl",
    ) in plugins
    assert (
        "ignition-gazebo-odometry-publisher-system",
        "ignition::gazebo::systems::OdometryPublisher",
    ) in plugins


def test_field_with_robot_world_spawns_inside_red_start_zone() -> None:
    assert ROBOT_WORLD_SDF.is_file()
    root = ET.parse(ROBOT_WORLD_SDF).getroot()
    world = root.find("world[@name='harurobo_field']")
    assert world is not None

    field_pose = [float(v) for v in (world.findtext("model[@name='field']/pose") or "").split()]
    assert field_pose == [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    include = world.find("include")
    assert include is not None
    assert (include.findtext("uri") or "").strip() == "model://harurobo"
    spawn_pose = [float(v) for v in (include.findtext("pose") or "").split()]
    assert len(spawn_pose) == 6
    assert is_in_red_start_zone(spawn_pose[0], spawn_pose[1])
    assert spawn_pose[2] >= 0.0


def test_field_map_zone_checks() -> None:
    sx, sy = RED_SPAWN_XY
    assert is_in_red_start_zone(sx, sy)
    assert not is_in_red_area2(sx, sy)
    assert not is_in_blue_court(sx, sy, footprint_half_x=0.25, footprint_half_y=0.25)

    # Point clearly inside Red Area 2
    assert is_in_red_area2(1.40, 1.40)
    assert not is_in_red_start_zone(1.40, 1.40)

    # Orthographic projection check against opponent Blue court (X > 3.519m)
    assert not is_in_blue_court(3.20, 1.50, footprint_half_x=0.25, footprint_half_y=0.25)
    assert is_in_blue_court(3.30, 1.50, footprint_half_x=0.25, footprint_half_y=0.25)
    assert is_in_blue_court(BLUE_COURT.center[0], BLUE_COURT.center[1])

    # Common zones 1..12 ordered monotonically in +Y
    assert len(COMMON_ZONES) == 12
    for idx in range(1, 12):
        assert COMMON_ZONES[idx].center[1] < COMMON_ZONES[idx + 1].center[1]
    assert RED_START_ZONE.y_max <= RED_AREA2.y_min


def test_build_gazebo_env_includes_robot_model_dir() -> None:
    env = build_gazebo_env(ROBOT_WORLD_SDF, base_env={})
    robot_dir = str((REPO_ROOT / "sim" / "robot").resolve())
    world_dir = str((REPO_ROOT / "sim" / "worlds").resolve())
    for var_name in ("IGN_GAZEBO_RESOURCE_PATH", "SDF_PATH", "GAZEBO_MODEL_PATH"):
        entries = env[var_name].split(":")
        assert world_dir in entries
        assert robot_dir in entries


def test_quaternion_to_rpy() -> None:
    r, p, y = quaternion_to_rpy(0.0, 0.0, 0.0, 1.0)
    assert math.isclose(r, 0.0, abs_tol=1e-9)
    assert math.isclose(p, 0.0, abs_tol=1e-9)
    assert math.isclose(y, 0.0, abs_tol=1e-9)

    # +90 deg yaw around Z
    r, p, y = quaternion_to_rpy(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert math.isclose(r, 0.0, abs_tol=1e-6)
    assert math.isclose(p, 0.0, abs_tol=1e-6)
    assert math.isclose(y, math.pi / 2, abs_tol=1e-6)


def test_parse_odometry_text_full_and_sparse_zero_fields() -> None:
    full_msg = """
header {
  stamp {
    sec: 2
    nsec: 500000000
  }
}
pose {
  position {
    x: 2.21
    y: 1.26
    z: 1.5e-04
  }
  orientation {
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0
  }
}
"""
    pose = parse_odometry_text(full_msg)
    assert math.isclose(pose.sim_time, 2.5, abs_tol=1e-9)
    assert math.isclose(pose.x, 2.21, abs_tol=1e-6)
    assert math.isclose(pose.y, 1.26, abs_tol=1e-6)
    assert math.isclose(pose.z, 0.00015, abs_tol=1e-9)
    assert is_upright_on_floor(pose)

    # Protobuf omits zero fields (e.g. sec=0, x/y/z=0)
    sparse_msg = """
header {
  stamp {
    nsec: 200000000
  }
}
pose {
  position {
    x: 0.369
    y: 0.35
  }
  orientation {
    w: 1
  }
}
"""
    sparse = parse_odometry_text(sparse_msg)
    assert math.isclose(sparse.sim_time, 0.2, abs_tol=1e-9)
    assert math.isclose(sparse.z, 0.0, abs_tol=1e-9)
    assert is_upright_on_floor(sparse)

    with pytest.raises(ValueError):
        parse_odometry_text("header { stamp { sec: 1 } }")


def test_twist_and_stability_helpers() -> None:
    assert "x: 0.8000" in format_twist_msg(vx=0.8)
    cmd = build_publish_twist_command("/model/harurobo/cmd_vel", vx=0.5, vy=-0.2)
    assert cmd[:6] == ["ign", "topic", "-t", "/model/harurobo/cmd_vel", "-m", "ignition.msgs.Twist"]
    assert build_read_odometry_command("/model/harurobo/odometry") == [
        "ign",
        "topic",
        "-e",
        "-n",
        "1",
        "-t",
        "/model/harurobo/odometry",
    ]

    ok = RobotPose(1.0, 0.4, 0.35, 0.001, 0.01, -0.02, 0.0)
    tipped = RobotPose(1.0, 0.4, 0.35, 0.001, 0.5, 0.0, 0.0)
    sunk = RobotPose(1.0, 0.4, 0.35, -0.10, 0.0, 0.0, 0.0)
    assert is_upright_on_floor(ok)
    assert not is_upright_on_floor(tipped)
    assert not is_upright_on_floor(sunk)


def test_odometry_stream_parser_multi_message() -> None:
    assert build_stream_odometry_command("/model/harurobo/odometry") == [
        "stdbuf",
        "-oL",
        "ign",
        "topic",
        "-e",
        "-t",
        "/model/harurobo/odometry",
    ]
    stream_text = """header {
  stamp {
    sec: 1
    nsec: 0
  }
}
pose {
  position {
    x: 0.5
    y: 0.35
  }
  orientation {
    w: 1
  }
}

header {
  stamp {
    sec: 1
    nsec: 500000000
  }
}
pose {
  position {
    x: 1.0
    y: 0.35
  }
  orientation {
    w: 1
  }
}

"""
    parser = OdometryStreamParser()
    parsed = [p for line in stream_text.splitlines() if (p := parser.feed_line(line)) is not None]
    assert len(parsed) == 2
    assert math.isclose(parsed[0].x, 0.5, abs_tol=1e-6)
    assert math.isclose(parsed[1].x, 1.0, abs_tol=1e-6)
    assert math.isclose(parsed[1].sim_time, 1.5, abs_tol=1e-9)
