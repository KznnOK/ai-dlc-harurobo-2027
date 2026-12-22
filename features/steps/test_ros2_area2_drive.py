"""BDD step definitions for 4-wheel omni Xacro validation and ROS 2 Area 2 navigation."""

from __future__ import annotations

from pathlib import Path
import pytest
from pytest_bdd import given, parsers, scenarios, then, when

from sim.eval.robot_runner import is_upright_on_floor
from sim.eval.ros2_runner import (
    Ros2NavigationResult,
    XacroValidationResult,
    run_ros2_area2_navigation_test,
    validate_xacro_to_sdf,
)
from sim.eval.world_runner import CommandResult, validate_sdf
from sim.worlds.field_map import is_in_blue_court, is_in_red_area2

pytestmark = pytest.mark.gazebo

REPO_ROOT = Path(__file__).resolve().parents[2]
ROBOT_HALF_FOOTPRINT_M = 0.25

scenarios("../ros2_area2_drive.feature")


@pytest.fixture
def context() -> dict[str, object]:
    return {}


@given(parsers.parse('4輪オムニロボットのXacro定義 "{xacro_path}" が存在する'))
def xacro_file_exists(context: dict[str, object], xacro_path: str) -> None:
    resolved = (REPO_ROOT / xacro_path).resolve()
    assert resolved.is_file(), f"Xacro file not found: {resolved}"
    context["xacro_path"] = resolved


@when("Xacroを展開してSDFへ変換しワールドを含めてバリデーションする")
def validate_xacro_and_world(context: dict[str, object]) -> None:
    xacro_path = context["xacro_path"]
    assert isinstance(xacro_path, Path)
    context["xacro_result"] = validate_xacro_to_sdf(xacro_path)
    context["world_result"] = validate_sdf(REPO_ROOT / "sim" / "worlds" / "field_with_robot.sdf")


@then("終了コードが 0 であり構文エラーが報告されないこと")
def assert_xacro_and_world_valid(context: dict[str, object]) -> None:
    x_res = context["xacro_result"]
    w_res = context["world_result"]
    assert isinstance(x_res, XacroValidationResult)
    assert isinstance(w_res, CommandResult)
    assert x_res.ok, f"Xacro->URDF->SDF validation failed:\n{x_res.output}"
    assert not w_res.timed_out and w_res.returncode == 0, (
        f"World SDF validation failed (rc={w_res.returncode}):\n{w_res.combined_output}"
    )


@given(parsers.parse('公式準拠フィールドと4輪オムニロボットのワールド "{world_path}" が存在する'))
def official_world_exists(context: dict[str, object], world_path: str) -> None:
    resolved = (REPO_ROOT / world_path).resolve()
    assert resolved.is_file(), f"World file not found: {resolved}"
    context["world_path"] = resolved


@when("ros_gz_bridge と ROS 2 のエリア2進入制御ノードを起動して自律走行させる")
def run_ros2_navigation(context: dict[str, object]) -> None:
    world_path = context["world_path"]
    assert isinstance(world_path, Path)
    context["nav_result"] = run_ros2_area2_navigation_test(world_path)


@then("ロボットがエリア2へ進入し4輪オムニ目標角速度が出力され相手コートへ進入せず転倒しないこと")
def assert_ros2_area2_success(context: dict[str, object]) -> None:
    res = context["nav_result"]
    assert isinstance(res, Ros2NavigationResult)
    assert not res.timed_out, (
        f"ROS 2 navigation timed out. poses={len(res.poses)}, "
        f"last={res.poses[-1] if res.poses else None}\n"
        f"node_log:\n{res.node_output}\nbridge_log:\n{res.bridge_output}\n"
        f"gazebo_log:\n{res.gazebo_output}"
    )
    assert not res.fatal_errors, (
        f"Fatal errors in Gazebo:\n{res.fatal_errors}\n{res.gazebo_output}"
    )
    assert len(res.poses) >= 2, "Expected multiple odometry poses during navigation"

    for pose in res.poses:
        assert is_upright_on_floor(pose), f"Robot tipped or penetrated floor: {pose}"
        assert not is_in_blue_court(
            pose.x,
            pose.y,
            footprint_half_x=ROBOT_HALF_FOOTPRINT_M,
            footprint_half_y=ROBOT_HALF_FOOTPRINT_M,
        ), f"Robot violated opponent Blue court boundary: {pose}"

    final_pose = res.final_pose
    assert is_in_red_area2(final_pose.x, final_pose.y), (
        f"Robot did not enter Red Area 2: final_pose={final_pose}"
    )

    assert len(res.wheel_commands) >= 1, (
        f"Expected /wheel_vel_cmd outputs from ROS 2 node.\nnode_log:\n{res.node_output}"
    )
    assert any(
        any(abs(w) > 0.1 for w in vec) for vec in res.wheel_commands
    ), f"Expected non-zero 4-wheel omni speed command, got: {res.wheel_commands[:5]}"
