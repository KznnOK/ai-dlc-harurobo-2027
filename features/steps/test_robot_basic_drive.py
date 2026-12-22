"""BDD step definitions for robot spawn stability and basic Area 2 entry drive."""

from __future__ import annotations

from pathlib import Path
import pytest
from pytest_bdd import given, parsers, scenarios, then, when

from sim.eval.robot_runner import (
    DriveEvaluationResult,
    is_upright_on_floor,
    run_area2_entry_drive_test,
    run_idle_stability_test,
)
from sim.eval.world_runner import CommandResult, validate_sdf
from sim.worlds.field_map import (
    is_in_blue_court,
    is_in_red_area2,
    is_in_red_start_zone,
)

pytestmark = pytest.mark.gazebo

REPO_ROOT = Path(__file__).resolve().parents[2]
ROBOT_HALF_FOOTPRINT_M = 0.25

scenarios("../robot_basic_drive.feature")


@pytest.fixture
def context() -> dict[str, object]:
    return {}


@given(parsers.parse('ロボット込みワールドファイル "{world_path}" が存在する'))
def robot_world_exists(context: dict[str, object], world_path: str) -> None:
    resolved = (REPO_ROOT / world_path).resolve()
    assert resolved.is_file(), f"World file not found: {resolved}"
    context["world_path"] = resolved


@when("SDFバリデータでロボット込みワールドを検証する")
def validate_robot_world(context: dict[str, object]) -> None:
    world_path = context["world_path"]
    assert isinstance(world_path, Path)
    context["sdf_result"] = validate_sdf(world_path)


@then("終了コードが 0 であり構文エラーが報告されないこと")
def assert_robot_world_sdf_valid(context: dict[str, object]) -> None:
    result = context["sdf_result"]
    assert isinstance(result, CommandResult)
    assert not result.timed_out, f"SDF validation timed out: {result.command}"
    assert result.returncode == 0, (
        f"SDF validation failed (rc={result.returncode}):\n{result.combined_output}"
    )
    assert "error" not in result.stderr.lower(), (
        f"SDF validation reported errors:\n{result.stderr}"
    )


@when(parsers.parse("速度指令なしで {duration:f} 秒間ヘッドレスシミュレーションを実行する"))
def run_idle_sim(context: dict[str, object], duration: float) -> None:
    world_path = context["world_path"]
    assert isinstance(world_path, Path)
    context["drive_result"] = run_idle_stability_test(world_path, duration_sim_sec=duration)


@then("ロボットが赤スタートゾーン内に留まり転倒や床貫通を起こさないこと")
def assert_idle_stability(context: dict[str, object]) -> None:
    result = context["drive_result"]
    assert isinstance(result, DriveEvaluationResult)
    assert not result.timed_out, f"Idle simulation timed out.\nLogs:\n{result.gazebo_output}"
    assert not result.fatal_errors, (
        f"Fatal errors in Gazebo:\n{result.fatal_errors}\nLogs:\n{result.gazebo_output}"
    )
    assert len(result.poses) >= 2, f"Expected multiple odometry samples, got {len(result.poses)}"

    final_pose = result.final_pose
    assert is_in_red_start_zone(final_pose.x, final_pose.y), (
        f"Robot drifted outside Red Start Zone: {final_pose}"
    )
    for pose in result.poses:
        assert is_upright_on_floor(pose), f"Robot became unstable during idle test: {pose}"


@when("仕切り木枠を回避してエリア2へ向かう速度指令シーケンスを実行する")
def run_area2_drive(context: dict[str, object]) -> None:
    world_path = context["world_path"]
    assert isinstance(world_path, Path)
    context["drive_result"] = run_area2_entry_drive_test(world_path)


@then("ロボットがエリア2へ進入し相手コートへ進入せず転倒しないこと")
def assert_area2_entry_and_safety(context: dict[str, object]) -> None:
    result = context["drive_result"]
    assert isinstance(result, DriveEvaluationResult)
    assert not result.timed_out, (
        f"Drive test timed out. Poses collected: {len(result.poses)}, "
        f"last={result.poses[-1] if result.poses else None}\nLogs:\n{result.gazebo_output}"
    )
    assert not result.fatal_errors, (
        f"Fatal errors in Gazebo:\n{result.fatal_errors}\nLogs:\n{result.gazebo_output}"
    )
    assert len(result.poses) >= 2, "Expected trajectory poses from drive test"

    for pose in result.poses:
        assert is_upright_on_floor(pose), f"Robot tipped or penetrated floor: {pose}"
        assert not is_in_blue_court(
            pose.x,
            pose.y,
            footprint_half_x=ROBOT_HALF_FOOTPRINT_M,
            footprint_half_y=ROBOT_HALF_FOOTPRINT_M,
        ), f"Robot violated opponent Blue court boundary: {pose}"

    final_pose = result.final_pose
    assert is_in_red_area2(final_pose.x, final_pose.y), (
        f"Robot did not reach Red Area 2: final_pose={final_pose}"
    )
