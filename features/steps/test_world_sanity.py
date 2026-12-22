"""BDD step definitions for headless Gazebo Fortress world sanity checks."""

from __future__ import annotations

from pathlib import Path
import pytest
from pytest_bdd import given, parsers, scenarios, then, when

from sim.eval.world_runner import (
    find_fatal_log_errors,
    run_headless_sim,
    validate_sdf,
)

pytestmark = pytest.mark.gazebo

REPO_ROOT = Path(__file__).resolve().parents[2]

scenarios("../world_sanity.feature")


@pytest.fixture
def context() -> dict[str, object]:
    return {}


@given(parsers.parse('ワールドファイル "{world_path}" が存在する'))
def world_file_exists(context: dict[str, object], world_path: str) -> None:
    resolved = (REPO_ROOT / world_path).resolve()
    assert resolved.is_file(), f"World file not found: {resolved}"
    context["world_path"] = resolved


@when("SDFバリデータでワールドファイルを検証する")
def run_sdf_validator(context: dict[str, object]) -> None:
    world_path = context["world_path"]
    assert isinstance(world_path, Path)
    context["result"] = validate_sdf(world_path)


@then("終了コードが 0 であり構文エラーが報告されないこと")
def assert_sdf_valid(context: dict[str, object]) -> None:
    result = context["result"]
    assert not result.timed_out, f"SDF validation timed out: {result.command}"
    assert result.returncode == 0, (
        f"SDF validation failed (rc={result.returncode}):\n{result.combined_output}"
    )
    assert "error" not in result.stderr.lower(), (
        f"SDF validation reported errors on stderr:\n{result.stderr}"
    )


@when(parsers.parse("ヘッドレスGazeboで {steps:d} ステップの物理シミュレーションを実行する"))
def run_headless_gazebo_steps(context: dict[str, object], steps: int) -> None:
    world_path = context["world_path"]
    assert isinstance(world_path, Path)
    context["result"] = run_headless_sim(world_path, iterations=steps)


@then("シミュレーションがクラッシュせず終了コード 0 で完了すること")
def assert_sim_completed(context: dict[str, object]) -> None:
    result = context["result"]
    assert not result.timed_out, (
        f"Headless Gazebo timed out: {result.command}\n{result.combined_output}"
    )
    assert result.returncode == 0, (
        f"Headless Gazebo exited with rc={result.returncode}:\n{result.combined_output}"
    )


@then("出力ログにメッシュ読み込み失敗や致命的エラーが含まれないこと")
def assert_no_fatal_sim_errors(context: dict[str, object]) -> None:
    result = context["result"]
    fatal_lines = find_fatal_log_errors(result.combined_output)
    assert not fatal_lines, (
        "Fatal errors found in Gazebo output:\n"
        + "\n".join(fatal_lines)
        + f"\n\nFull output:\n{result.combined_output}"
    )
