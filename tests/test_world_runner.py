"""Unit tests for sim.eval.world_runner without requiring Gazebo installed."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import pytest

from sim.eval.world_runner import (
    build_gazebo_env,
    build_headless_sim_command,
    build_sdf_check_command,
    find_fatal_log_errors,
    run_headless_sim,
    validate_sdf,
)


def test_build_commands_use_fortress_ign_cli(tmp_path: Path) -> None:
    world = tmp_path / "field.sdf"
    assert build_sdf_check_command(world) == ["ign", "sdf", "-k", str(world)]
    assert build_headless_sim_command(world, iterations=50, verbosity=3) == [
        "ign",
        "gazebo",
        "-s",
        "-r",
        "--iterations",
        "50",
        "-v",
        "3",
        str(world),
    ]


def test_build_headless_sim_command_rejects_non_positive_iterations(tmp_path: Path) -> None:
    with pytest.raises(ValueError):
        build_headless_sim_command(tmp_path / "field.sdf", iterations=0)


def test_build_gazebo_env_prepends_world_dir_without_duplicates(tmp_path: Path) -> None:
    world = tmp_path / "field.sdf"
    world_dir = str(tmp_path.resolve())

    env = build_gazebo_env(world, base_env={"IGN_GAZEBO_RESOURCE_PATH": "/existing/path"})
    assert env["IGN_GAZEBO_RESOURCE_PATH"] == os.pathsep.join([world_dir, "/existing/path"])
    assert env["SDF_PATH"] == world_dir

    env_again = build_gazebo_env(world, base_env=env)
    assert env_again["IGN_GAZEBO_RESOURCE_PATH"] == env["IGN_GAZEBO_RESOURCE_PATH"]
    assert env_again["SDF_PATH"] == env["SDF_PATH"]


def test_validate_sdf_and_run_headless_sim_capture_output(tmp_path: Path) -> None:
    world = tmp_path / "field.sdf"
    world.write_text("<sdf version='1.8'/>", encoding="utf-8")
    captured: list[list[str]] = []

    def fake_runner(cmd, **kwargs):
        captured.append(cmd)
        return subprocess.CompletedProcess(
            args=cmd,
            returncode=0,
            stdout="Valid.\n",
            stderr="",
        )

    sdf_res = validate_sdf(world, runner=fake_runner)
    assert sdf_res.returncode == 0
    assert not sdf_res.timed_out
    assert captured[0][:3] == ["ign", "sdf", "-k"]

    sim_res = run_headless_sim(world, iterations=25, runner=fake_runner)
    assert sim_res.returncode == 0
    assert not sim_res.timed_out
    assert captured[1][:6] == ["ign", "gazebo", "-s", "-r", "--iterations", "25"]


def test_timeout_is_captured_cleanly(tmp_path: Path) -> None:
    world = tmp_path / "field.sdf"
    world.write_text("<sdf version='1.8'/>", encoding="utf-8")

    def timeout_runner(cmd, **kwargs):
        raise subprocess.TimeoutExpired(cmd=cmd, timeout=1.0, output="partial", stderr="hung")

    res = run_headless_sim(world, iterations=10, timeout_sec=1.0, runner=timeout_runner)
    assert res.timed_out is True
    assert res.returncode == -1
    assert "partial" in res.combined_output
    assert "hung" in res.combined_output


def test_missing_world_file_raises_file_not_found(tmp_path: Path) -> None:
    missing = tmp_path / "does_not_exist.sdf"
    with pytest.raises(FileNotFoundError):
        validate_sdf(missing)
    with pytest.raises(FileNotFoundError):
        run_headless_sim(missing)


def test_find_fatal_log_errors() -> None:
    clean_log = "\n".join(
        [
            "[Msg] Ignition Gazebo Server v6.18.0",
            "[Dbg] Loading world [harurobo_field]",
            "[Wrn] Minor warning",
        ]
    )
    assert find_fatal_log_errors(clean_log) == []

    bad_log = "\n".join(
        [
            "[Msg] Ignition Gazebo Server v6.18.0",
            "[Err] [MeshManager.cc:214] Unable to find file[meshes/field.stl]",
            "Failed to load mesh",
        ]
    )
    matches = find_fatal_log_errors(bad_log)
    assert len(matches) == 2
