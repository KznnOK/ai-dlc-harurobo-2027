"""Headless Gazebo Fortress integration tests for competition objects stability.

Skipped automatically on environments without Ignition Gazebo (`ign`), and executed
in GitHub Actions Docker CI (`sim-ci.yml`).
"""

from __future__ import annotations

import math
from pathlib import Path
import shutil

import pytest

from sim.eval.objects_runner import evaluate_objects_stability
from sim.eval.world_runner import find_fatal_log_errors, validate_sdf
from sim.worlds.objects_spec import build_initial_placements

REPO_ROOT = Path(__file__).resolve().parents[1]
OBJECTS_WORLD_SDF = REPO_ROOT / "sim" / "worlds" / "field_with_objects.sdf"

HAS_IGN = shutil.which("ign") is not None


@pytest.mark.gazebo
@pytest.mark.skipif(not HAS_IGN, reason="Gazebo Fortress (ign) not installed in this environment")
def test_field_with_objects_sdf_validates_with_ign_sdf() -> None:
    result = validate_sdf(OBJECTS_WORLD_SDF)
    assert not result.timed_out, "ign sdf -k timed out"
    assert result.returncode == 0, f"ign sdf -k failed:\n{result.combined_output}"
    fatal = find_fatal_log_errors(result.combined_output)
    assert not fatal, f"Fatal SDF errors:\n{fatal}"


@pytest.mark.gazebo
@pytest.mark.skipif(not HAS_IGN, reason="Gazebo Fortress (ign) not installed in this environment")
def test_all_competition_objects_remain_stable_for_2s() -> None:
    placements = build_initial_placements(include_blue_court=True)
    expected_by_name = {p.name: p for p in placements}

    result = evaluate_objects_stability(
        OBJECTS_WORLD_SDF,
        expected_names=expected_by_name.keys(),
        duration_sec=2.0,
        timeout_sec=45.0,
    )

    assert not result.timed_out, (
        f"Stability run timed out at sim_time={result.sim_time_reached:.3f}s; "
        f"observed={len(result.final_poses)}/{len(expected_by_name)}"
    )
    assert not result.fatal_errors, f"Fatal Gazebo errors:\n{result.fatal_errors}"
    assert result.sim_time_reached >= 2.0
    assert set(result.final_poses.keys()) == set(expected_by_name.keys())

    max_tilt_rad = math.radians(10.0)
    for name, init_obj in expected_by_name.items():
        pose = result.final_poses[name]
        rest_z = init_obj.spec.rest_z
        dz = abs(pose.z - rest_z)
        dxy = math.hypot(pose.x - init_obj.x, pose.y - init_obj.y)

        assert dz <= 0.015, (
            f"{name}: vertical instability (z={pose.z:.4f}, expected rest_z={rest_z:.4f}, dz={dz:.4f})"
        )
        assert dxy <= 0.030, (
            f"{name}: horizontal drift/ejection (dx={pose.x - init_obj.x:.4f}, dy={pose.y - init_obj.y:.4f})"
        )
        assert abs(pose.roll) <= max_tilt_rad and abs(pose.pitch) <= max_tilt_rad, (
            f"{name}: tipped over (roll={math.degrees(pose.roll):.1f}deg, pitch={math.degrees(pose.pitch):.1f}deg)"
        )
