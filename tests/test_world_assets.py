"""Lightweight static unit tests for official parametric field SDF and CI workflows."""

from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from sim.worlds.field_map import (
    COMMON_ZONES,
    FIELD_SIZE_M,
    RED_START_ZONE,
    WOOD_HEIGHT_M,
    WOOD_WIDTH_M,
)
from sim.worlds.generate_field_sdf import generate_world_sdf

REPO_ROOT = Path(__file__).resolve().parents[1]
FIELD_SDF = REPO_ROOT / "sim" / "worlds" / "field.sdf"
ROBOT_WORLD_SDF = REPO_ROOT / "sim" / "worlds" / "field_with_robot.sdf"
BUILD_WORKFLOW = REPO_ROOT / ".github" / "workflows" / "build-sim-image.yml"
SIM_CI_WORKFLOW = REPO_ROOT / ".github" / "workflows" / "sim-ci.yml"


def test_generated_field_sdfs_are_in_sync_with_field_map() -> None:
    expected_field = generate_world_sdf(
        include_robot=False,
        max_step_size=0.001,
        real_time_factor=0.0,
    )
    expected_robot_world = generate_world_sdf(
        include_robot=True,
        max_step_size=0.002,
        real_time_factor=1.0,
    )
    assert FIELD_SDF.read_text(encoding="utf-8") == expected_field
    assert ROBOT_WORLD_SDF.read_text(encoding="utf-8") == expected_robot_world


def test_field_sdf_matches_official_rulebook_dimensions() -> None:
    assert FIELD_SDF.is_file(), f"Missing {FIELD_SDF}"
    root = ET.parse(FIELD_SDF).getroot()
    assert root.tag == "sdf"
    assert root.attrib.get("version") == "1.8"

    world = root.find("world")
    assert world is not None
    assert world.attrib.get("name") == "harurobo_field"

    plugins = {
        (p.attrib.get("filename"), p.attrib.get("name"))
        for p in world.findall("plugin")
    }
    assert (
        "ignition-gazebo-physics-system",
        "ignition::gazebo::systems::Physics",
    ) in plugins

    link = world.find("model[@name='field']/link[@name='field_link']")
    assert link is not None

    # Floor top surface at Z=0.000m (box center -0.025, height 0.050)
    floor_col = link.find("collision[@name='floor_collision']")
    assert floor_col is not None
    floor_size = [float(v) for v in (floor_col.findtext("geometry/box/size") or "").split()]
    floor_pose = [float(v) for v in (floor_col.findtext("pose") or "").split()]
    assert floor_size[:2] == [FIELD_SIZE_M, FIELD_SIZE_M]
    assert math.isclose(floor_pose[2] + floor_size[2] / 2.0, 0.0, abs_tol=1e-6)

    # Outer wood wall: exact 38mm width x 89mm height
    south_wall = link.find("collision[@name='wall_south_collision']")
    assert south_wall is not None
    south_size = [float(v) for v in (south_wall.findtext("geometry/box/size") or "").split()]
    assert math.isclose(south_size[1], WOOD_WIDTH_M, abs_tol=1e-6)
    assert math.isclose(south_size[2], WOOD_HEIGHT_M, abs_tol=1e-6)

    # Start zone exact 700x700mm inner square, Common Zones 1..12 present
    assert math.isclose(RED_START_ZONE.width, 0.700, abs_tol=1e-6)
    assert math.isclose(RED_START_ZONE.depth, 0.700, abs_tol=1e-6)
    assert len(COMMON_ZONES) == 12

    # Interior slalom & Area 1/2 divider wood walls exist on both Red & Blue courts (height 89mm)
    for wall_name in (
        "red_area1_divider",
        "red_slalom_vertical",
        "red_slalom_top_bar",
        "red_slalom_baffle_low",
        "red_slalom_baffle_mid",
        "red_slalom_baffle_high",
        "red_weed_div_south",
        "red_weed_div_north",
        "blue_area1_divider",
        "blue_slalom_vertical",
        "blue_slalom_baffle_low",
        "blue_slalom_baffle_mid",
        "blue_slalom_baffle_high",
    ):
        col = link.find(f"collision[@name='{wall_name}_collision']")
        assert col is not None, f"Missing interior wall collision: {wall_name}"
        dims = [float(v) for v in (col.findtext("geometry/box/size") or "").split()]
        assert math.isclose(dims[2], WOOD_HEIGHT_M, abs_tol=1e-6)


def test_legacy_field_stl_is_removed() -> None:
    assert not (REPO_ROOT / "sim" / "worlds" / "meshes" / "field.stl").exists()


def test_github_workflows_have_required_settings() -> None:
    build_text = BUILD_WORKFLOW.read_text(encoding="utf-8")
    assert "workflow_dispatch:" in build_text
    assert "docker/Dockerfile" in build_text
    assert "packages: write" in build_text
    assert "ghcr.io" in build_text

    ci_text = SIM_CI_WORKFLOW.read_text(encoding="utf-8")
    assert "pull_request:" in ci_text
    assert "workflow_dispatch:" in ci_text
    assert "timeout-minutes: 15" in ci_text
    assert "GITHUB_TOKEN" in ci_text
    assert "colcon build" in ci_text
    assert "pytest" in ci_text
