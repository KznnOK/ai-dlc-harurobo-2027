"""Automated 3D geometry, interference, mass/CoG, inertia, and export tests for Python CAD.

Uses `build123d` to verify Kansai Harurobo 2027 two-tier layout constraints.
Automatically skipped on environments without `build123d` (e.g., headless Gazebo Docker).
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import pytest

HAS_BUILD123D = importlib.util.find_spec("build123d") is not None

pytestmark = [
    pytest.mark.cad,
    pytest.mark.skipif(not HAS_BUILD123D, reason="build123d is not installed in this environment"),
]

REPO_ROOT = Path(__file__).resolve().parents[1]
CAD_XACRO_PATH = REPO_ROOT / "sim" / "robot" / "harurobo_cad.urdf.xacro"


def _all_verification_poses():
    from cad import spec
    from cad.export import DEPLOYED_OVERVIEW_POSE

    poses = list(spec.PRESET_POSES.values())
    poses.append(DEPLOYED_OVERVIEW_POSE)
    return poses


@pytest.fixture(scope="module")
def stowed_assembly():
    from cad.assembly import build_robot_assembly

    return build_robot_assembly("stowed")


@pytest.fixture(scope="module")
def all_assemblies():
    from cad.assembly import build_robot_assembly

    return {pose.name: build_robot_assembly(pose) for pose in _all_verification_poses()}


ALL_POSE_NAMES = [
    "stowed",
    "sakura_deployed",
    "sakura_release_slot1",
    "sakura_release_slot2",
    "sakura_release_slot3",
    "sakura_release_all",
    "dice_deployed",
    "catapult_pickup",
    "catapult_throw",
    "deployed_overview",
]


def test_stowed_bounding_box_and_two_tier_spatial_budget(stowed_assembly) -> None:
    from cad import spec
    from cad.assembly import compute_lower_tier_xy_bbox

    bb = stowed_assembly.bounding_box()

    # Official initial rulebook limit: 700 x 700 x 700 mm
    assert bb.size_x <= spec.STOWED_LIMIT_XY_MM
    assert bb.size_y <= spec.STOWED_LIMIT_XY_MM
    assert bb.size_z <= spec.STOWED_LIMIT_Z_MM

    # Upper-tier spatial budget: 660 x 670 x 650 mm
    assert bb.size_x <= spec.UPPER_TIER_LIMIT_X_MM
    assert bb.size_y <= spec.UPPER_TIER_LIMIT_Y_MM
    assert bb.zmax <= spec.UPPER_TIER_Z_MAX_MM

    # Floor contact at z = 0 mm
    assert abs(bb.zmin) <= 0.1

    # Lower tier (z < 110 mm) projection must fit within 480 x 480 mm
    lower_bb = compute_lower_tier_xy_bbox(stowed_assembly, z_cut_mm=spec.LOWER_TIER_Z_MAX_MM)
    assert lower_bb.size_x <= spec.LOWER_TIER_LIMIT_XY_MM
    assert lower_bb.size_y <= spec.LOWER_TIER_LIMIT_XY_MM

    # All 3 upper-tier mechanisms must stay strictly at z >= 110 mm when stowed
    for group_name in ("catapult", "sakura_hand_left", "sakura_hand_right", "dice_rotator"):
        group_parts = stowed_assembly.parts_by_group(group_name)
        assert group_parts, f"Expected non-empty mechanism group: {group_name}"
        for part in group_parts:
            mbb = part.shape.bounding_box()
            assert float(mbb.min.Z) >= spec.UPPER_TIER_Z_MIN_MM, (
                f"{part.name} protrudes below z={spec.UPPER_TIER_Z_MIN_MM} mm when stowed (zmin={mbb.min.Z:.2f})"
            )


@pytest.mark.parametrize("pose_name", ALL_POSE_NAMES)
def test_deployed_poses_within_1000mm_and_above_floor(all_assemblies, pose_name: str) -> None:
    from cad import spec

    asm = all_assemblies[pose_name]
    bb = asm.bounding_box()
    assert bb.size_x <= spec.DEPLOYED_LIMIT_XYZ_MM, f"{pose_name}: X={bb.size_x:.1f} > 1000 mm"
    assert bb.size_y <= spec.DEPLOYED_LIMIT_XYZ_MM, f"{pose_name}: Y={bb.size_y:.1f} > 1000 mm"
    assert bb.size_z <= spec.DEPLOYED_LIMIT_XYZ_MM, f"{pose_name}: Z={bb.size_z:.1f} > 1000 mm"
    assert bb.zmin >= -0.1, f"{pose_name}: penetrates floor (zmin={bb.zmin:.2f} mm)"


@pytest.mark.parametrize("pose_name", ALL_POSE_NAMES)
def test_zero_3d_boolean_interference_across_all_poses(all_assemblies, pose_name: str) -> None:
    from cad import spec
    from cad.assembly import check_interferences

    asm = all_assemblies[pose_name]
    interferences = check_interferences(asm, tolerance_mm3=spec.INTERFERENCE_TOLERANCE_MM3)
    assert not interferences, f"{pose_name}: 3D interferences detected: {interferences}"


@pytest.mark.parametrize("pose_name", ALL_POSE_NAMES)
def test_mass_limit_and_cog_stability(all_assemblies, pose_name: str) -> None:
    from cad import spec
    from cad.assembly import compute_mass_properties, is_cog_within_support_polygon

    asm = all_assemblies[pose_name]
    mp = compute_mass_properties(asm.parts)

    assert spec.TARGET_MASS_MIN_KG <= mp.mass_kg <= spec.TARGET_MASS_MAX_KG, (
        f"{pose_name}: total mass {mp.mass_kg:.3f} kg outside target "
        f"[{spec.TARGET_MASS_MIN_KG}, {spec.TARGET_MASS_MAX_KG}] kg"
    )
    assert mp.mass_kg <= spec.MAX_ROBOT_MASS_KG, (
        f"{pose_name}: total mass {mp.mass_kg:.3f} kg exceeds {spec.MAX_ROBOT_MASS_KG} kg"
    )
    assert is_cog_within_support_polygon(mp.cog_m, margin_mm=spec.COG_STABILITY_MARGIN_MM), (
        f"{pose_name}: CoG {mp.cog_m} outside support polygon margin"
    )
    assert mp.is_positive_definite(), f"{pose_name}: total inertia tensor not positive definite"


def test_sakura_independent_slot_release_and_rail_connectivity(all_assemblies) -> None:
    """Opening one sakura slot lifts only that arm and leaves the other two slots unchanged."""
    closed_asm = all_assemblies["sakura_deployed"]

    # Verify physical continuity: guide frame -> Z-carriage/telescopic rails -> V-backstop
    for side, sign in (("left", 1.0), ("right", -1.0)):
        frame_bb = closed_asm.part_by_name(f"sakura_hand_{side}_frame").shape.bounding_box()
        carriage_bb = closed_asm.part_by_name(f"sakura_hand_{side}_carriage").shape.bounding_box()
        backstop_bb = closed_asm.part_by_name(f"sakura_hand_{side}_v_backstop").shape.bounding_box()

        if sign > 0:
            # Carriage overlaps/connects guide frame (<= 2 mm gap) and reaches V-backstop (<= 2 mm gap)
            assert float(carriage_bb.min.Y) <= float(frame_bb.max.Y) + 2.0
            assert float(backstop_bb.min.Y) - float(carriage_bb.max.Y) <= 2.0
        else:
            assert float(carriage_bb.max.Y) >= float(frame_bb.min.Y) - 2.0
            assert float(carriage_bb.min.Y) - float(backstop_bb.max.Y) <= 2.0

    # Verify single-slot release affects only the targeted arm on both sides
    for open_idx, pose_name in (
        (0, "sakura_release_slot1"),
        (1, "sakura_release_slot2"),
        (2, "sakura_release_slot3"),
    ):
        rel_asm = all_assemblies[pose_name]
        for side in ("left", "right"):
            for idx in range(3):
                arm_name = f"sakura_hand_{side}_arm_{idx}"
                closed_bb = closed_asm.part_by_name(arm_name).shape.bounding_box()
                rel_bb = rel_asm.part_by_name(arm_name).shape.bounding_box()
                if idx == open_idx:
                    # Opened arm flips upward significantly (> 40 mm higher Zmax)
                    assert float(rel_bb.max.Z) > float(closed_bb.max.Z) + 40.0
                else:
                    # Unopened slots remain completely unaffected
                    assert abs(float(rel_bb.min.Y) - float(closed_bb.min.Y)) < 1e-3
                    assert abs(float(rel_bb.max.Y) - float(closed_bb.max.Y)) < 1e-3
                    assert abs(float(rel_bb.min.Z) - float(closed_bb.min.Z)) < 1e-3
                    assert abs(float(rel_bb.max.Z) - float(closed_bb.max.Z)) < 1e-3


def test_all_urdf_link_inertia_tensors_are_positive_definite(stowed_assembly) -> None:
    from cad.assembly import compute_link_mass_properties

    link_mps = compute_link_mass_properties(stowed_assembly)
    expected_links = {
        "base_link",
        "wheel_fl_link",
        "wheel_fr_link",
        "wheel_rl_link",
        "wheel_rr_link",
        "catapult_link",
        "sakura_hand_left_link",
        "sakura_hand_left_carriage_link",
        "sakura_hand_left_arm_0_link",
        "sakura_hand_left_arm_1_link",
        "sakura_hand_left_arm_2_link",
        "sakura_hand_right_link",
        "sakura_hand_right_carriage_link",
        "sakura_hand_right_arm_0_link",
        "sakura_hand_right_arm_1_link",
        "sakura_hand_right_arm_2_link",
        "dice_rotator_link",
    }
    assert set(link_mps.keys()) == expected_links
    for link_name, mp in link_mps.items():
        assert mp.mass_kg > 0.0, f"{link_name}: non-positive mass"
        assert mp.is_positive_definite(), f"{link_name}: inertia tensor is not positive definite"


def test_cad_export_pipeline_and_xacro_integration(tmp_path: Path) -> None:
    import yaml
    from cad import spec
    from cad.export import export_all

    outputs = export_all(tmp_path)

    # Verify all required artifacts exist and are non-empty
    required_keys = [
        "stl_base_link",
        "stl_catapult_link",
        "stl_sakura_hand_left_link",
        "stl_sakura_hand_left_carriage_link",
        "stl_sakura_hand_left_arm_0_link",
        "stl_sakura_hand_left_arm_1_link",
        "stl_sakura_hand_left_arm_2_link",
        "stl_sakura_hand_right_link",
        "stl_sakura_hand_right_carriage_link",
        "stl_sakura_hand_right_arm_0_link",
        "stl_sakura_hand_right_arm_1_link",
        "stl_sakura_hand_right_arm_2_link",
        "stl_dice_rotator_link",
        "stl_wheel_omni",
        "step_stowed",
        "step_deployed",
        "inertial_yaml",
        "inertial_xacro",
        "svg_stowed",
        "svg_deployed",
    ]
    for key in required_keys:
        assert key in outputs
        assert outputs[key].is_file()
        assert outputs[key].stat().st_size > 0, f"Empty artifact: {key}"

    # Verify YAML summary and link inertia metadata
    yaml_data = yaml.safe_load(outputs["inertial_yaml"].read_text(encoding="utf-8"))
    assert spec.TARGET_MASS_MIN_KG <= yaml_data["summary"]["mass_kg"] <= spec.TARGET_MASS_MAX_KG
    assert yaml_data["summary"]["mass_kg"] <= spec.MAX_ROBOT_MASS_KG
    assert yaml_data["summary"]["positive_definite"] is True
    for link_name, link_info in yaml_data["links"].items():
        assert link_info["positive_definite"] is True, f"YAML link {link_name} not positive definite"

    # Verify SVG files are valid XML <svg> documents
    for svg_key in ("svg_stowed", "svg_deployed"):
        svg_root = ET.parse(outputs[svg_key]).getroot()
        assert svg_root.tag.endswith("svg")

    # Verify harurobo_cad.urdf.xacro parses cleanly and matches exported Xacro properties & STL names
    assert CAD_XACRO_PATH.is_file()
    xacro_text = CAD_XACRO_PATH.read_text(encoding="utf-8")
    xacro_root = ET.fromstring(xacro_text)

    # Verify 6 independent sakura arm macro instantiations and 2 carriage connecting joints
    xacro_ns = "{http://www.ros.org/wiki/xacro}"
    arm_calls = xacro_root.findall(f".//{xacro_ns}cad_sakura_arm")
    assert len(arm_calls) == 6, f"Expected 6 independent sakura arm joints, found {len(arm_calls)}"
    joint_names = {el.attrib.get("name") for el in xacro_root.findall(".//joint")}
    assert "sakura_hand_left_carriage_joint" in joint_names
    assert "sakura_hand_right_carriage_joint" in joint_names

    props_root = ET.parse(outputs["inertial_xacro"]).getroot()
    xacro_ns_prop = f".//{xacro_ns}property"
    defined_props = {el.attrib["name"] for el in props_root.findall(xacro_ns_prop)} | {
        el.attrib["name"] for el in xacro_root.findall(xacro_ns_prop)
    }
    referenced_cad_props = set(re.findall(r"\$\{(cad_[a-z0-9_]+)\}", xacro_text))
    assert referenced_cad_props, "Expected cad_* property references in harurobo_cad.urdf.xacro"
    missing_props = referenced_cad_props - defined_props
    assert not missing_props, f"Missing Xacro properties in inertial_params.xacro: {missing_props}"
