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
    "sakura_partial_release",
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

    # All 3 upper-tier mechanism groups must stay strictly at z >= 110 mm when stowed
    for group_name in ("catapult", "sakura_hand_left", "sakura_hand_right", "dice_rotator"):
        group_parts = stowed_assembly.parts_by_group(group_name)
        assert group_parts, f"Expected parts in mechanism group {group_name!r}"
        for part in group_parts:
            mbb = part.shape.bounding_box()
            assert float(mbb.min.Z) >= spec.UPPER_TIER_Z_MIN_MM, (
                f"{part.name} protrudes below z={spec.UPPER_TIER_Z_MIN_MM} mm when stowed "
                f"(zmin={mbb.min.Z:.2f})"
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

    assert spec.TARGET_ROBOT_MASS_MIN_KG <= mp.mass_kg <= spec.TARGET_ROBOT_MASS_MAX_KG, (
        f"{pose_name}: total mass {mp.mass_kg:.3f} kg outside target "
        f"[{spec.TARGET_ROBOT_MASS_MIN_KG}, {spec.TARGET_ROBOT_MASS_MAX_KG}] kg"
    )
    assert mp.mass_kg <= spec.MAX_ROBOT_MASS_KG
    assert is_cog_within_support_polygon(mp.cog_m, margin_mm=spec.COG_STABILITY_MARGIN_MM), (
        f"{pose_name}: CoG {mp.cog_m} outside support polygon margin"
    )
    assert mp.is_positive_definite(), f"{pose_name}: total inertia tensor not positive definite"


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
        "sakura_tower_left_link",
        "sakura_lift_left_link",
        "sakura_carriage_left_link",
        "sakura_fork_left_0_link",
        "sakura_fork_left_1_link",
        "sakura_fork_left_2_link",
        "sakura_tower_right_link",
        "sakura_lift_right_link",
        "sakura_carriage_right_link",
        "sakura_fork_right_0_link",
        "sakura_fork_right_1_link",
        "sakura_fork_right_2_link",
        "dice_rotator_link",
    }
    assert set(link_mps.keys()) == expected_links
    for link_name, mp in link_mps.items():
        assert mp.mass_kg > 0.0, f"{link_name}: non-positive mass"
        assert mp.is_positive_definite(), f"{link_name}: inertia tensor is not positive definite"


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("slide_mm,lift_mm", [(0.0, 0.0), (150.0, 130.0)])
@pytest.mark.parametrize("retract_ratio", [0.0, 0.25, 0.5, 0.75, 1.0])
def test_sakura_bottle_zero_penetration_across_hold_intermediate_and_release(
    side: str,
    slide_mm: float,
    lift_mm: float,
    retract_ratio: float,
) -> None:
    """3-tier sakura bottles must have < 1 mm^3 Boolean intersection at hold, mid, and release."""
    from cad import spec
    from cad.assembly import (
        build_robot_assembly,
        build_sakura_bottle_solid,
        compute_shape_intersection_volume_mm3,
        sakura_slot_bottle_pose,
    )

    ratios = (retract_ratio, retract_ratio, retract_ratio)
    pose = spec.RobotPoseConfig(
        name=f"bottle_check_{side}_{slide_mm:.0f}_{retract_ratio:.2f}",
        sakura_left_slide_mm=slide_mm if side == "left" else 0.0,
        sakura_left_lift_mm=lift_mm if side == "left" else 0.0,
        sakura_right_slide_mm=slide_mm if side == "right" else 0.0,
        sakura_right_lift_mm=lift_mm if side == "right" else 0.0,
        sakura_left_fork_retracted=ratios if side == "left" else (False, False, False),
        sakura_right_fork_retracted=ratios if side == "right" else (False, False, False),
    )
    asm = build_robot_assembly(pose)
    hand_parts = asm.parts_by_group(f"sakura_hand_{side}")

    for slot_idx in range(spec.SAKURA_SLOT_COUNT):
        cx, cy, z_bot = sakura_slot_bottle_pose(side, slot_idx, slide_mm, lift_mm)
        bottle = build_sakura_bottle_solid(cx, cy, z_bot)
        for part in hand_parts:
            vol = compute_shape_intersection_volume_mm3(part.shape, bottle)
            assert vol < spec.INTERFERENCE_TOLERANCE_MM3, (
                f"{side} slot {slot_idx} ratio={retract_ratio}: {part.name} penetrates bottle "
                f"by {vol:.3f} mm^3"
            )


@pytest.mark.parametrize("side", ["left", "right"])
def test_sakura_neck_hook_geometry_and_individual_release(side: str) -> None:
    """Verify U-fork supports cap when held, clears cap when retracted, and releases 1 slot at a time."""
    from cad import spec
    from cad.assembly import (
        build_robot_assembly,
        build_sakura_bottle_solid,
        compute_sakura_fork_cap_xy_overlap_mm2,
        compute_shape_intersection_volume_mm3,
        sakura_slot_bottle_pose,
    )

    slide_mm = spec.SAKURA_SLIDE_STROKE_MAX_MM
    lift_mm = spec.SAKURA_Z_STROKE_MAX_MM

    # Test releasing each individual slot (0, 1, 2) while the other 2 slots remain held
    for released_slot in range(spec.SAKURA_SLOT_COUNT):
        flags = tuple(i == released_slot for i in range(spec.SAKURA_SLOT_COUNT))
        pose = spec.RobotPoseConfig(
            name=f"release_{side}_{released_slot}",
            sakura_left_slide_mm=slide_mm if side == "left" else 0.0,
            sakura_left_lift_mm=lift_mm if side == "left" else 0.0,
            sakura_right_slide_mm=slide_mm if side == "right" else 0.0,
            sakura_right_lift_mm=lift_mm if side == "right" else 0.0,
            sakura_left_fork_retracted=flags if side == "left" else (False, False, False),
            sakura_right_fork_retracted=flags if side == "right" else (False, False, False),
        )
        asm = build_robot_assembly(pose)
        hand_parts = asm.parts_by_group(f"sakura_hand_{side}")

        for slot_idx in range(spec.SAKURA_SLOT_COUNT):
            cx, cy, z_bot = sakura_slot_bottle_pose(side, slot_idx, slide_mm, lift_mm)
            fork = asm.part_by_name(f"sakura_fork_{side}_{slot_idx}")
            fbb = fork.shape.bounding_box()
            body_top_z = z_bot + spec.SAKURA_BOTTLE_BODY_HEIGHT_MM
            cap_bot_z = body_top_z + spec.SAKURA_BOTTLE_NECK_HEIGHT_MM

            # Fork sits strictly in the neck band between body top and cap bottom
            assert float(fbb.min.Z) > body_top_z
            assert float(fbb.max.Z) <= cap_bot_z

            overlap_mm2 = compute_sakura_fork_cap_xy_overlap_mm2(fork.shape, cx, cy)
            if slot_idx == released_slot:
                # Retracted fork has zero XY overlap with the cap -> free vertical drop
                assert overlap_mm2 == 0.0, (
                    f"{side} slot {slot_idx}: retracted fork still overlaps cap by {overlap_mm2:.2f} mm^2"
                )
                # Straight-down drop check (sampled Z drops) has zero penetration with the entire hand
                for drop_dz in (0.0, 20.0, 60.0):
                    dropped_bottle = build_sakura_bottle_solid(cx, cy, z_bot - drop_dz)
                    for part in hand_parts:
                        vol = compute_shape_intersection_volume_mm3(part.shape, dropped_bottle)
                        assert vol < spec.INTERFERENCE_TOLERANCE_MM3, (
                            f"{side} slot {slot_idx} drop dz={drop_dz}: hits {part.name} ({vol:.2f} mm^3)"
                        )
            else:
                # Non-released slots maintain full cap hook support (> 20 mm^2 projected overlap)
                assert overlap_mm2 > 20.0, (
                    f"{side} slot {slot_idx}: held fork cap overlap too small ({overlap_mm2:.2f} mm^2)"
                )


def test_cad_export_pipeline_and_xacro_integration(tmp_path: Path) -> None:
    import yaml
    from cad import spec
    from cad.export import export_all

    outputs = export_all(tmp_path)

    # Verify all required artifacts exist and are non-empty
    required_keys = [
        "stl_base_link",
        "stl_catapult_link",
        "stl_sakura_tower_left_link",
        "stl_sakura_lift_left_link",
        "stl_sakura_carriage_left_link",
        "stl_sakura_fork_left_0_link",
        "stl_sakura_fork_left_1_link",
        "stl_sakura_fork_left_2_link",
        "stl_sakura_tower_right_link",
        "stl_sakura_lift_right_link",
        "stl_sakura_carriage_right_link",
        "stl_sakura_fork_right_0_link",
        "stl_sakura_fork_right_1_link",
        "stl_sakura_fork_right_2_link",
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
    assert spec.TARGET_ROBOT_MASS_MIN_KG <= yaml_data["summary"]["mass_kg"] <= spec.TARGET_ROBOT_MASS_MAX_KG
    assert yaml_data["summary"]["positive_definite"] is True
    for link_name, link_info in yaml_data["links"].items():
        assert link_info["positive_definite"] is True, f"YAML link {link_name} not positive definite"

    # Verify SVG files are valid XML <svg> documents
    for svg_key in ("svg_stowed", "svg_deployed"):
        svg_root = ET.parse(outputs[svg_key]).getroot()
        assert svg_root.tag.endswith("svg")

    # Verify harurobo_cad.urdf.xacro parses cleanly and matches exported Xacro properties & joints
    assert CAD_XACRO_PATH.is_file()
    xacro_text = CAD_XACRO_PATH.read_text(encoding="utf-8")
    xacro_root = ET.fromstring(xacro_text)

    joints_by_name = {j.attrib["name"]: j for j in xacro_root.findall("joint")}
    expected_prismatic_joints = {
        "sakura_lift_left_joint",
        "sakura_slide_left_joint",
        "sakura_fork_left_0_joint",
        "sakura_fork_left_1_joint",
        "sakura_fork_left_2_joint",
        "sakura_lift_right_joint",
        "sakura_slide_right_joint",
        "sakura_fork_right_0_joint",
        "sakura_fork_right_1_joint",
        "sakura_fork_right_2_joint",
    }
    for jname in expected_prismatic_joints:
        assert jname in joints_by_name, f"Missing joint in harurobo_cad.urdf.xacro: {jname}"
        assert joints_by_name[jname].attrib.get("type") == "prismatic"

    props_root = ET.parse(outputs["inertial_xacro"]).getroot()
    xacro_ns_prop = ".//{http://www.ros.org/wiki/xacro}property"
    defined_props = {el.attrib["name"] for el in props_root.findall(xacro_ns_prop)} | {
        el.attrib["name"] for el in xacro_root.findall(xacro_ns_prop)
    }
    referenced_cad_props = set(re.findall(r"\$\{(cad_[a-z0-9_]+)\}", xacro_text))
    assert referenced_cad_props, "Expected cad_* property references in harurobo_cad.urdf.xacro"
    missing_props = referenced_cad_props - defined_props
    assert not missing_props, f"Missing Xacro properties in inertial_params.xacro: {missing_props}"
