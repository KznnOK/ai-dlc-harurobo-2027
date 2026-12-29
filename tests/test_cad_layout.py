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
    "dice_grasp_open",
    "dice_grasp_closed",
    "dice_rotate_0",
    "dice_rotate_45",
    "dice_rotate_90",
    "dice_rotate_180",
    "herbicide_pickup",
    "herbicide_windup",
    "herbicide_release",
    "herbicide_front_0",
    "herbicide_top_90",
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
    for group_name in ("herbicide", "sakura_hand_left", "sakura_hand_right", "dice_rotator"):
        group_parts = stowed_assembly.parts_by_group(group_name)
        assert group_parts, f"Expected parts in mechanism group {group_name!r}"
        for part in group_parts:
            mbb = part.shape.bounding_box()
            assert float(mbb.min.Z) >= spec.UPPER_TIER_Z_MIN_MM, (
                f"{part.name} protrudes below z={spec.UPPER_TIER_Z_MIN_MM} mm when stowed "
                f"(zmin={mbb.min.Z:.2f})"
            )

    # Every individual solid (including herbicide arm/cradle/clamps) must lie inside the 700 mm box
    half_stowed_xy = spec.STOWED_LIMIT_XY_MM / 2.0
    for part in stowed_assembly.parts:
        for solid in part.shape.solids():
            sbb = solid.bounding_box()
            assert float(sbb.min.X) >= -half_stowed_xy and float(sbb.max.X) <= half_stowed_xy, (
                f"stowed solid in {part.name} exceeds 700 mm X envelope: [{sbb.min.X:.1f}, {sbb.max.X:.1f}]"
            )
            assert float(sbb.min.Y) >= -half_stowed_xy and float(sbb.max.Y) <= half_stowed_xy, (
                f"stowed solid in {part.name} exceeds 700 mm Y envelope: [{sbb.min.Y:.1f}, {sbb.max.Y:.1f}]"
            )
            assert float(sbb.min.Z) >= -0.1 and float(sbb.max.Z) <= spec.STOWED_LIMIT_Z_MM, (
                f"stowed solid in {part.name} exceeds 700 mm Z envelope: [{sbb.min.Z:.1f}, {sbb.max.Z:.1f}]"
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
        "herbicide_mount_link",
        "herbicide_arm_link",
        "herbicide_clamp_left_link",
        "herbicide_clamp_right_link",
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
        "dice_tower_link",
        "dice_camera_link",
        "dice_lift_link",
        "dice_wrist_link",
        "dice_clamp_left_link",
        "dice_clamp_right_link",
        "odom_wheel_x_link",
        "odom_wheel_y_link",
        "imu_link",
        "lidar_front_link",
        "lidar_rear_link",
    }
    assert set(link_mps.keys()) == expected_links
    for link_name, mp in link_mps.items():
        assert mp.mass_kg > 0.0, f"{link_name}: non-positive mass"
        assert mp.is_positive_definite(), f"{link_name}: inertia tensor is not positive definite"


def test_localization_sensors_placement_and_lidar_height(stowed_assembly) -> None:
    from cad import spec

    sensor_parts = {p.name: p for p in stowed_assembly.parts_by_group("sensors")}
    assert {"odom_wheel_x", "odom_wheel_y", "imu_sensor", "lidar_front", "lidar_rear"} <= set(
        sensor_parts.keys()
    )

    # Measuring wheels touch floor (zmin ~ 0) and stay within 480x480 mm lower tier
    for wname in ("odom_wheel_x", "odom_wheel_y"):
        bb = sensor_parts[wname].shape.bounding_box()
        assert abs(float(bb.min.Z)) <= 0.1
        assert max(abs(float(bb.min.X)), abs(float(bb.max.X))) <= spec.LOWER_TIER_LIMIT_XY_MM / 2.0
        assert max(abs(float(bb.min.Y)), abs(float(bb.max.Y))) <= spec.LOWER_TIER_LIMIT_XY_MM / 2.0

    # Dual 2D LiDAR laser plane z in [55, 80] mm (scans 89 mm official wood frames)
    assert 55.0 <= spec.LIDAR_LASER_PLANE_Z_MM <= 80.0
    for lname in ("lidar_front", "lidar_rear"):
        bb = sensor_parts[lname].shape.bounding_box()
        z_mid = 0.5 * (float(bb.min.Z) + float(bb.max.Z))
        assert abs(z_mid - spec.LIDAR_LASER_PLANE_Z_MM) <= 0.5
        assert max(abs(float(bb.min.X)), abs(float(bb.max.X))) <= spec.LOWER_TIER_LIMIT_XY_MM / 2.0
        assert max(abs(float(bb.min.Y)), abs(float(bb.max.Y))) <= spec.LOWER_TIER_LIMIT_XY_MM / 2.0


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


@pytest.mark.parametrize(
    "pose_name",
    ["stowed", "herbicide_pickup", "herbicide_windup", "herbicide_release", "herbicide_front_0", "herbicide_top_90"],
)
def test_herbicide_mechanism_envelope_and_lower_tier_clearance(all_assemblies, pose_name: str) -> None:
    """Herbicide mechanism must stay within y in [-85, +85] mm and preserve z < 110 mm 480x480 budget."""
    from cad import spec
    from cad.assembly import compute_lower_tier_xy_bbox

    asm = all_assemblies[pose_name]
    h_parts = asm.parts_by_group("herbicide")
    assert h_parts

    for part in h_parts:
        bb = part.shape.bounding_box()
        assert float(bb.min.Y) >= -spec.HERBICIDE_MAX_HALF_WIDTH_Y_MM, (
            f"{pose_name} {part.name}: ymin={bb.min.Y:.1f} < -{spec.HERBICIDE_MAX_HALF_WIDTH_Y_MM}"
        )
        assert float(bb.max.Y) <= spec.HERBICIDE_MAX_HALF_WIDTH_Y_MM, (
            f"{pose_name} {part.name}: ymax={bb.max.Y:.1f} > +{spec.HERBICIDE_MAX_HALF_WIDTH_Y_MM}"
        )
        if pose_name == "herbicide_pickup" and part.name == "herbicide_cradle":
            # Slim lower back-plate support rib intentionally dips below bottle CoM (65 mm) at pickup
            # while maintaining >= 45 mm floor clearance.
            assert 45.0 <= float(bb.min.Z) <= spec.HERBICIDE_BOTTLE_COM_Z_MM - 10.0, (
                f"{pose_name} {part.name}: lower rib zmin={bb.min.Z:.1f} must lie in "
                f"[45.0, {spec.HERBICIDE_BOTTLE_COM_Z_MM - 10.0:.1f}] mm"
            )
        else:
            assert float(bb.min.Z) >= spec.UPPER_TIER_Z_MIN_MM, (
                f"{pose_name} {part.name}: zmin={bb.min.Z:.1f} < {spec.UPPER_TIER_Z_MIN_MM} mm"
            )

    if pose_name != "herbicide_pickup":
        lower_bb = compute_lower_tier_xy_bbox(asm, z_cut_mm=spec.LOWER_TIER_Z_MAX_MM)
        assert lower_bb.size_x <= spec.LOWER_TIER_LIMIT_XY_MM
        assert lower_bb.size_y <= spec.LOWER_TIER_LIMIT_XY_MM


def test_herbicide_bottle_zero_penetration_and_grasp_support(all_assemblies) -> None:
    """Verify 0 mm^3 bottle penetration, closed-clamp grasp, lower CoM support, neck-hook retention, and clean open-clamp exit."""
    import math
    from cad import spec
    from cad.assembly import (
        build_herbicide_bottle_solid,
        build_robot_assembly,
        compute_herbicide_neck_hook_cap_overlap_mm2,
        compute_shape_intersection_volume_mm3,
    )

    # 1. Pickup pose (clamp closed): upright bottle on floor (z = 0..215 mm), zero penetration
    pickup_asm = all_assemblies["herbicide_pickup"]
    pickup_bottle = build_herbicide_bottle_solid(spec.HERBICIDE_PICKUP_ANGLE_DEG)
    pbb = pickup_bottle.bounding_box()
    assert abs(float(pbb.min.Z)) <= 0.2, f"Pickup bottle not on floor: zmin={pbb.min.Z:.2f}"
    assert abs(float(pbb.max.Z) - spec.HERBICIDE_BOTTLE_TOTAL_HEIGHT_MM) <= 0.2

    for part in pickup_asm.parts:
        vol = compute_shape_intersection_volume_mm3(part.shape, pickup_bottle)
        assert vol < spec.INTERFERENCE_TOLERANCE_MM3, (
            f"pickup: {part.name} penetrates 3-tier herbicide bottle by {vol:.3f} mm^3"
        )

    # Explicit pickup clearance check: twin arm root clears drive motor inside support tower
    arm_pickup = pickup_asm.part_by_name("herbicide_swing_arm").shape
    motor_pickup = pickup_asm.part_by_name("herbicide_swing_motor").shape
    assert compute_shape_intersection_volume_mm3(arm_pickup, motor_pickup) < spec.INTERFERENCE_TOLERANCE_MM3

    # Geometric grasp verification at pickup: closed curved jaws wrap deeply past bottle center X
    # (>= 10 mm/side inward wrap -> throat gap <= 47 mm, zero penetration) to retain the bottle positively.
    clamp_l = pickup_asm.part_by_name("herbicide_clamp_left").shape.bounding_box()
    clamp_r = pickup_asm.part_by_name("herbicide_clamp_right").shape.bounding_box()
    bottle_cx = 0.5 * (float(pbb.min.X) + float(pbb.max.X))
    closed_tip_gap = float(clamp_l.min.Y) - float(clamp_r.max.Y)
    wrap_per_side = 0.5 * (spec.HERBICIDE_BOTTLE_BODY_DIAMETER_MM - closed_tip_gap)
    assert 10.0 <= wrap_per_side <= 14.0, (
        f"Closed curved clamp tips should wrap 10..14 mm per side around Ø{spec.HERBICIDE_BOTTLE_BODY_DIAMETER_MM} mm "
        f"bottle (got wrap={wrap_per_side:.2f} mm/side, throat gap={closed_tip_gap:.2f} mm)"
    )
    assert float(clamp_l.min.X) < bottle_cx - 20.0, "Closed left clamp jaw must wrap >=20 mm past bottle center X"
    assert float(clamp_r.min.X) < bottle_cx - 20.0, "Closed right clamp jaw must wrap >=20 mm past bottle center X"
    assert float(clamp_l.max.Z) - float(clamp_l.min.Z) >= 44.0, "Clamp vertical support span should be >= 44 mm"

    # Lower back-plate CoM support check: cradle rear wall must extend strictly below bottle CoM (65 mm)
    # so +185 deg static pre-open does not cantilever-tip, while keeping +X protrusion minimal (<= 7 mm).
    pickup_cradle = pickup_asm.part_by_name("herbicide_cradle").shape
    cradle_bb = pickup_cradle.bounding_box()
    assert float(cradle_bb.min.Z) <= spec.HERBICIDE_BOTTLE_COM_Z_MM - 10.0, (
        f"Cradle lower support rib zmin={cradle_bb.min.Z:.1f} mm must extend >=10 mm below bottle CoM "
        f"({spec.HERBICIDE_BOTTLE_COM_Z_MM:.1f} mm)"
    )
    assert float(cradle_bb.min.Z) >= 45.0, f"Cradle lower rib floor clearance too small: {cradle_bb.min.Z:.1f} mm"
    lower_protrusion_mm = spec.HERBICIDE_CRADLE_CLEARANCE_MM + spec.HERBICIDE_CRADLE_LOWER_RIB_THICKNESS_MM
    assert lower_protrusion_mm <= 7.0, (
        f"Lower rib +X protrusion past bottle body ({lower_protrusion_mm:.1f} mm) should stay <= 7.0 mm "
        "for 89 mm outer wood-frame clearance"
    )

    # Centrifugal retention check: 29 mm neck-hook U-groove overlaps Ø34 mm cap projection (> 20 mm^2)
    pickup_cap_overlap = compute_herbicide_neck_hook_cap_overlap_mm2(
        pickup_cradle, spec.HERBICIDE_PICKUP_ANGLE_DEG
    )
    assert pickup_cap_overlap > 20.0, (
        f"Neck-hook U-groove must hook Ø34 mm cap against centrifugal pull-out "
        f"(overlap={pickup_cap_overlap:.2f} mm^2)"
    )

    # Pre-open verification: opening clamp at pickup clears bottle body laterally for snag-free approach/exit
    pickup_open_asm = build_robot_assembly(
        spec.RobotPoseConfig(
            name="herbicide_pickup_open",
            herbicide_angle_deg=spec.HERBICIDE_PICKUP_ANGLE_DEG,
            herbicide_clamp_open_deg=spec.HERBICIDE_CLAMP_OPEN_ANGLE_DEG,
        )
    )
    open_l = pickup_open_asm.part_by_name("herbicide_clamp_left").shape.bounding_box()
    open_r = pickup_open_asm.part_by_name("herbicide_clamp_right").shape.bounding_box()
    open_inner_gap = float(open_l.min.Y) - float(open_r.max.Y)
    assert open_inner_gap >= spec.HERBICIDE_BOTTLE_BODY_DIAMETER_MM + 4.0, (
        f"Pre-opened clamp inner gap ({open_inner_gap:.2f} mm) must clear Ø67 mm bottle by >= 4 mm"
    )
    assert float(open_l.max.Y) - float(open_r.min.Y) > spec.HERBICIDE_BOTTLE_BODY_DIAMETER_MM + 40.0

    # 2. Windup pose (clamp pre-opened): zero penetration with entire robot (including dice tower)
    windup_asm = all_assemblies["herbicide_windup"]
    windup_bottle = build_herbicide_bottle_solid(spec.HERBICIDE_WINDUP_ANGLE_DEG)
    for part in windup_asm.parts:
        vol = compute_shape_intersection_volume_mm3(part.shape, windup_bottle)
        assert vol < spec.INTERFERENCE_TOLERANCE_MM3, (
            f"windup: {part.name} penetrates 3-tier herbicide bottle by {vol:.3f} mm^3"
        )

    windup_cradle = windup_asm.part_by_name("herbicide_cradle").shape
    windup_cap_overlap = compute_herbicide_neck_hook_cap_overlap_mm2(
        windup_cradle, spec.HERBICIDE_WINDUP_ANGLE_DEG
    )
    assert windup_cap_overlap > 20.0, (
        f"windup: neck-hook cap overlap too small ({windup_cap_overlap:.2f} mm^2)"
    )

    # Geometric L-cradle gravity support at windup: both push wall & neck-hook oppose gravity (0, -1)
    delta_windup = math.radians(spec.HERBICIDE_WINDUP_ANGLE_DEG - spec.HERBICIDE_PICKUP_ANGLE_DEG)
    outer_wall_outward_z = math.sin(delta_windup)
    neck_hook_outward_z = math.cos(delta_windup)
    assert outer_wall_outward_z < -0.2, f"Windup push wall must support gravity (nz={outer_wall_outward_z:.3f})"
    assert neck_hook_outward_z < -0.2, f"Windup neck-hook must support gravity (nz={neck_hook_outward_z:.3f})"

    # 3. Release pose (clamp pre-opened): tangent-forward slide-out has zero collision with jaws/cradle/arm
    release_asm = all_assemblies["herbicide_release"]
    release_arm_parts = [
        p
        for p in release_asm.parts_by_group("herbicide")
        if p.urdf_link != "herbicide_mount_link"
    ]
    for exit_mm in (0.0, 15.0, 30.0, 60.0, 100.0):
        exiting_bottle = build_herbicide_bottle_solid(
            spec.HERBICIDE_RELEASE_ANGLE_DEG, tangent_release_mm=exit_mm
        )
        for part in release_arm_parts:
            vol = compute_shape_intersection_volume_mm3(part.shape, exiting_bottle)
            assert vol < spec.INTERFERENCE_TOLERANCE_MM3, (
                f"release exit={exit_mm} mm: bottle hits {part.name} by {vol:.3f} mm^3"
            )

    # Geometric open-side release check at release pose: forward tangent lies in open quadrant
    delta_rel = math.radians(spec.HERBICIDE_RELEASE_ANGLE_DEG - spec.HERBICIDE_PICKUP_ANGLE_DEG)
    rel_rad = math.radians(spec.HERBICIDE_RELEASE_ANGLE_DEG)
    fwd_x, fwd_z = math.sin(rel_rad), -math.cos(rel_rad)  # Forward sweep tangent (~+30 deg)
    open1_dot = (-math.cos(delta_rel)) * fwd_x + (-math.sin(delta_rel)) * fwd_z
    open2_dot = (math.sin(delta_rel)) * fwd_x + (-math.cos(delta_rel)) * fwd_z
    assert open1_dot > 0.0 and open2_dot > 0.0, "Release tangent must exit cleanly through open side"


def test_dice_grasp_zero_penetration_and_rotation_floor_clearance(all_assemblies) -> None:
    """Verify 150 mm dice zero penetration at grasp, open width tolerance, and >= 20 mm floor clearance at 45 deg roll."""
    from cad import spec
    from cad.assembly import (
        build_dice_cube_solid,
        compute_shape_intersection_volume_mm3,
    )

    # 1. Floor dice cube at grasp_closed (nominal 151 mm inner width): rests on floor, 0 mm^3 penetration
    grasp_closed = all_assemblies["dice_grasp_closed"]
    floor_cube = build_dice_cube_solid(lift_mm=spec.DICE_GRASP_LIFT_MM, wrist_roll_deg=0.0)
    cbb = floor_cube.bounding_box()
    assert abs(float(cbb.min.Z)) <= 0.2, f"Floor dice cube not resting on floor: zmin={cbb.min.Z:.2f}"
    assert abs(float(cbb.max.Z) - spec.DICE_SIDE_MM) <= 0.2

    for part in grasp_closed.parts:
        vol = compute_shape_intersection_volume_mm3(part.shape, floor_cube)
        assert vol < spec.INTERFERENCE_TOLERANCE_MM3, (
            f"dice_grasp_closed: {part.name} penetrates 150 mm dice by {vol:.3f} mm^3"
        )

    # Verify paddle geometry (90..110 mm X depth, 85..100 mm Z height, wraps past cube center X)
    pad_l_bb = grasp_closed.part_by_name("dice_clamp_left").shape.bounding_box()
    pad_r_bb = grasp_closed.part_by_name("dice_clamp_right").shape.bounding_box()
    closed_inner_width = float(pad_l_bb.min.Y) - float(pad_r_bb.max.Y)
    assert abs(closed_inner_width - spec.DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM) <= 0.2
    assert 90.0 <= float(pad_l_bb.max.X) - float(pad_l_bb.min.X) <= 110.0
    assert 85.0 <= float(pad_l_bb.max.Z) - float(pad_l_bb.min.Z) <= 100.0
    assert float(pad_l_bb.min.X) < spec.DICE_CUBE_CENTER_X_MM, (
        "Closed paddles must reach past the dice cube X center for stable clamping"
    )
    assert float(pad_l_bb.min.Z) >= 20.0, "Grasp paddles must stay clear of floor z=0"

    # 2. Grasp open pose: inner width in [195, 210] mm and zero penetration with floor cube
    grasp_open = all_assemblies["dice_grasp_open"]
    open_l_bb = grasp_open.part_by_name("dice_clamp_left").shape.bounding_box()
    open_r_bb = grasp_open.part_by_name("dice_clamp_right").shape.bounding_box()
    open_inner_width = float(open_l_bb.min.Y) - float(open_r_bb.max.Y)
    assert 195.0 <= open_inner_width <= 210.0, (
        f"Full-open dice clamp inner width {open_inner_width:.1f} mm outside [195, 210] mm"
    )
    for part in grasp_open.parts:
        vol = compute_shape_intersection_volume_mm3(part.shape, floor_cube)
        assert vol < spec.INTERFERENCE_TOLERANCE_MM3, (
            f"dice_grasp_open: {part.name} penetrates 150 mm dice by {vol:.3f} mm^3"
        )

    # 3. Lift & rotate poses (0, 45, 90, 180 deg): 0 mm^3 penetration & >= 20 mm floor clearance
    for pose_name, roll_deg in (
        ("dice_rotate_0", 0.0),
        ("dice_rotate_45", 45.0),
        ("dice_rotate_90", 90.0),
        ("dice_rotate_180", 180.0),
    ):
        rot_asm = all_assemblies[pose_name]
        rot_cube = build_dice_cube_solid(lift_mm=spec.DICE_ROTATE_LIFT_MM, wrist_roll_deg=roll_deg)
        rbb = rot_cube.bounding_box()
        assert float(rbb.min.Z) >= spec.DICE_ROTATE_FLOOR_CLEARANCE_MIN_MM, (
            f"{pose_name}: rotated dice z_min={rbb.min.Z:.2f} mm < "
            f"{spec.DICE_ROTATE_FLOOR_CLEARANCE_MIN_MM} mm floor clearance"
        )
        for part in rot_asm.parts:
            vol = compute_shape_intersection_volume_mm3(part.shape, rot_cube)
            assert vol < spec.INTERFERENCE_TOLERANCE_MM3, (
                f"{pose_name}: {part.name} penetrates rotated 150 mm dice by {vol:.3f} mm^3"
            )
        for part_name in ("dice_wrist_bar", "dice_clamp_servo", "dice_clamp_left", "dice_clamp_right"):
            pbb = rot_asm.part_by_name(part_name).shape.bounding_box()
            assert float(pbb.min.Z) >= spec.DICE_ROTATE_FLOOR_CLEARANCE_MIN_MM, (
                f"{pose_name}: {part_name} z_min={pbb.min.Z:.2f} mm < "
                f"{spec.DICE_ROTATE_FLOOR_CLEARANCE_MIN_MM} mm floor clearance"
            )


def test_transform_shape_to_link_frame_is_non_mutating(stowed_assembly) -> None:
    """transform_shape_to_link_frame must not mutate caller-owned PartItem shapes in-place."""
    from cad.assembly import transform_shape_to_link_frame

    for part_name in (
        "herbicide_swing_arm",
        "herbicide_cradle",
        "herbicide_clamp_left",
        "herbicide_clamp_right",
        "dice_camera_mount",
        "dice_lift_carriage",
        "dice_wrist_bar",
        "dice_clamp_left",
        "dice_clamp_right",
    ):
        part = stowed_assembly.part_by_name(part_name)
        bb_before = part.shape.bounding_box()
        before_vals = (
            float(bb_before.min.X),
            float(bb_before.max.X),
            float(bb_before.min.Y),
            float(bb_before.max.Y),
            float(bb_before.min.Z),
            float(bb_before.max.Z),
        )
        _ = transform_shape_to_link_frame(part.shape, part.urdf_link, stowed_assembly.pose)
        bb_after = part.shape.bounding_box()
        after_vals = (
            float(bb_after.min.X),
            float(bb_after.max.X),
            float(bb_after.min.Y),
            float(bb_after.max.Y),
            float(bb_after.min.Z),
            float(bb_after.max.Z),
        )
        for b, a in zip(before_vals, after_vals):
            assert abs(b - a) < 1e-6, f"{part_name} was mutated in-place by transform_shape_to_link_frame"


def test_cad_export_pipeline_and_xacro_integration(tmp_path: Path) -> None:
    import math
    import build123d as b3d
    import yaml
    from cad import spec
    from cad.export import export_all

    outputs = export_all(tmp_path)

    # Verify all required artifacts exist and are non-empty
    required_keys = [
        "stl_base_link",
        "stl_herbicide_mount_link",
        "stl_herbicide_arm_link",
        "stl_herbicide_clamp_left_link",
        "stl_herbicide_clamp_right_link",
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
        "stl_dice_tower_link",
        "stl_dice_camera_link",
        "stl_dice_lift_link",
        "stl_dice_wrist_link",
        "stl_dice_clamp_left_link",
        "stl_dice_clamp_right_link",
        "stl_wheel_omni",
        "step_stowed",
        "step_deployed",
        "inertial_yaml",
        "inertial_xacro",
        "svg_stowed",
        "svg_deployed",
        "svg_herbicide_pickup",
        "svg_herbicide_windup",
        "svg_dice_grasp",
        "svg_dice_rotate_45deg",
    ]
    for key in required_keys:
        assert key in outputs
        assert outputs[key].is_file()
        assert outputs[key].stat().st_size > 0, f"Empty artifact: {key}"

    # Verify YAML summary, stowed bounding box (regression against export mutation), and link inertia
    yaml_data = yaml.safe_load(outputs["inertial_yaml"].read_text(encoding="utf-8"))
    assert spec.TARGET_ROBOT_MASS_MIN_KG <= yaml_data["summary"]["mass_kg"] <= spec.TARGET_ROBOT_MASS_MAX_KG
    assert yaml_data["summary"]["positive_definite"] is True
    summary_bb = yaml_data["summary"]["bounding_box_mm"]
    assert summary_bb["size_x"] <= spec.UPPER_TIER_LIMIT_X_MM
    assert summary_bb["size_y"] <= spec.UPPER_TIER_LIMIT_Y_MM
    assert summary_bb["size_z"] <= spec.UPPER_TIER_Z_MAX_MM
    for link_name, link_info in yaml_data["links"].items():
        assert link_info["positive_definite"] is True, f"YAML link {link_name} not positive definite"

    # Re-import exported stowed STEP and verify every solid stays inside the 700 mm envelope
    step_stowed = b3d.import_step(str(outputs["step_stowed"]))
    step_bb = step_stowed.bounding_box()
    assert float(step_bb.min.X) >= -spec.STOWED_LIMIT_XY_MM / 2.0
    assert float(step_bb.max.X) <= spec.STOWED_LIMIT_XY_MM / 2.0
    assert float(step_bb.min.Y) >= -spec.STOWED_LIMIT_XY_MM / 2.0
    assert float(step_bb.max.Y) <= spec.STOWED_LIMIT_XY_MM / 2.0
    assert float(step_bb.min.Z) >= -0.1
    assert float(step_bb.max.Z) <= spec.STOWED_LIMIT_Z_MM

    # Verify SVG files are valid XML <svg> documents and stowed polylines stay inside viewports
    for svg_key in (
        "svg_stowed",
        "svg_deployed",
        "svg_herbicide_pickup",
        "svg_herbicide_windup",
        "svg_dice_grasp",
        "svg_dice_rotate_45deg",
    ):
        svg_root = ET.parse(outputs[svg_key]).getroot()
        assert svg_root.tag.endswith("svg")

    stowed_svg_root = ET.parse(outputs["svg_stowed"]).getroot()
    polylines = stowed_svg_root.findall(".//{http://www.w3.org/2000/svg}polyline")
    assert polylines, "Expected projected edge polylines in orthographic_stowed.svg"
    # Viewport boxes in orthographic_stowed.svg span y in [90.0, 430.0] (floor line at y ~ 414.5)
    for pl in polylines:
        for pair in pl.attrib["points"].split():
            sx, sy = (float(v) for v in pair.split(","))
            assert 50.0 <= sx <= 1210.0, f"Stowed SVG polyline x={sx} outside panels"
            assert 90.0 <= sy <= 416.0, f"Stowed SVG polyline y={sy} protrudes below floor / viewport"

    # Verify harurobo_cad.urdf.xacro parses cleanly and matches exported Xacro properties & joints
    assert CAD_XACRO_PATH.is_file()
    xacro_text = CAD_XACRO_PATH.read_text(encoding="utf-8")
    xacro_root = ET.fromstring(xacro_text)

    joints_by_name = {j.attrib["name"]: j for j in xacro_root.findall("joint")}
    expected_prismatic_joints = {
        "sakura_lift_left_joint": "0 0 -1",
        "sakura_slide_left_joint": "0 1 0",
        "sakura_fork_left_0_joint": "0 -1 0",
        "sakura_fork_left_1_joint": "0 -1 0",
        "sakura_fork_left_2_joint": "0 -1 0",
        "sakura_lift_right_joint": "0 0 -1",
        "sakura_slide_right_joint": "0 -1 0",
        "sakura_fork_right_0_joint": "0 1 0",
        "sakura_fork_right_1_joint": "0 1 0",
        "sakura_fork_right_2_joint": "0 1 0",
        "dice_lift_joint": "0 0 1",
        "dice_clamp_left_joint": "0 1 0",
        "dice_clamp_right_joint": "0 -1 0",
    }
    for jname, expected_axis in expected_prismatic_joints.items():
        assert jname in joints_by_name, f"Missing joint in harurobo_cad.urdf.xacro: {jname}"
        j_el = joints_by_name[jname]
        assert j_el.attrib.get("type") == "prismatic"
        axis_el = j_el.find("axis")
        assert axis_el is not None and axis_el.attrib.get("xyz") == expected_axis
        assert j_el.find("limit") is not None

    expected_revolute_joints = {
        "herbicide_swing_joint": "0 1 0",
        "herbicide_clamp_left_joint": "0 0 -1",
        "herbicide_clamp_right_joint": "0 0 1",
        "dice_wrist_roll_joint": "1 0 0",
    }
    for jname, expected_axis in expected_revolute_joints.items():
        assert jname in joints_by_name, f"Missing revolute joint in harurobo_cad.urdf.xacro: {jname}"
        j_el = joints_by_name[jname]
        assert j_el.attrib.get("type") == "revolute"
        axis_el = j_el.find("axis")
        assert axis_el is not None and axis_el.attrib.get("xyz") == expected_axis
        assert j_el.find("limit") is not None
        assert j_el.find("dynamics") is not None

    # Verify fixed rear camera mount link & joint
    assert "dice_tower_to_camera" in joints_by_name
    assert joints_by_name["dice_tower_to_camera"].attrib.get("type") == "fixed"
    assert "name=\"dice_camera_link\"" in xacro_text

    props_root = ET.parse(outputs["inertial_xacro"]).getroot()
    xacro_ns_prop = ".//{http://www.ros.org/wiki/xacro}property"
    props_map = {el.attrib["name"]: el.attrib["value"] for el in props_root.findall(xacro_ns_prop)}
    # Swing & clamp limit sign checks: negative lower squeeze/windup < 0 < positive upper/open
    assert float(props_map["cad_herbicide_swing_lower"]) < 0.0 < float(props_map["cad_herbicide_swing_upper"])
    assert float(props_map["cad_herbicide_clamp_lower_rad"]) < 0.0 < float(props_map["cad_herbicide_clamp_open_rad"])

    # Dice URDF limits: squeeze margin (inner width <= 142 mm), open width [195, 210] mm, roll >= +/-180 deg
    dice_clamp_lower_m = float(props_map["cad_dice_clamp_lower"])
    dice_clamp_upper_m = float(props_map["cad_dice_clamp_upper"])
    assert dice_clamp_lower_m < 0.0 < dice_clamp_upper_m
    min_squeeze_width_mm = spec.DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM + 2.0 * dice_clamp_lower_m * 1000.0
    max_open_width_mm = spec.DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM + 2.0 * dice_clamp_upper_m * 1000.0
    assert min_squeeze_width_mm <= 142.0, f"Dice clamp squeeze limit {min_squeeze_width_mm:.1f} mm > 142 mm"
    assert 195.0 <= max_open_width_mm <= 210.0, f"Dice clamp open limit {max_open_width_mm:.1f} mm outside [195, 210] mm"
    assert float(props_map["cad_dice_wrist_roll_lower"]) <= -math.pi
    assert float(props_map["cad_dice_wrist_roll_upper"]) >= math.pi

    gazebo_by_ref = {g.attrib.get("reference"): g for g in xacro_root.findall("gazebo") if g.attrib.get("reference")}
    for clamp_link in (
        "herbicide_clamp_left_link",
        "herbicide_clamp_right_link",
        "dice_clamp_left_link",
        "dice_clamp_right_link",
    ):
        assert clamp_link in gazebo_by_ref, f"Missing <gazebo reference='{clamp_link}'> friction block"
        assert float(gazebo_by_ref[clamp_link].findtext("mu1") or 0) == pytest.approx(1.0)
        assert float(gazebo_by_ref[clamp_link].findtext("mu2") or 0) == pytest.approx(1.0)

    defined_props = set(props_map.keys()) | {
        el.attrib["name"] for el in xacro_root.findall(xacro_ns_prop)
    }
    referenced_cad_props = set(re.findall(r"\$\{-?(cad_[a-z0-9_]+)\}", xacro_text))
    assert referenced_cad_props, "Expected cad_* property references in harurobo_cad.urdf.xacro"
    missing_props = referenced_cad_props - defined_props
    assert not missing_props, f"Missing Xacro properties in inertial_params.xacro: {missing_props}"
