"""Unit and Gazebo Fortress integration tests for full-field Phase A autonomous match."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import pytest

from sim.controllers.dice_rotator import LOWER_FRAME_HALF_XY_M
from sim.controllers.full_match import (
    ALL_MATCH_ACTIVE_JOINTS,
    DICE_MODEL_NAME,
    SAKURA_TARGET_BOTTLE_NAMES,
    TARGET_COMMON_ZONE_SEQUENCE,
    WEED_BOTTLE_NAMES,
    FullMatchParams,
    GroundTruthLocalization,
    RecordedFrame,
    RobotPose2D,
    build_full_match_plan,
    build_sakura_drop_plan,
    build_sakura_pickup_placements,
    compute_omni_body_cmd,
    evaluate_full_match_telemetry,
    generate_full_match_world_sdf,
    inject_full_match_control_plugins,
    render_full_match_report_markdown,
    run_full_match,
    sample_full_match_setpoint,
    write_full_match_reports,
)
from sim.controllers.sakura_hand import SAKURA_BODY_R_M, SAKURA_SLOT_OFFSETS_X_M
from sim.eval.objects_runner import ObjectPose
from sim.referee.models import MANKAI_DECLARATION_MSG_TYPE, MANKAI_DECLARATION_TOPIC
from sim.worlds.field_map import (
    COMMON_ZONE_RAIL_LEFT_MIN_X,
    COMMON_ZONES,
    COURT_INNER_MAX_M,
    RED_DICE_SQUARE,
    RED_SAKURA_ZONE,
    RED_SPAWN_XY,
)
from sim.worlds.objects_spec import (
    OBJECT_SPECS,
    RED_WEED_BOTTLE_Y,
    RED_WEED_ZONE_CENTER_X,
)


def test_mankai_topic_contract() -> None:
    assert MANKAI_DECLARATION_TOPIC == "/referee/mankai_declaration"
    assert MANKAI_DECLARATION_MSG_TYPE == "std_msgs/msg/Bool"


def test_sakura_pickup_and_drop_geometry_clearances() -> None:
    params = FullMatchParams()

    # 1. All 6 pickup bottles strictly inside RED_SAKURA_ZONE
    pickups = build_sakura_pickup_placements()
    assert len(pickups) == 6
    for _name, bx, by in pickups:
        assert RED_SAKURA_ZONE.contains(bx, by, margin=-SAKURA_BODY_R_M)

    # 2. Drop slide within 150 mm actuator limit & robot clears common_rail_left
    assert 0.0 <= params.common_drop_slide_m <= 0.150
    assert (params.common_drop_robot_x_m + LOWER_FRAME_HALF_XY_M) < (COMMON_ZONE_RAIL_LEFT_MIN_X - 0.015)

    # 3. All 6 drop slots target Zones 1, 2, 3, 4, 5, 12 and clear weeds, dividers, and north wall
    drop_slots = build_sakura_drop_plan()
    assert tuple(s.zone_index for s in drop_slots) == TARGET_COMMON_ZONE_SEQUENCE

    weed_r = OBJECT_SPECS["weed_bottle"].radius_m
    for slot in drop_slots:
        zone = COMMON_ZONES[slot.zone_index]
        # Verify exact fork world Y matches expected_bottle_y_m
        fork_dx = SAKURA_SLOT_OFFSETS_X_M[slot.fork_index]
        world_y = slot.robot_y_m + fork_dx * math.sin(slot.robot_yaw_rad)
        assert world_y == pytest.approx(slot.expected_bottle_y_m, abs=1e-6)
        assert zone.contains(3.500, world_y, margin=-SAKURA_BODY_R_M)

        # Robot lower frame clears all 3 red weed bottles along Y
        r_min_y = slot.robot_y_m - LOWER_FRAME_HALF_XY_M
        r_max_y = slot.robot_y_m + LOWER_FRAME_HALF_XY_M
        for wy in RED_WEED_BOTTLE_Y:
            assert (r_max_y < wy - weed_r - 0.030) or (r_min_y > wy + weed_r + 0.030)

        # Robot lower frame clears red_weed_div_south (Y in [2.962, 3.000]) and wall_north (6.962)
        assert (r_max_y < 2.962 - 0.030) or (r_min_y > 3.000 + 0.030)
        assert r_max_y < COURT_INNER_MAX_M - 0.030


def test_full_match_plan_timeline_and_setpoints() -> None:
    params = FullMatchParams(dice_scenario="face6_minus_y_plus90")
    plan = build_full_match_plan(params)

    # Completes comfortably inside official 180 s match time
    assert 40.0 < plan.total_duration_s < 160.0
    assert plan.dice_plan.target_face == 6
    assert plan.dice_plan.target_roll_deg == pytest.approx(90.0)

    expected_phases = [
        "startup_settle",
        "exit_start_to_dice",
        "dice_rotation",
        "navigate_to_sakura_zone",
        "pickup_sakura_left",
        "pickup_sakura_right",
        "transport_to_common_zones",
        "place_common_zone_1",
        "place_common_zone_2",
        "place_common_zone_3",
        "place_common_zone_4",
        "place_common_zone_5",
        "place_common_zone_12",
        "mankai_declaration",
    ]
    assert list(plan.phase_bounds.keys()) == expected_phases

    sp0 = sample_full_match_setpoint(0.0, plan, params)
    assert (sp0.robot_ref_x_m, sp0.robot_ref_y_m) == pytest.approx(RED_SPAWN_XY)
    assert not sp0.declare_mankai
    assert not sp0.done

    sp_end = sample_full_match_setpoint(plan.total_duration_s + 0.1, plan, params)
    assert sp_end.declare_mankai
    assert sp_end.done
    assert sp_end.sakura_left.forks_m == pytest.approx((0.045, 0.045, 0.045))
    assert sp_end.sakura_right.forks_m == pytest.approx((0.045, 0.045, 0.045))

    # Verify nominal trajectory AABB has zero outer-frame, opponent-court, or size violations
    from sim.controllers.full_match import build_referee_snapshots
    from sim.referee.models import RefereeConfig
    from sim.referee.scorer import evaluate_run

    sample_frames = []
    t_s = 0.0
    while t_s <= plan.total_duration_s:
        sp = sample_full_match_setpoint(t_s, plan, params)
        sample_frames.append(
            RecordedFrame(
                sim_time=t_s,
                phase=sp.phase,
                robot=ObjectPose(t_s, "harurobo_cad", sp.robot_ref_x_m, sp.robot_ref_y_m, 0.0, 0.0, 0.0, sp.robot_ref_yaw_rad),
                dice=None,
                sakura_poses={},
                weed_poses={},
                slide_left_m=sp.sakura_left.slide_m,
                slide_right_m=sp.sakura_right.slide_m,
                mankai_declared=False,
            )
        )
        t_s += 0.10
    ref_check = evaluate_run(build_referee_snapshots(sample_frames), RefereeConfig(team="red"))
    assert ref_check.passed, f"Nominal trajectory violated Referee bounds: {ref_check.violations}"


def test_localization_interface_and_omni_controller() -> None:
    loc = GroundTruthLocalization()
    assert loc.get_robot_pose() is None

    loc.update_from_object_pose(ObjectPose(1.5, "harurobo_cad", 1.0, 2.0, 0.0, 0.0, 0.0, 0.5 * math.pi))
    pose = loc.get_robot_pose()
    assert pose == RobotPose2D(1.5, 1.0, 2.0, 0.5 * math.pi)

    # Deadband zero output at target
    assert compute_omni_body_cmd(pose, 1.0, 2.0, 0.5 * math.pi) == (0.0, 0.0, 0.0)

    # Robot facing +Y (yaw=+pi/2): moving +X in world corresponds to -Y in body frame
    vx_b, vy_b, wz = compute_omni_body_cmd(pose, 1.5, 2.0, 0.5 * math.pi)
    assert abs(vx_b) < 1e-6
    assert vy_b < -0.5
    assert abs(wz) < 1e-6


def test_inject_full_match_plugins_and_world_sdf() -> None:
    joint_xml = "\n".join(
        [
            '<joint name="herbicide_swing_joint" type="revolute"/>',
            '<joint name="herbicide_clamp_left_joint" type="revolute"/>',
            '<joint name="herbicide_clamp_right_joint" type="revolute"/>',
            *[
                f'<joint name="{jn}" type="{"revolute" if "wrist" in jn else "prismatic"}">'
                f'<axis><xyz>0 0 1</xyz><limit><effort>10</effort><velocity>0.2</velocity></limit></axis>'
                f"</joint>"
                for jn in ALL_MATCH_ACTIVE_JOINTS
            ],
        ]
    )
    dummy_robot = f'<sdf version="1.7"><model name="harurobo_cad"><link name="base_link"/>{joint_xml}</model></sdf>'
    params = FullMatchParams()
    injected = inject_full_match_control_plugins(dummy_robot, params)
    model = ET.fromstring(injected)

    joints = {j.get("name"): j for j in model.findall("joint")}
    assert joints["herbicide_swing_joint"].get("type") == "fixed"
    assert joints["herbicide_clamp_left_joint"].get("type") == "fixed"
    assert joints["herbicide_clamp_right_joint"].get("type") == "fixed"
    for jn in ALL_MATCH_ACTIVE_JOINTS:
        assert joints[jn].get("type") != "fixed"

    plugins = [p.get("name") for p in model.findall("plugin")]
    assert "ignition::gazebo::systems::JointStatePublisher" in plugins
    assert plugins.count("ignition::gazebo::systems::JointPositionController") == len(ALL_MATCH_ACTIVE_JOINTS)

    world_xml = generate_full_match_world_sdf(injected, params)
    root = ET.fromstring(world_xml)
    model_names = {m.get("name") for m in root.findall("world/model")}
    assert {"field", "harurobo_cad", DICE_MODEL_NAME} <= model_names
    assert set(SAKURA_TARGET_BOTTLE_NAMES) <= model_names
    assert set(WEED_BOTTLE_NAMES) <= model_names


def test_evaluate_full_match_telemetry_and_reports(tmp_path: Path) -> None:
    dx, dy = RED_DICE_SQUARE.center
    weed_z = OBJECT_SPECS["weed_bottle"].rest_z
    weeds = {
        wname: ObjectPose(0.0, wname, RED_WEED_ZONE_CENTER_X, wy, weed_z, 0.0, 0.0, 0.0)
        for wname, wy in zip(WEED_BOTTLE_NAMES, RED_WEED_BOTTLE_Y)
    }
    initial_sakura = {
        name: ObjectPose(0.0, name, bx, by, 0.0, 0.0, 0.0, 0.0)
        for name, bx, by in build_sakura_pickup_placements()
    }
    drop_slots = build_sakura_drop_plan()

    frames: list[RecordedFrame] = [
        RecordedFrame(
            sim_time=0.0,
            phase="startup_settle",
            robot=ObjectPose(0.0, "harurobo_cad", RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.0, 0.0, 0.0, 0.0),
            dice=ObjectPose(0.0, DICE_MODEL_NAME, dx, dy, 0.075, -0.5 * math.pi, 0.0, 0.0),
            sakura_poses=dict(initial_sakura),
            weed_poses=weeds,
            slide_left_m=0.0,
            slide_right_m=0.0,
            mankai_declared=False,
        ),
        RecordedFrame(
            sim_time=10.0,
            phase="dice_rotation",
            robot=ObjectPose(10.0, "harurobo_cad", 2.579, 0.382, 0.0, 0.0, 0.0, math.pi),
            dice=ObjectPose(10.0, DICE_MODEL_NAME, dx, dy, 0.075, math.pi, 0.0, 0.0),
            sakura_poses=dict(initial_sakura),
            weed_poses=weeds,
            slide_left_m=0.0,
            slide_right_m=0.0,
            mankai_declared=False,
        ),
    ]

    cur_sakura = dict(initial_sakura)
    t_cur = 30.0
    for idx, slot in enumerate(drop_slots):
        bname = SAKURA_TARGET_BOTTLE_NAMES[idx]
        cur_sakura[bname] = ObjectPose(
            t_cur, bname, 3.500, slot.expected_bottle_y_m, 0.0, 0.0, 0.0, 0.0
        )
        frames.append(
            RecordedFrame(
                sim_time=t_cur,
                phase=f"place_common_zone_{slot.zone_index}",
                robot=ObjectPose(t_cur, "harurobo_cad", 2.600, slot.robot_y_m, 0.0, 0.0, 0.0, slot.robot_yaw_rad),
                dice=ObjectPose(t_cur, DICE_MODEL_NAME, dx, dy, 0.075, math.pi, 0.0, 0.0),
                sakura_poses=dict(cur_sakura),
                weed_poses=weeds,
                slide_left_m=0.0,
                slide_right_m=0.0,
                mankai_declared=False,
            )
        )
        t_cur += 5.0

    frames.append(
        RecordedFrame(
            sim_time=t_cur,
            phase="mankai_declaration",
            robot=ObjectPose(t_cur, "harurobo_cad", 2.600, 6.568, 0.0, 0.0, 0.0, 0.5 * math.pi),
            dice=ObjectPose(t_cur, DICE_MODEL_NAME, dx, dy, 0.075, math.pi, 0.0, 0.0),
            sakura_poses=dict(cur_sakura),
            weed_poses=weeds,
            slide_left_m=0.0,
            slide_right_m=0.0,
            mankai_declared=True,
        )
    )

    report, ref_result = evaluate_full_match_telemetry(
        dice_scenario="face6_minus_y_plus90",
        frames=frames,
        mankai_topic_published=True,
        mankai_topic_received=True,
        mankai_declared_time_s=t_cur,
        timed_out=False,
        fatal_errors=(),
    )
    assert report.passed, f"Unexpected failures: {report.failure_reasons}"
    assert report.total_score == 480
    assert report.violation_count == 0
    assert report.final_dice_face == 6
    assert report.sakura_placed_count == 6
    assert report.sakura_placed_zones == (1, 2, 3, 4, 5, 12)
    assert report.gobuzaki_achieved
    assert report.mankai_achieved
    assert report.mankai_declared

    json_path, md_path = write_full_match_reports(report, ref_result, tmp_path)
    loaded = json.loads(json_path.read_text(encoding="utf-8"))
    assert loaded["total_score"] == 480
    assert loaded["passed"] is True
    md_text = md_path.read_text(encoding="utf-8")
    assert "Full-Field Autonomous Match Report" in md_text
    assert "/referee/mankai_declaration" in md_text
    assert "480 / 480 pts" in md_text
    assert render_full_match_report_markdown(report, ref_result) == md_text


@pytest.mark.gazebo
def test_full_field_phase_a_autonomous_match_gazebo() -> None:
    if shutil.which("ign") is None:
        pytest.skip("Gazebo Fortress (`ign`) not available in this environment")

    eval_dir_env = os.environ.get("HARUROBO_EVAL_DIR")
    output_dir = Path(eval_dir_env) if eval_dir_env else Path("artifacts")

    params = FullMatchParams(
        dice_scenario="face6_minus_y_plus90",
        localization_mode="sensor",
    )
    report, _ref_result = run_full_match(
        params,
        gui=False,
        hold_gui=False,
        output_dir=output_dir,
    )

    assert not report.timed_out, f"Full match timed out: {report.failure_reasons}"
    assert not report.fatal_errors, f"Fatal Gazebo errors: {report.fatal_errors}"
    assert report.localization_mode == "sensor"
    assert report.localization_metrics["lidar_update_count"] > 100
    assert report.localization_metrics["pos_rmse_mm"] <= 15.0, (
        f"Position RMSE exceeded 15 mm: {report.localization_metrics}"
    )
    assert report.localization_metrics["yaw_rmse_deg"] <= 1.5, (
        f"Yaw RMSE exceeded 1.5 deg: {report.localization_metrics}"
    )
    assert report.violation_count == 0, f"Referee violations: {report.violation_codes} / {report.failure_reasons}"
    assert report.final_dice_face == 6 and report.dice_changed, f"Dice failed: {report.failure_reasons}"
    assert report.scores["dice_change"] == 20
    assert report.sakura_placed_count == 6, f"Sakura placement failed: {report.sakura_bottles}"
    assert report.sakura_placed_zones == TARGET_COMMON_ZONE_SEQUENCE
    assert report.gobuzaki_achieved
    assert report.mankai_achieved
    assert report.mankai_topic_published and report.mankai_topic_received and report.mankai_declared
    assert report.own_weeds_grounded_count == 3
    assert report.total_score == 480
    assert report.passed, f"Full match report failed: {report.failure_reasons}"
