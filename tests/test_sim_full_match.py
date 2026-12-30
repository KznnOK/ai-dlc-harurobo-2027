"""Unit and Gazebo Fortress integration tests for full-field Phase B autonomous match."""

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
    ALL_HERBICIDE_JOINTS,
    ALL_MATCH_ACTIVE_JOINTS,
    BLUE_WEED_ZONE_CENTER_X,
    DICE_MODEL_NAME,
    HERBICIDE_PICKUP_XY_M,
    HERBICIDE_TARGET_BOTTLE_NAME,
    OPPONENT_WEED_BOTTLE_NAMES,
    SAKURA_TARGET_BOTTLE_NAMES,
    TARGET_COMMON_ZONE_SEQUENCE,
    TARGET_OPPONENT_WEED_NAME,
    TARGET_OPPONENT_WEED_XY_M,
    WEED_BOTTLE_NAMES,
    CheckpointLocError,
    FullMatchParams,
    GroundTruthLocalization,
    RecordedFrame,
    RobotPose2D,
    advance_plan_time_with_convergence_gate,
    build_full_match_plan,
    build_sakura_drop_plan,
    build_sakura_pickup_placements,
    compute_omni_body_cmd,
    evaluate_full_match_telemetry,
    format_console_summary,
    generate_full_match_world_sdf,
    inject_full_match_control_plugins,
    render_full_match_report_markdown,
    run_full_match,
    sample_full_match_setpoint,
    write_full_match_reports,
)
from sim.controllers.herbicide_thrower import (
    HERBICIDE_BODY_R_M,
    herbicide_stowed_command,
)
from sim.controllers.sakura_hand import SAKURA_BODY_R_M, SAKURA_SLOT_OFFSETS_X_M
from sim.eval.objects_runner import ObjectPose
from sim.referee.models import MANKAI_DECLARATION_MSG_TYPE, MANKAI_DECLARATION_TOPIC
from sim.worlds.field_map import (
    COMMON_ZONE_RAIL_LEFT_MIN_X,
    COMMON_ZONES,
    COURT_INNER_MAX_M,
    COURT_INNER_MIN_M,
    RED_DICE_SQUARE,
    RED_HERBICIDE_ZONE,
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


def test_sakura_and_herbicide_geometry_clearances() -> None:
    params = FullMatchParams()

    # 1. All 6 pickup bottles strictly inside RED_SAKURA_ZONE
    pickups = build_sakura_pickup_placements()
    assert len(pickups) == 6
    for _name, bx, by in pickups:
        assert RED_SAKURA_ZONE.contains(bx, by, margin=-SAKURA_BODY_R_M)

    # 2. Target herbicide bottle strictly inside RED_HERBICIDE_ZONE
    assert RED_HERBICIDE_ZONE.contains(
        HERBICIDE_PICKUP_XY_M[0], HERBICIDE_PICKUP_XY_M[1], margin=-HERBICIDE_BODY_R_M
    )
    # Approach & pickup robot positions clear west wall, north wall, and slalom top bar (Y=5.862)
    for rx, ry in (params.herbicide_approach_robot_xy_m, params.herbicide_pickup_robot_xy_m):
        assert rx - LOWER_FRAME_HALF_XY_M > COURT_INNER_MIN_M + 0.200
        assert ry - LOWER_FRAME_HALF_XY_M > 5.862 + 0.200
        assert ry + LOWER_FRAME_HALF_XY_M < COURT_INNER_MAX_M - 0.200

    # On-route diagonal shooting point is well west of Common Zone rails and avoids red_weed_03 line of fire
    sx, sy = params.herbicide_shoot_robot_xy_m
    weed_r = OBJECT_SPECS["weed_bottle"].radius_m
    assert sx + LOWER_FRAME_HALF_XY_M < RED_WEED_ZONE_CENTER_X - weed_r - 0.300
    assert (COMMON_ZONE_RAIL_LEFT_MIN_X - sx) >= params.min_throw_rail_clearance_x_m
    assert sy == pytest.approx(HERBICIDE_PICKUP_XY_M[1])
    # Line of fire from (sx, sy) to blue_weed_03 (3.819, 6.000) clears red_weed_03 (3.181, 6.000) horizontally
    frac_at_red_weed = (RED_WEED_ZONE_CENTER_X - sx) / (TARGET_OPPONENT_WEED_XY_M[0] - sx)
    y_at_red_weed = sy + (TARGET_OPPONENT_WEED_XY_M[1] - sy) * frac_at_red_weed
    assert abs(y_at_red_weed - RED_WEED_BOTTLE_Y[2]) >= 0.150, (
        f"Herbicide line of fire passes too close to red_weed_03: dy={abs(y_at_red_weed - RED_WEED_BOTTLE_Y[2]):.3f}m"
    )
    assert params.herbicide_shoot_yaw_rad < -0.10

    # 3. Drop slide within 150 mm actuator limit & robot clears common_rail_left
    assert 0.0 <= params.common_drop_slide_m <= 0.150
    assert (params.common_drop_robot_x_m + LOWER_FRAME_HALF_XY_M) < (COMMON_ZONE_RAIL_LEFT_MIN_X - 0.015)

    # 4. All 6 drop slots target Zones 1, 2, 3, 4, 5, 12 and clear weeds, dividers, and north wall
    drop_slots = build_sakura_drop_plan()
    assert tuple(s.zone_index for s in drop_slots) == TARGET_COMMON_ZONE_SEQUENCE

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

    # Competition-speed timeline completes strictly inside 60.0 s hard limit
    assert 35.0 < plan.total_duration_s <= 60.0, f"Plan too slow: {plan.total_duration_s:.2f}s"
    assert plan.dice_plan.target_face == 6
    assert plan.dice_plan.target_roll_deg == pytest.approx(90.0)

    # Strict competition task order: Dice -> Herbicide -> Sakura -> Mankai
    expected_phases = [
        "startup_settle",
        "exit_start_to_dice",
        "dice_rotation",
        "navigate_to_herbicide_zone",
        "pickup_herbicide",
        "navigate_to_throw_point",
        "throw_herbicide",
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
    stowed = herbicide_stowed_command()
    assert (sp0.robot_ref_x_m, sp0.robot_ref_y_m) == pytest.approx(RED_SPAWN_XY)
    assert sp0.herbicide == stowed
    assert not sp0.declare_mankai
    assert not sp0.done

    sp_end = sample_full_match_setpoint(plan.total_duration_s + 0.1, plan, params)
    assert sp_end.declare_mankai
    assert sp_end.done
    assert sp_end.herbicide == stowed
    assert sp_end.sakura_left.forks_m == pytest.approx((0.045, 0.045, 0.045))
    assert sp_end.sakura_right.forks_m == pytest.approx((0.045, 0.045, 0.045))

    # Verify herbicide arm stays strictly stowed outside herbicide phases AND
    # nominal trajectory AABB has zero outer-frame, opponent-court, or size violations
    from sim.controllers.full_match import build_referee_snapshots
    from sim.referee.models import RefereeConfig
    from sim.referee.scorer import evaluate_run

    active_herb_phases = {"pickup_herbicide", "navigate_to_throw_point", "throw_herbicide"}
    sample_frames = []
    t_s = 0.0
    while t_s <= plan.total_duration_s:
        sp = sample_full_match_setpoint(t_s, plan, params)
        if sp.phase not in active_herb_phases:
            assert sp.herbicide == stowed, f"Herbicide arm not stowed during {sp.phase} at t={t_s:.2f}s"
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
                herbicide_swing_rad=sp.herbicide.swing_rad,
            )
        )
        t_s += 0.10
    ref_check = evaluate_run(build_referee_snapshots(sample_frames), RefereeConfig(team="red"))
    assert ref_check.passed, f"Nominal trajectory violated Referee bounds: {ref_check.violations}"


def test_convergence_gate_holds_under_low_rtf_position_lag() -> None:
    """Verify convergence gate pauses plan_t before sakura_drop until sensor pose converges."""
    params = FullMatchParams()
    plan = build_full_match_plan(params)
    drop_idx = next(i for i, seg in enumerate(plan.segments) if seg.kind == "sakura_drop")
    drop_seg = plan.segments[drop_idx]
    assert drop_seg.converge_before is True

    converged: set[int] = set(range(drop_idx))
    # Robot lags 40 mm behind drop X (simulating low-RTF GUI tracking lag)
    lagged_pose = RobotPose2D(drop_seg.t_start, drop_seg.x0 - 0.040, drop_seg.y0, drop_seg.yaw0)
    plan_t, wait_s, holding = advance_plan_time_with_convergence_gate(
        drop_seg.t_start - 0.01,
        0.02,
        plan,
        lagged_pose,
        converged_seg_indices=converged,
        gate_wait_s=0.0,
    )
    assert holding is True
    assert plan_t == pytest.approx(drop_seg.t_start)
    assert wait_s == pytest.approx(0.02)
    assert drop_idx not in converged

    # Once robot converges within 4 mm, gate releases immediately
    converged_pose = RobotPose2D(drop_seg.t_start + 0.05, drop_seg.x0 - 0.004, drop_seg.y0, drop_seg.yaw0)
    plan_t2, wait_s2, holding2 = advance_plan_time_with_convergence_gate(
        plan_t,
        0.02,
        plan,
        converged_pose,
        converged_seg_indices=converged,
        gate_wait_s=wait_s,
    )
    assert holding2 is False
    assert plan_t2 == pytest.approx(drop_seg.t_start + 0.02)
    assert wait_s2 == pytest.approx(0.0)
    assert drop_idx in converged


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
            f'<joint name="{jn}" type="{"revolute" if ("wrist" in jn or "herbicide" in jn) else "prismatic"}">'
            f'<axis><xyz>0 0 1</xyz><limit><effort>10</effort><velocity>0.2</velocity></limit></axis>'
            f"</joint>"
            for jn in ALL_MATCH_ACTIVE_JOINTS
        ]
    )
    dummy_robot = f'<sdf version="1.7"><model name="harurobo_cad"><link name="base_link"/>{joint_xml}</model></sdf>'
    params = FullMatchParams()
    injected = inject_full_match_control_plugins(dummy_robot, params)
    model = ET.fromstring(injected)

    assert len(ALL_MATCH_ACTIVE_JOINTS) == 17
    joints = {j.get("name"): j for j in model.findall("joint")}
    for jn in ALL_HERBICIDE_JOINTS:
        assert joints[jn].get("type") == "revolute"
    for jn in ALL_MATCH_ACTIVE_JOINTS:
        assert joints[jn].get("type") != "fixed"

    plugins = [p.get("name") for p in model.findall("plugin")]
    assert "ignition::gazebo::systems::JointStatePublisher" in plugins
    assert plugins.count("ignition::gazebo::systems::JointPositionController") == len(ALL_MATCH_ACTIVE_JOINTS)

    world_xml = generate_full_match_world_sdf(injected, params)
    root = ET.fromstring(world_xml)
    model_names = {m.get("name") for m in root.findall("world/model")}
    assert {"field", "harurobo_cad", DICE_MODEL_NAME, HERBICIDE_TARGET_BOTTLE_NAME} <= model_names
    assert set(SAKURA_TARGET_BOTTLE_NAMES) <= model_names
    assert set(WEED_BOTTLE_NAMES) <= model_names
    assert set(OPPONENT_WEED_BOTTLE_NAMES) <= model_names


def _make_synthetic_match_frames(
    *,
    shoot_x: float = 2.400,
    herbicide_before_sakura: bool = True,
    total_time_s: float = 52.0,
    launch_vz_mps: float = 1.65,
) -> tuple[list[RecordedFrame], list[ObjectPose], float]:
    """Build synthetic telemetry frames for testing strict order, 60s limit, and upward throw."""
    dx, dy = RED_DICE_SQUARE.center
    weed_z = OBJECT_SPECS["weed_bottle"].rest_z
    weeds = {
        wname: ObjectPose(0.0, wname, RED_WEED_ZONE_CENTER_X, wy, weed_z, 0.0, 0.0, 0.0)
        for wname, wy in zip(WEED_BOTTLE_NAMES, RED_WEED_BOTTLE_Y)
    }
    opp_weeds_standing = {
        wname: ObjectPose(0.0, wname, BLUE_WEED_ZONE_CENTER_X, wy, 0.0, 0.0, 0.0, 0.0)
        for wname, wy in zip(OPPONENT_WEED_BOTTLE_NAMES, RED_WEED_BOTTLE_Y)
    }
    opp_weeds_toppled = dict(opp_weeds_standing)
    opp_weeds_toppled[TARGET_OPPONENT_WEED_NAME] = ObjectPose(
        15.0, TARGET_OPPONENT_WEED_NAME, BLUE_WEED_ZONE_CENTER_X + 0.12, 6.000, 0.04, 0.0, math.radians(82.0), 0.0
    )
    initial_sakura = {
        name: ObjectPose(0.0, name, bx, by, 0.0, 0.0, 0.0, 0.0)
        for name, bx, by in build_sakura_pickup_placements()
    }
    herb_start = ObjectPose(0.0, HERBICIDE_TARGET_BOTTLE_NAME, HERBICIDE_PICKUP_XY_M[0], HERBICIDE_PICKUP_XY_M[1], 0.0, 0.0, 0.0, 0.0)
    herb_landed = ObjectPose(15.0, HERBICIDE_TARGET_BOTTLE_NAME, 3.825, 6.012, 0.05, 0.0, 1.4, 0.0)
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
            herbicide_pose=herb_start,
            opponent_weed_poses=dict(opp_weeds_standing),
        ),
        RecordedFrame(
            sim_time=5.0,
            phase="dice_rotation",
            robot=ObjectPose(5.0, "harurobo_cad", 2.579, 0.382, 0.0, 0.0, 0.0, math.pi),
            dice=ObjectPose(5.0, DICE_MODEL_NAME, dx, dy, 0.075, math.pi, 0.0, 0.0),
            sakura_poses=dict(initial_sakura),
            weed_poses=weeds,
            slide_left_m=0.0,
            slide_right_m=0.0,
            mankai_declared=False,
            herbicide_pose=herb_start,
            opponent_weed_poses=dict(opp_weeds_standing),
        ),
    ]

    cur_sakura = dict(initial_sakura)
    cur_opp = dict(opp_weeds_standing)
    cur_herb = herb_start

    def _add_herbicide(t_base: float) -> None:
        nonlocal cur_opp, cur_herb
        frames.append(
            RecordedFrame(
                sim_time=t_base,
                phase="navigate_to_throw_point",
                robot=ObjectPose(t_base, "harurobo_cad", shoot_x, 6.000, 0.0, 0.0, 0.0, 0.0),
                dice=ObjectPose(t_base, DICE_MODEL_NAME, dx, dy, 0.075, math.pi, 0.0, 0.0),
                sakura_poses=dict(cur_sakura),
                weed_poses=weeds,
                slide_left_m=0.0,
                slide_right_m=0.0,
                mankai_declared=False,
                herbicide_pose=ObjectPose(t_base, HERBICIDE_TARGET_BOTTLE_NAME, shoot_x - 0.05, 6.000, 0.45, 0.0, 0.0, 0.0),
                opponent_weed_poses=dict(cur_opp),
            )
        )
        cur_opp = dict(opp_weeds_toppled)
        cur_herb = herb_landed
        frames.append(
            RecordedFrame(
                sim_time=t_base + 1.5,
                phase="throw_herbicide",
                robot=ObjectPose(t_base + 1.5, "harurobo_cad", shoot_x, 6.000, 0.0, 0.0, 0.0, 0.0),
                dice=ObjectPose(t_base + 1.5, DICE_MODEL_NAME, dx, dy, 0.075, math.pi, 0.0, 0.0),
                sakura_poses=dict(cur_sakura),
                weed_poses=weeds,
                slide_left_m=0.0,
                slide_right_m=0.0,
                mankai_declared=False,
                herbicide_pose=cur_herb,
                opponent_weed_poses=dict(cur_opp),
            )
        )

    def _add_sakura(t_start: float) -> None:
        t_cur = t_start
        for idx, slot in enumerate(drop_slots):
            bname = SAKURA_TARGET_BOTTLE_NAMES[idx]
            cur_sakura[bname] = ObjectPose(
                t_cur, bname, 3.500, slot.expected_bottle_y_m, 0.0, 0.0, 0.0, 0.0
            )
            frames.append(
                RecordedFrame(
                    sim_time=t_cur,
                    phase=f"place_common_zone_{slot.zone_index}",
                    robot=ObjectPose(t_cur, "harurobo_cad", 2.740, slot.robot_y_m, 0.0, 0.0, 0.0, slot.robot_yaw_rad),
                    dice=ObjectPose(t_cur, DICE_MODEL_NAME, dx, dy, 0.075, math.pi, 0.0, 0.0),
                    sakura_poses=dict(cur_sakura),
                    weed_poses=weeds,
                    slide_left_m=0.0,
                    slide_right_m=0.0,
                    mankai_declared=False,
                    herbicide_pose=cur_herb,
                    opponent_weed_poses=dict(cur_opp),
                )
            )
            t_cur += 2.5

    if herbicide_before_sakura:
        _add_herbicide(13.0)
        _add_sakura(32.0)
    else:
        _add_sakura(15.0)
        _add_herbicide(35.0)

    frames.append(
        RecordedFrame(
            sim_time=total_time_s,
            phase="mankai_declaration",
            robot=ObjectPose(total_time_s, "harurobo_cad", 2.740, 6.568, 0.0, 0.0, 0.0, 0.5 * math.pi),
            dice=ObjectPose(total_time_s, DICE_MODEL_NAME, dx, dy, 0.075, math.pi, 0.0, 0.0),
            sakura_poses=dict(cur_sakura),
            weed_poses=weeds,
            slide_left_m=0.0,
            slide_right_m=0.0,
            mankai_declared=True,
            herbicide_pose=cur_herb,
            opponent_weed_poses=dict(cur_opp),
        )
    )

    # Synthetic ballistic free-flight trace with configurable launch_vz_mps
    vx = 2.90
    z0 = 0.62
    throw_trace: list[ObjectPose] = []
    for k in range(12):
        dt = k * 0.05
        x = shoot_x + 0.15 + vx * dt
        z = max(0.05, z0 + launch_vz_mps * dt - 0.5 * 9.81 * dt * dt)
        throw_trace.append(ObjectPose(14.0 + dt, HERBICIDE_TARGET_BOTTLE_NAME, x, 6.005, z, 0.0, 0.0, 0.0))
    return (frames, throw_trace, total_time_s)


def test_evaluate_full_match_telemetry_and_reports(tmp_path: Path) -> None:
    frames, throw_trace, t_end = _make_synthetic_match_frames(
        shoot_x=2.400, herbicide_before_sakura=True, total_time_s=52.0, launch_vz_mps=1.65
    )
    ckpts = [
        CheckpointLocError("pickup_herbicide", 11.0, 1.8, 1.2, -1.3, 0.05),
        CheckpointLocError("throw_herbicide", 14.5, 2.1, -1.5, 1.5, -0.08),
    ]

    report, ref_result = evaluate_full_match_telemetry(
        dice_scenario="face6_minus_y_plus90",
        frames=frames,
        mankai_topic_published=True,
        mankai_topic_received=True,
        mankai_declared_time_s=t_end,
        timed_out=False,
        fatal_errors=(),
        herbicide_throw_trace=throw_trace,
        checkpoint_loc_errors=ckpts,
    )
    assert report.passed, f"Unexpected failures: {report.failure_reasons}"
    assert report.match_duration_s <= 60.0
    assert report.task_order_valid is True
    assert ref_result is not None and ref_result.task_order_valid is True
    assert (
        report.task_timestamps["dice_done"]
        < report.task_timestamps["herbicide_hit"]
        < report.task_timestamps["sakura_done"]
        < report.task_timestamps["mankai_declared"]
    )
    assert report.total_score == 480
    assert report.violation_count == 0
    assert report.final_dice_face == 6
    assert report.sakura_placed_count == 6
    assert report.sakura_placed_zones == (1, 2, 3, 4, 5, 12)
    assert report.gobuzaki_achieved
    assert report.mankai_achieved
    assert report.mankai_declared
    assert report.opponent_weeds_knocked_down_count == 1
    assert report.opponent_weeds_knocked_down_names == (TARGET_OPPONENT_WEED_NAME,)
    assert report.herbicide_throw is not None
    assert report.herbicide_throw.pickup_succeeded
    assert report.herbicide_throw.upward_parabola
    assert report.herbicide_throw.launch_angle_deg >= 15.0
    assert report.herbicide_throw.rail_clearance_x_m >= 0.65
    assert report.herbicide_throw.cleared_wood_frames
    assert report.herbicide_throw.target_weed_toppled
    assert len(report.checkpoint_localization_errors) == 2

    # Boxed console summary for `--gui` contains all required sections
    console_box = format_console_summary(report, ref_result)
    assert "PASS" in console_box
    assert "480 / 480 pts" in console_box
    assert "射出仰角=" in console_box
    assert "桜ボトル 6 本最終配置" in console_box
    assert "フェーズ別所要時間" in console_box

    json_path, md_path = write_full_match_reports(report, ref_result, tmp_path)
    loaded = json.loads(json_path.read_text(encoding="utf-8"))
    assert loaded["total_score"] == 480
    assert loaded["passed"] is True
    assert loaded["task_order_valid"] is True
    assert loaded["herbicide_throw"]["upward_parabola"] is True
    md_text = md_path.read_text(encoding="utf-8")
    assert "Phase B: All 3 Mechanisms" in md_text
    assert "Upward Parabolic Launch" in md_text
    assert "Strict Task Order" in md_text
    assert "/referee/mankai_declaration" in md_text
    assert "480 / 480 pts" in md_text
    assert render_full_match_report_markdown(report, ref_result) == md_text


def test_hard_asserts_reject_slow_wrong_order_downward_or_close_throw() -> None:
    """Negative tests: >60s, wrong task order, downward throw, or close-range throw must FAIL."""
    # 1. Over 60s limit -> FAIL
    frames_slow, trace_ok, t_slow = _make_synthetic_match_frames(total_time_s=62.5)
    rep_slow, _ = evaluate_full_match_telemetry(
        dice_scenario="face6_minus_y_plus90",
        frames=frames_slow,
        mankai_topic_published=True,
        mankai_topic_received=True,
        mankai_declared_time_s=t_slow,
        timed_out=False,
        fatal_errors=(),
        herbicide_throw_trace=trace_ok,
    )
    assert not rep_slow.passed
    assert any("60.0 s" in r for r in rep_slow.failure_reasons)

    # 2. Wrong task order (sakura before herbicide) -> FAIL
    frames_order, trace_ok, t_end = _make_synthetic_match_frames(herbicide_before_sakura=False)
    rep_order, ref_order = evaluate_full_match_telemetry(
        dice_scenario="face6_minus_y_plus90",
        frames=frames_order,
        mankai_topic_published=True,
        mankai_topic_received=True,
        mankai_declared_time_s=t_end,
        timed_out=False,
        fatal_errors=(),
        herbicide_throw_trace=trace_ok,
    )
    assert not rep_order.passed
    assert rep_order.task_order_valid is False
    assert ref_order is not None and ref_order.task_order_valid is False

    # 3. Negative (downward) launch angle -> FAIL
    frames_down, trace_down, t_end = _make_synthetic_match_frames(launch_vz_mps=-1.2)
    rep_down, _ = evaluate_full_match_telemetry(
        dice_scenario="face6_minus_y_plus90",
        frames=frames_down,
        mankai_topic_published=True,
        mankai_topic_received=True,
        mankai_declared_time_s=t_end,
        timed_out=False,
        fatal_errors=(),
        herbicide_throw_trace=trace_down,
    )
    assert not rep_down.passed
    assert rep_down.herbicide_throw is not None
    assert rep_down.herbicide_throw.launch_angle_deg < 0.0
    assert any("launch angle" in r.lower() for r in rep_down.failure_reasons)

    # 4. Close-range rail-hugging shoot position (X=2.862 m) -> FAIL
    frames_close, trace_close, t_end = _make_synthetic_match_frames(shoot_x=2.862)
    rep_close, _ = evaluate_full_match_telemetry(
        dice_scenario="face6_minus_y_plus90",
        frames=frames_close,
        mankai_topic_published=True,
        mankai_topic_received=True,
        mankai_declared_time_s=t_end,
        timed_out=False,
        fatal_errors=(),
        herbicide_throw_trace=trace_close,
    )
    assert not rep_close.passed
    assert any("too close" in r.lower() for r in rep_close.failure_reasons)

    # 5. Any single own weed toppled or displaced -> FAIL
    frames_weed, trace_ok, t_end = _make_synthetic_match_frames()
    disturbed_weeds = dict(frames_weed[-1].weed_poses)
    disturbed_weeds["red_weed_03"] = ObjectPose(
        t_end, "red_weed_03", RED_WEED_ZONE_CENTER_X + 0.08, 6.000, 0.04, 0.0, math.radians(75.0), 0.0
    )
    frames_weed[-1] = RecordedFrame(
        sim_time=frames_weed[-1].sim_time,
        phase=frames_weed[-1].phase,
        robot=frames_weed[-1].robot,
        dice=frames_weed[-1].dice,
        sakura_poses=frames_weed[-1].sakura_poses,
        weed_poses=disturbed_weeds,
        slide_left_m=0.0,
        slide_right_m=0.0,
        mankai_declared=True,
        herbicide_pose=frames_weed[-1].herbicide_pose,
        opponent_weed_poses=frames_weed[-1].opponent_weed_poses,
    )
    rep_weed, _ = evaluate_full_match_telemetry(
        dice_scenario="face6_minus_y_plus90",
        frames=frames_weed,
        mankai_topic_published=True,
        mankai_topic_received=True,
        mankai_declared_time_s=t_end,
        timed_out=False,
        fatal_errors=(),
        herbicide_throw_trace=trace_ok,
    )
    assert not rep_weed.passed
    assert any("red_weed_03" in r for r in rep_weed.failure_reasons)

    # 6. Duplicate sakura bottles in the same Common Zone slot -> FAIL
    frames_dup, trace_ok, t_end = _make_synthetic_match_frames()
    dup_sakura = dict(frames_dup[-1].sakura_poses)
    dup_sakura["red_sakura_02"] = ObjectPose(
        t_end, "red_sakura_02", 3.500, dup_sakura["red_sakura_01"].y + 0.02, 0.0, 0.0, 0.0, 0.0
    )
    frames_dup[-1] = RecordedFrame(
        sim_time=frames_dup[-1].sim_time,
        phase=frames_dup[-1].phase,
        robot=frames_dup[-1].robot,
        dice=frames_dup[-1].dice,
        sakura_poses=dup_sakura,
        weed_poses=frames_dup[-1].weed_poses,
        slide_left_m=0.0,
        slide_right_m=0.0,
        mankai_declared=True,
        herbicide_pose=frames_dup[-1].herbicide_pose,
        opponent_weed_poses=frames_dup[-1].opponent_weed_poses,
    )
    rep_dup, _ = evaluate_full_match_telemetry(
        dice_scenario="face6_minus_y_plus90",
        frames=frames_dup,
        mankai_topic_published=True,
        mankai_topic_received=True,
        mankai_declared_time_s=t_end,
        timed_out=False,
        fatal_errors=(),
        herbicide_throw_trace=trace_ok,
    )
    assert not rep_dup.passed
    assert any("unique" in r.lower() for r in rep_dup.failure_reasons)


def test_continuous_slalom_polyline_and_clearance_guarantees() -> None:
    """Verify continuous non-stop via-point traversal, bounded loaded accel, and wood/weed clearances."""
    from sim.worlds.generate_field_sdf import build_wood_frame_boxes

    params = FullMatchParams()
    plan = build_full_match_plan(params)

    # Slalom segments must be continuous blended polylines (no stop-and-go at intermediate via-points)
    unloaded_slalom = [s for s in plan.segments if s.phase == "navigate_to_sakura_zone" and s.kind == "polyline"]
    loaded_slalom = [s for s in plan.segments if s.phase == "transport_to_common_zones" and s.kind == "polyline"]
    assert len(unloaded_slalom) == 1 and unloaded_slalom[0].polyline is not None
    assert len(loaded_slalom) == 1 and loaded_slalom[0].polyline is not None
    assert unloaded_slalom[0].polyline.via_point_min_speed_mps >= 0.80
    assert loaded_slalom[0].polyline.via_point_min_speed_mps >= 0.40
    assert loaded_slalom[0].polyline.peak_accel_mps2 <= params.nav_loaded_slalom_accel_mps2 + 0.15

    # Verify >= 50 mm clearance to slalom wood frames and >= 40 mm to all 3 own weeds along entire plan
    boxes = build_wood_frame_boxes()
    slalom_boxes = [b for b in boxes if "slalom" in b.name or b.name in ("wall_west", "red_area1_divider")]
    weed_r = OBJECT_SPECS["weed_bottle"].radius_m
    for phase_check in ("navigate_to_sakura_zone", "transport_to_common_zones"):
        t0, t1 = plan.phase_bounds[phase_check]
        t_s = t0
        hx = 0.331 if phase_check == "transport_to_common_zones" else 0.240
        while t_s <= t1:
            sp = sample_full_match_setpoint(t_s, plan, params)
            for b in slalom_boxes:
                dx = max(0.0, b.x_min - (sp.robot_ref_x_m + hx), (sp.robot_ref_x_m - hx) - b.x_max)
                dy = max(0.0, b.y_min - (sp.robot_ref_y_m + 0.240), (sp.robot_ref_y_m - 0.240) - b.y_max)
                assert math.hypot(dx, dy) >= 0.050, (
                    f"Slalom clearance < 50 mm in {phase_check} at t={t_s:.2f}s vs {b.name}"
                )
            t_s += 0.02

    t_s = 0.0
    while t_s <= plan.total_duration_s:
        sp = sample_full_match_setpoint(t_s, plan, params)
        for wy in RED_WEED_BOTTLE_Y:
            dx = max(0.0, abs(sp.robot_ref_x_m - RED_WEED_ZONE_CENTER_X) - LOWER_FRAME_HALF_XY_M)
            dy = max(0.0, abs(sp.robot_ref_y_m - wy) - LOWER_FRAME_HALF_XY_M)
            assert (math.hypot(dx, dy) - weed_r) >= 0.040, (
                f"Robot clears own weed by < 40 mm in {sp.phase} at t={t_s:.2f}s"
            )
        t_s += 0.02


@pytest.mark.gazebo
def test_full_field_phase_b_autonomous_match_gazebo() -> None:
    if shutil.which("ign") is None:
        pytest.skip("Gazebo Fortress (`ign`) not available in this environment")

    eval_dir_env = os.environ.get("HARUROBO_EVAL_DIR")
    output_dir = Path(eval_dir_env) if eval_dir_env else Path("artifacts")

    params = FullMatchParams(
        dice_scenario="face6_minus_y_plus90",
        localization_mode="sensor",
    )
    report, ref_result = run_full_match(
        params,
        gui=False,
        hold_gui=False,
        output_dir=output_dir,
    )

    assert not report.timed_out, f"Full match timed out: {report.failure_reasons}"
    assert not report.fatal_errors, f"Fatal Gazebo errors: {report.fatal_errors}"
    # Hard competition time limit: sim_time <= 60.0 s
    assert report.match_duration_s <= 60.0, (
        f"Match duration {report.match_duration_s:.2f} s exceeded 60.0 s hard limit"
    )
    # Strict task order: dice_done < herbicide_hit < sakura_done < mankai_declared
    assert ref_result is not None and ref_result.task_order_valid, (
        f"Referee strict task order failed: {report.task_timestamps}"
    )
    assert report.task_order_valid, f"Report strict task order failed: {report.task_timestamps}"
    assert report.localization_mode == "sensor"
    assert report.localization_metrics["lidar_update_count"] > 100
    assert report.localization_metrics["pos_rmse_mm"] <= 15.0, (
        f"Position RMSE exceeded 15 mm: {report.localization_metrics}"
    )
    assert report.localization_metrics["yaw_rmse_deg"] <= 1.5, (
        f"Yaw RMSE exceeded 1.5 deg: {report.localization_metrics}"
    )
    assert len(report.checkpoint_localization_errors) == 2
    assert report.violation_count == 0, f"Referee violations: {report.violation_codes} / {report.failure_reasons}"
    assert report.final_dice_face == 6 and report.dice_changed, f"Dice failed: {report.failure_reasons}"
    assert report.scores["dice_change"] == 20
    assert report.sakura_placed_count == 6, f"Sakura placement failed: {report.sakura_bottles}"
    assert all(b.upright_grounded and b.common_zone is not None for b in report.sakura_bottles)
    assert len({b.common_zone for b in report.sakura_bottles}) == 6, (
        f"Duplicate sakura slots detected: {report.sakura_bottles}"
    )
    assert report.sakura_placed_zones == TARGET_COMMON_ZONE_SEQUENCE
    assert report.gobuzaki_achieved
    assert report.mankai_achieved
    assert report.herbicide_throw is not None
    assert report.herbicide_throw.pickup_succeeded, f"Herbicide pickup failed: {report.herbicide_throw}"
    assert report.herbicide_throw.rail_clearance_x_m >= params.min_throw_rail_clearance_x_m, (
        f"Close-range shoot position not allowed: {report.herbicide_throw}"
    )
    assert report.herbicide_throw.launch_angle_deg >= params.min_throw_launch_angle_deg, (
        f"Downward/flat throw rejected (must be upward parabola): {report.herbicide_throw}"
    )
    assert report.herbicide_throw.cleared_wood_frames, f"Wood clearance failed: {report.herbicide_throw}"
    assert report.herbicide_throw.target_weed_toppled, f"Opponent weed not toppled: {report.herbicide_throw}"
    assert report.opponent_weeds_knocked_down_count >= 1
    assert TARGET_OPPONENT_WEED_NAME in report.opponent_weeds_knocked_down_names
    assert report.mankai_topic_published and report.mankai_topic_received and report.mankai_declared
    assert report.own_weeds_grounded_count == 3
    assert report.total_score == 480
    assert report.passed, f"Full match report failed: {report.failure_reasons}"
