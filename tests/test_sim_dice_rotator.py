"""Unit and headless Gazebo Fortress integration tests for the rear 3-axis dice rotator.

Lightweight unit tests run everywhere (`pytest tests/ -q --tb=short`).
Gazebo Fortress physics tests (`@pytest.mark.gazebo`) run automatically inside
GitHub Actions Docker CI (`sim-ci.yml`) where `ign`, `xacro`, `ros_gz_bridge`,
and exported `cad/build/` STL meshes are available.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import pytest

from sim.controllers.dice_rotator import (
    ALL_ACTIVE_JOINTS,
    CLAMP_LEFT_JOINT_NAME,
    CLAMP_RIGHT_JOINT_NAME,
    DICE_CLAMP_LOWER_M,
    DICE_CLAMP_SQUEEZE_MIN_WIDTH_M,
    DICE_CLAMP_UPPER_M,
    DICE_MODEL_NAME,
    DICE_REST_Z_M,
    DICE_STOWED_PIVOT_Z_M,
    DICE_Z_LIFT_LOWER_M,
    DICE_Z_LIFT_UPPER_M,
    LIFT_JOINT_NAME,
    PHASE3_SCENARIO_NAMES,
    STANDARD_DICE_SCENARIOS,
    WRIST_JOINT_NAME,
    DiceJointStreamParser,
    DiceRotatorParams,
    analyze_dice_trial_telemetry,
    apply_wrist_roll_to_face_normal,
    compute_dice_command_profile,
    compute_dice_phase_timestamps,
    dice_face_world_normals,
    dice_min_corner_z_m,
    dice_top_face_and_tilt_deg,
    generate_dice_test_world_sdf,
    inject_dice_control_plugins,
    plan_dice_rotation,
    render_dice_report_markdown,
    run_dice_rotator_trial,
    summarize_dice_trials,
    write_dice_diagnostic_reports,
)
from sim.controllers.herbicide_thrower import DEFAULT_CAD_BUILD_DIR
from sim.eval.eval_metrics import EVAL_DIR_ENV
from sim.eval.objects_runner import ObjectPose
from sim.referee.scorer import SCORE_DICE_CHANGED

HAS_IGN = shutil.which("ign") is not None
HAS_CAD_BUILD = (DEFAULT_CAD_BUILD_DIR / "inertial_params.xacro").is_file()


# =============================================================================
# Lightweight Unit Tests (Always run in Antigravity & CI)
# =============================================================================
def test_dice_geometry_and_strokes_within_cad_limits() -> None:
    params = DiceRotatorParams()

    assert DICE_Z_LIFT_LOWER_M <= params.grasp_lift_m < params.rotate_lift_m < params.stowed_lift_m <= DICE_Z_LIFT_UPPER_M
    assert DICE_CLAMP_LOWER_M <= params.clamp_squeeze_m < params.clamp_nominal_m < params.clamp_open_m <= DICE_CLAMP_UPPER_M

    # Squeeze inner width stays strictly within URDF lower limit (>= 138 mm) and < 150 mm dice
    assert params.clamp_squeeze_inner_width_mm >= DICE_CLAMP_SQUEEZE_MIN_WIDTH_M * 1000.0
    assert params.clamp_squeeze_inner_width_mm < params.dice_side_m * 1000.0
    assert params.clamp_open_inner_width_mm == pytest.approx(201.0, abs=1e-6)

    # Rotate pivot height keeps 45 deg corner well above floor (>= 20 mm)
    rotate_pivot_z = DICE_STOWED_PIVOT_Z_M + params.rotate_lift_m
    assert rotate_pivot_z >= params.lifted_min_center_z_m
    corner_z_45 = dice_min_corner_z_m(rotate_pivot_z, math.radians(45.0), 0.0, 0.0)
    assert corner_z_45 >= 0.030

    # Rear camera sees the dice inside its vertical FoV at pre-approach standoff
    plan = plan_dice_rotation(0.0, 0.0, 0.0, params=params)
    assert plan.camera_in_fov
    assert plan.camera_elevation_err_deg < 15.0


def test_dice_face_orientation_and_planner_all_6_faces() -> None:
    params = DiceRotatorParams()

    # Check all 6 canonical initial orientations (including +/-X faces that require 90 deg
    # orthogonal Area 2 North approach)
    expected_approaches = {
        "top1_bottom6_180": ("area1_west", 180.0, 1, True),
        "top6_already_0": ("area1_west", 0.0, 6, False),
        "face6_minus_y_plus90": ("area1_west", 90.0, 4, True),
        "face6_plus_y_minus90": ("area1_west", -90.0, 3, True),
        "face6_minus_x_area2_plus90": ("area2_north", 90.0, 5, True),
        "face6_plus_x_area2_minus90": ("area2_north", -90.0, 2, True),
    }

    for name, rpy in STANDARD_DICE_SCENARIOS.items():
        top_face, tilt = dice_top_face_and_tilt_deg(*rpy)
        assert tilt == pytest.approx(0.0, abs=1e-6)

        plan = plan_dice_rotation(*rpy, target_face=6, params=params, scenario_name=name)
        exp_app, exp_roll, exp_init_top, exp_needs = expected_approaches[name]
        assert top_face == exp_init_top
        assert plan.initial_top_face == exp_init_top
        assert plan.approach_direction == exp_app
        assert plan.target_roll_deg == pytest.approx(exp_roll, abs=1e-6)
        assert plan.needs_rotation is exp_needs
        assert plan.camera_in_fov

        # Applying the planned single-shot wrist roll about robot +X must bring face '6' to +Z
        n6_before = dice_face_world_normals(*rpy)[6]
        n6_after = apply_wrist_roll_to_face_normal(n6_before, plan.robot_yaw_rad, plan.target_roll_rad)
        assert n6_after[2] == pytest.approx(1.0, abs=1e-6)

    # Also verify arbitrary 90 deg yaw multiples across all 6 faces
    for base_rpy in STANDARD_DICE_SCENARIOS.values():
        for yaw_deg in (0.0, 90.0, 180.0, -90.0):
            rpy = (base_rpy[0], base_rpy[1], math.radians(yaw_deg))
            plan = plan_dice_rotation(*rpy, target_face=6, params=params)
            n6_before = dice_face_world_normals(*rpy)[6]
            n6_after = apply_wrist_roll_to_face_normal(
                n6_before, plan.robot_yaw_rad, plan.target_roll_rad
            )
            assert n6_after[2] == pytest.approx(1.0, abs=1e-6)


def test_dice_command_profile_and_timestamps() -> None:
    params = DiceRotatorParams()
    plan = plan_dice_rotation(*STANDARD_DICE_SCENARIOS["face6_minus_x_area2_plus90"], params=params)
    ts = compute_dice_phase_timestamps(plan, params)

    assert ts.t_approach_start < ts.t_approach_end < ts.t_grasp_end < ts.t_lift_check
    assert ts.t_lift_check == pytest.approx(ts.t_end_phase1)
    assert ts.t_rotate_start < ts.t_rotate_end < ts.t_place_end < ts.t_release_end < ts.t_end_phase2

    # Start: stowed & nominal closed at standoff
    c0 = compute_dice_command_profile(0.0, plan, params, max_phase=3)
    assert c0.lift_m == pytest.approx(params.stowed_lift_m)
    assert c0.clamp_m == pytest.approx(params.clamp_nominal_m)
    assert (c0.robot_ref_x_m, c0.robot_ref_y_m) == pytest.approx(plan.standoff_robot_xy)

    # Mid-approach: paddles fully open while at stowed height
    c_app = compute_dice_command_profile(0.5 * (ts.t_approach_start + ts.t_approach_end), plan, params, max_phase=3)
    assert c_app.lift_m == pytest.approx(params.stowed_lift_m)
    assert c_app.clamp_m == pytest.approx(params.clamp_open_m)

    # End of Phase 1: lifted to rotate height with squeeze grasp at grasp_robot_xy
    c_p1 = compute_dice_command_profile(ts.t_lift_check - 0.01, plan, params, max_phase=1)
    assert c_p1.lift_m == pytest.approx(params.rotate_lift_m)
    assert c_p1.clamp_m == pytest.approx(params.clamp_squeeze_m)
    assert c_p1.wrist_roll_rad == pytest.approx(0.0)
    assert (c_p1.robot_ref_x_m, c_p1.robot_ref_y_m) == pytest.approx(plan.grasp_robot_xy)

    c_p1_done = compute_dice_command_profile(ts.t_end_phase1 + 0.01, plan, params, max_phase=1)
    assert c_p1_done.done

    # After roll: at target_roll_rad while still lifted and squeezing
    c_rot = compute_dice_command_profile(ts.t_rotate_end + 0.05, plan, params, max_phase=3)
    assert c_rot.wrist_roll_rad == pytest.approx(plan.target_roll_rad)
    assert c_rot.lift_m == pytest.approx(params.rotate_lift_m)
    assert c_rot.clamp_m == pytest.approx(params.clamp_squeeze_m)

    # After release & retreat: stowed, open, retreated clear
    c_end = compute_dice_command_profile(ts.t_end_phase2 + 0.05, plan, params, max_phase=3)
    assert c_end.done
    assert c_end.lift_m == pytest.approx(params.stowed_lift_m)
    assert c_end.clamp_m == pytest.approx(params.clamp_open_m)
    assert (c_end.robot_ref_x_m, c_end.robot_ref_y_m) == pytest.approx(plan.retreat_robot_xy)


def test_inject_dice_control_plugins_and_world_sdf() -> None:
    dummy_robot = f"""<sdf version="1.7">
      <model name="harurobo_cad">
        <link name="base_link"/>
        <joint name="herbicide_swing_joint" type="revolute"/>
        <joint name="sakura_lift_left_joint" type="prismatic"/>
        <joint name="{LIFT_JOINT_NAME}" type="prismatic">
          <axis><xyz>0 0 1</xyz><limit><effort>10</effort><velocity>0.1</velocity></limit></axis>
        </joint>
        <joint name="{WRIST_JOINT_NAME}" type="revolute">
          <axis><xyz>1 0 0</xyz></axis>
        </joint>
        <joint name="{CLAMP_LEFT_JOINT_NAME}" type="prismatic"><axis><xyz>0 1 0</xyz></axis></joint>
        <joint name="{CLAMP_RIGHT_JOINT_NAME}" type="prismatic"><axis><xyz>0 -1 0</xyz></axis></joint>
      </model>
    </sdf>"""
    params = DiceRotatorParams(clamp_effort_n=9.0, clamp_damping=1.2)
    injected = inject_dice_control_plugins(dummy_robot, params, robot_pose_xyz=(-0.582, 0.0, 0.002), robot_yaw_rad=math.pi)
    model = ET.fromstring(injected)

    joints = {j.get("name"): j for j in model.findall("joint")}
    assert joints["herbicide_swing_joint"].get("type") == "fixed"
    assert joints["sakura_lift_left_joint"].get("type") == "fixed"
    assert joints[LIFT_JOINT_NAME].get("type") == "prismatic"
    assert joints[WRIST_JOINT_NAME].get("type") == "revolute"
    assert joints[CLAMP_LEFT_JOINT_NAME].get("type") == "prismatic"
    assert joints[CLAMP_RIGHT_JOINT_NAME].get("type") == "prismatic"
    assert float(joints[CLAMP_LEFT_JOINT_NAME].findtext("axis/limit/effort") or 0) == pytest.approx(9.0)
    assert float(joints[CLAMP_LEFT_JOINT_NAME].findtext("axis/dynamics/damping") or 0) == pytest.approx(1.2)

    plugin_names = [p.get("name") for p in model.findall("plugin")]
    assert "ignition::gazebo::systems::JointStatePublisher" in plugin_names
    assert plugin_names.count("ignition::gazebo::systems::JointPositionController") == len(ALL_ACTIVE_JOINTS)

    world_xml = generate_dice_test_world_sdf(injected, params, dice_initial_rpy=(0.0, 0.0, 0.0))
    world_root = ET.fromstring(world_xml)
    model_names = {m.get("name") for m in world_root.findall("world/model")}
    assert {"test_floor", "dice_zone_wood_frames", "harurobo_cad", DICE_MODEL_NAME} <= model_names


def test_dice_joint_stream_parser() -> None:
    sample_stream = f"""
header {{
  stamp {{
    sec: 1
    nsec: 250000000
  }}
}}
joint {{
  name: "{LIFT_JOINT_NAME}"
  axis1 {{
    position: -0.040
  }}
}}
joint {{
  name: "{WRIST_JOINT_NAME}"
  axis1 {{
    position: 1.5708
  }}
}}
joint {{
  name: "{CLAMP_LEFT_JOINT_NAME}"
  axis1 {{
    position: -0.004
  }}
}}
joint {{
  name: "{CLAMP_RIGHT_JOINT_NAME}"
  axis1 {{
    position: -0.004
  }}
}}
"""
    parser = DiceJointStreamParser()
    samples = []
    for line in sample_stream.splitlines():
        s = parser.feed_line(line)
        if s is not None:
            samples.append(s)
    tail = parser.flush()
    if tail is not None:
        samples.append(tail)

    assert len(samples) == 1
    assert samples[0].sim_time == pytest.approx(1.25)
    assert samples[0].lift_m == pytest.approx(-0.040)
    assert samples[0].wrist_roll_rad == pytest.approx(1.5708)
    assert samples[0].clamp_left_m == pytest.approx(-0.004)
    assert samples[0].clamp_right_m == pytest.approx(-0.004)


def test_analyze_dice_telemetry_pass_fail_and_referee_score(tmp_path: Path) -> None:
    params = DiceRotatorParams()
    plan = plan_dice_rotation(0.0, 0.0, 0.0, target_face=6, params=params, scenario_name="top1_bottom6_180")
    ts = compute_dice_phase_timestamps(plan, params)

    robot_poses = [
        ObjectPose(0.0, "harurobo_cad", plan.standoff_robot_xy[0], plan.standoff_robot_xy[1], 0.0, 0.0, 0.0, plan.robot_yaw_rad),
        ObjectPose(ts.t_lift_check, "harurobo_cad", plan.grasp_robot_xy[0], plan.grasp_robot_xy[1], 0.0, 0.0, 0.0, plan.robot_yaw_rad),
        ObjectPose(ts.t_end_phase2, "harurobo_cad", plan.retreat_robot_xy[0], plan.retreat_robot_xy[1], 0.0, 0.0, 0.0, plan.robot_yaw_rad),
    ]
    dice_poses = [
        ObjectPose(0.0, DICE_MODEL_NAME, 0.0, 0.0, DICE_REST_Z_M, 0.0, 0.0, 0.0),
        ObjectPose(ts.t_approach_end, DICE_MODEL_NAME, 0.002, -0.001, DICE_REST_Z_M, 0.0, 0.0, 0.0),
        ObjectPose(ts.t_lift_check, DICE_MODEL_NAME, 0.0, 0.0, 0.145, 0.0, 0.0, 0.0),
        ObjectPose(0.5 * (ts.t_rotate_start + ts.t_rotate_end), DICE_MODEL_NAME, 0.0, 0.0, 0.145, math.radians(45.0), 0.0, 0.0),
        ObjectPose(ts.t_rotate_end, DICE_MODEL_NAME, 0.0, 0.0, 0.145, math.pi, 0.0, 0.0),
        ObjectPose(ts.t_end_phase2 - 0.10, DICE_MODEL_NAME, 0.004, -0.003, DICE_REST_Z_M, math.pi, 0.0, 0.0),
        ObjectPose(ts.t_end_phase2, DICE_MODEL_NAME, 0.004, -0.003, DICE_REST_Z_M, math.pi, 0.0, 0.0),
    ]

    report = analyze_dice_trial_telemetry(
        trial_index=1,
        max_phase=3,
        plan=plan,
        params=params,
        dice_poses=dice_poses,
        robot_poses=robot_poses,
        timestamps=ts,
        sim_time_reached=ts.t_end_phase2,
        timed_out=False,
        fatal_errors=(),
    )
    assert report.phase1_passed
    assert report.phase2_passed
    assert report.final_top_face == 6
    assert report.grounded_flat
    assert report.inside_dice_zone_no_wood_contact
    assert report.referee_dice_score == SCORE_DICE_CHANGED
    assert report.referee_passed
    assert report.rotate_min_floor_clearance_mm == pytest.approx(38.934, abs=0.2)

    summary = summarize_dice_trials([report], params)
    md = render_dice_report_markdown(summary)
    assert "Rear 3-Axis Wrist-Roll Dice Rotator" in md
    assert "PASS" in md
    assert "+20pt" in md

    json_path, md_path = write_dice_diagnostic_reports(summary, tmp_path)
    assert json_path.is_file() and md_path.is_file()

    # Wrong final face (remains '1') must fail both Phase 2 and Referee 20pt check
    bad_poses = list(dice_poses[:-1]) + [
        ObjectPose(ts.t_end_phase2, DICE_MODEL_NAME, 0.004, -0.003, DICE_REST_Z_M, 0.0, 0.0, 0.0),
    ]
    bad_report = analyze_dice_trial_telemetry(
        trial_index=2,
        max_phase=3,
        plan=plan,
        params=params,
        dice_poses=bad_poses,
        robot_poses=robot_poses,
        timestamps=ts,
        sim_time_reached=ts.t_end_phase2,
        timed_out=False,
        fatal_errors=(),
    )
    assert not bad_report.phase2_passed
    assert bad_report.final_top_face == 1
    assert bad_report.referee_dice_score == 0


# =============================================================================
# Headless Gazebo Fortress Physics Tests (Executed in Docker CI `sim-ci.yml`)
# =============================================================================
@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
def test_dice_phase1_grasp_and_lift() -> None:
    params = DiceRotatorParams()
    report = run_dice_rotator_trial(
        params,
        dice_initial_rpy=STANDARD_DICE_SCENARIOS["top1_bottom6_180"],
        scenario_name="phase1_grasp_lift",
        trial_index=1,
        max_phase=1,
        timeout_sec=90.0,
    )
    assert not report.timed_out, f"Phase 1 timed out at sim_time={report.sim_time_reached_s:.2f}s"
    assert not report.fatal_errors, f"Fatal Gazebo errors: {report.fatal_errors}"
    assert report.phase1_no_knock, f"Phase 1 approach knocked dice: {report.failure_reasons}"
    assert report.phase1_lifted, (
        f"Phase 1 lift failed (z={report.lift_center_z_mm:.1f}mm): {report.failure_reasons}"
    )
    assert report.phase1_passed, f"Phase 1 failed: {report.failure_reasons}"


@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
@pytest.mark.parametrize(
    "scenario_name",
    [
        "face6_minus_y_plus90",
        "face6_plus_y_minus90",
        "top1_bottom6_180",
    ],
)
def test_dice_phase2_rotate_and_soft_place(scenario_name: str) -> None:
    params = DiceRotatorParams()
    report = run_dice_rotator_trial(
        params,
        dice_initial_rpy=STANDARD_DICE_SCENARIOS[scenario_name],
        scenario_name=scenario_name,
        trial_index=1,
        max_phase=2,
        timeout_sec=90.0,
    )
    assert not report.timed_out, f"Phase 2 timed out at sim_time={report.sim_time_reached_s:.2f}s"
    assert not report.fatal_errors, f"Fatal Gazebo errors: {report.fatal_errors}"
    assert report.phase2_passed, (
        f"Phase 2 ({scenario_name}, roll={report.planned_roll_deg:+.0f}deg) failed: "
        f"final_face={report.final_top_face}, tilt={report.final_tilt_deg:.2f}deg, "
        f"min_clr={report.rotate_min_floor_clearance_mm:.1f}mm, reasons={report.failure_reasons}"
    )


@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
def test_dice_phase3_planner_multi_pose_repeatability_5_trials() -> None:
    params = DiceRotatorParams()
    trials = []
    try:
        for idx, scenario_name in enumerate(PHASE3_SCENARIO_NAMES, start=1):
            trials.append(
                run_dice_rotator_trial(
                    params,
                    dice_initial_rpy=STANDARD_DICE_SCENARIOS[scenario_name],
                    scenario_name=scenario_name,
                    trial_index=idx,
                    max_phase=3,
                    timeout_sec=100.0,
                )
            )
    finally:
        if trials:
            summary = summarize_dice_trials(trials, params)
            eval_dir = os.environ.get(EVAL_DIR_ENV)
            if eval_dir:
                write_dice_diagnostic_reports(summary, Path(eval_dir))
            print("\n" + render_dice_report_markdown(summary))

    assert len(trials) == len(PHASE3_SCENARIO_NAMES)
    pass_count = sum(1 for t in trials if t.phase2_passed)
    assert pass_count == len(PHASE3_SCENARIO_NAMES), (
        f"Phase 3 repeatability below {len(PHASE3_SCENARIO_NAMES)}/{len(PHASE3_SCENARIO_NAMES)} "
        f"({pass_count}/{len(PHASE3_SCENARIO_NAMES)} passed). "
        f"See printed diagnostic table / dice_rotator_report.md for physics root cause."
    )
