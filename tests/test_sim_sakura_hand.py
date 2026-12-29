"""Unit and headless Gazebo Fortress integration tests for the 3-bottle sakura hand.

Lightweight unit tests run everywhere (`pytest tests/ -q --tb=short`).
Gazebo Fortress physics tests (`@pytest.mark.gazebo`) run automatically inside
GitHub Actions Docker CI (`sim-ci.yml`) where `ign`, `xacro`, `ros_gz_bridge`,
and exported `cad/build/` STL meshes are available.
"""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import pytest

from cad import spec as cad_spec
from sim.controllers.herbicide_thrower import DEFAULT_CAD_BUILD_DIR
from sim.controllers.sakura_hand import (
    ALL_ACTIVE_JOINTS,
    FORK_JOINT_NAMES,
    LIFT_JOINT_NAME,
    SAKURA_BASE_BOTTLE_Y_M,
    SAKURA_BODY_R_M,
    SAKURA_BOTTLE_NAMES,
    SAKURA_FORK_RETRACT_MAX_M,
    SAKURA_SLIDE_STROKE_MAX_M,
    SAKURA_SLOT_OFFSETS_X_M,
    SAKURA_Z_STROKE_MAX_M,
    SLIDE_JOINT_NAME,
    SakuraHandParams,
    SakuraJointStreamParser,
    analyze_sakura_trial_telemetry,
    compute_sakura_command_profile,
    compute_sakura_phase_timestamps,
    generate_sakura_test_world_sdf,
    inject_sakura_control_plugins,
    render_sakura_report_markdown,
    run_sakura_hand_trial,
    sakura_pickup_bottle_positions_xy,
    sample_trapezoid_move,
    summarize_sakura_trials,
    trapezoid_move_duration,
    write_sakura_diagnostic_reports,
)
from sim.eval.eval_metrics import EVAL_DIR_ENV
from sim.eval.objects_runner import ObjectPose

HAS_IGN = shutil.which("ign") is not None
HAS_CAD_BUILD = (DEFAULT_CAD_BUILD_DIR / "inertial_params.xacro").is_file()


# =============================================================================
# Lightweight Unit Tests (Always run in Antigravity & CI)
# =============================================================================
def test_sakura_geometry_and_strokes_within_cad_limits() -> None:
    params = SakuraHandParams()

    assert 0.0 <= params.carry_lift_m < params.drop_lift_m <= params.pickup_lift_m <= SAKURA_Z_STROKE_MAX_M
    assert 0.0 <= params.carry_slide_m < params.pickup_slide_m <= SAKURA_SLIDE_STROKE_MAX_M
    assert 0.0 < params.drop_slide_m <= SAKURA_SLIDE_STROKE_MAX_M
    assert 0.0 <= params.fork_hold_m < params.fork_retract_m <= SAKURA_FORK_RETRACT_MAX_M

    # Initial fork tips at slide=0 sit at y = 297 + 24 = 321 mm; pickup bottles must clear them
    fork_tip_stowed_y = SAKURA_BASE_BOTTLE_Y_M + cad_spec.SAKURA_FORK_TIP_PAST_CENTER_MM * 1e-3
    bottle_near_face_y = params.pickup_bottle_y_m - SAKURA_BODY_R_M
    assert bottle_near_face_y - fork_tip_stowed_y >= 0.015

    # Verify 3 pickup bottles match CAD 82 mm pitch
    pts = sakura_pickup_bottle_positions_xy(params)
    assert len(pts) == 3
    assert pts[1][0] - pts[0][0] == pytest.approx(0.082, abs=1e-6)
    assert pts[2][0] - pts[1][0] == pytest.approx(0.082, abs=1e-6)

    # Verify all remaining held bottles stay strictly inside the current Common Zone slot X bounds
    # during each individual drop so they never collide with transverse rung wood frames
    slot_bounds = params.slot_inner_x_bounds
    robot_xs = params.robot_drop_xs_m
    for drop_idx in range(3):
        sx0, sx1 = slot_bounds[drop_idx]
        for held_idx in range(drop_idx, 3):
            bx = robot_xs[drop_idx] + SAKURA_SLOT_OFFSETS_X_M[held_idx]
            assert (sx0 + SAKURA_BODY_R_M) < bx < (sx1 - SAKURA_BODY_R_M)


def test_trapezoid_profile_and_sequential_fork_commands() -> None:
    params = SakuraHandParams()
    ts = compute_sakura_phase_timestamps(params)
    assert ts.t_approach_start < ts.t_approach_end < ts.t_pickup_check
    assert ts.t_pickup_check == pytest.approx(ts.t_transport_start)
    assert ts.t_transport_start < ts.t_transport_check < ts.t_slot_drop_start[0]
    assert ts.t_slot_drop_start[0] < ts.t_slot_after_lift[0] < ts.t_slot_drop_start[1]
    assert ts.t_slot_drop_start[1] < ts.t_slot_after_lift[1] < ts.t_slot_drop_start[2]
    assert ts.t_slot_drop_start[2] < ts.t_slot_after_lift[2] == pytest.approx(ts.t_end_phase3)

    # Trapezoid move endpoints and peak speed
    dur = trapezoid_move_duration(1.313, params.transport_max_speed_mps, params.transport_accel_mps2)
    assert dur > 1.5
    x0, v0 = sample_trapezoid_move(0.0, 0.0, 1.313, params.transport_max_speed_mps, params.transport_accel_mps2)
    xm, vm = sample_trapezoid_move(dur * 0.5, 0.0, 1.313, params.transport_max_speed_mps, params.transport_accel_mps2)
    x1, v1 = sample_trapezoid_move(dur, 0.0, 1.313, params.transport_max_speed_mps, params.transport_accel_mps2)
    assert x0 == pytest.approx(0.0) and v0 == pytest.approx(0.0)
    assert xm == pytest.approx(0.6565, abs=1e-4) and vm == pytest.approx(params.transport_max_speed_mps, abs=1e-4)
    assert x1 == pytest.approx(1.313) and v1 == pytest.approx(0.0)

    # Verify strictly 1-by-1 independent fork retraction across slots 0, 1, 2
    c_p1 = compute_sakura_command_profile(ts.t_pickup_check - 0.01, params, max_phase=3)
    assert c_p1.forks_m == (0.0, 0.0, 0.0)

    c_after0 = compute_sakura_command_profile(ts.t_slot_after_lift[0] - 0.01, params, max_phase=3)
    assert c_after0.forks_m == (params.fork_retract_m, 0.0, 0.0)

    c_after1 = compute_sakura_command_profile(ts.t_slot_after_lift[1] - 0.01, params, max_phase=3)
    assert c_after1.forks_m == (params.fork_retract_m, params.fork_retract_m, 0.0)

    c_end = compute_sakura_command_profile(ts.t_end_phase3 + 0.01, params, max_phase=3)
    assert c_end.forks_m == (params.fork_retract_m, params.fork_retract_m, params.fork_retract_m)
    assert c_end.done


def test_inject_sakura_control_plugins_and_world_sdf() -> None:
    dummy_robot = f"""<sdf version="1.7">
      <model name="harurobo_cad">
        <link name="base_link"/>
        <joint name="herbicide_swing_joint" type="revolute"/>
        <joint name="dice_lift_joint" type="prismatic"/>
        <joint name="sakura_lift_right_joint" type="prismatic"/>
        <joint name="{LIFT_JOINT_NAME}" type="prismatic">
          <axis><xyz>0 0 -1</xyz><limit><effort>10</effort><velocity>0.1</velocity></limit></axis>
        </joint>
        <joint name="{SLIDE_JOINT_NAME}" type="prismatic">
          <axis><xyz>0 1 0</xyz></axis>
        </joint>
        <joint name="{FORK_JOINT_NAMES[0]}" type="prismatic"><axis><xyz>0 -1 0</xyz></axis></joint>
        <joint name="{FORK_JOINT_NAMES[1]}" type="prismatic"><axis><xyz>0 -1 0</xyz></axis></joint>
        <joint name="{FORK_JOINT_NAMES[2]}" type="prismatic"><axis><xyz>0 -1 0</xyz></axis></joint>
      </model>
    </sdf>"""
    params = SakuraHandParams(lift_effort_n=55.0, lift_damping=6.0)
    injected = inject_sakura_control_plugins(dummy_robot, params)
    model = ET.fromstring(injected)

    joints = {j.get("name"): j for j in model.findall("joint")}
    assert joints["herbicide_swing_joint"].get("type") == "fixed"
    assert joints["dice_lift_joint"].get("type") == "fixed"
    assert joints["sakura_lift_right_joint"].get("type") == "fixed"
    for jn in ALL_ACTIVE_JOINTS:
        assert joints[jn].get("type") == "prismatic"
    assert float(joints[LIFT_JOINT_NAME].findtext("axis/limit/effort") or 0) == pytest.approx(55.0)
    assert float(joints[LIFT_JOINT_NAME].findtext("axis/dynamics/damping") or 0) == pytest.approx(6.0)

    plugin_names = [p.get("name") for p in model.findall("plugin")]
    assert "ignition::gazebo::systems::JointStatePublisher" in plugin_names
    assert plugin_names.count("ignition::gazebo::systems::JointPositionController") == 5

    world_xml = generate_sakura_test_world_sdf(injected, params)
    world_root = ET.fromstring(world_xml)
    model_names = {m.get("name") for m in world_root.findall("world/model")}
    assert {"test_floor", "common_zone_rails", "harurobo_cad", *SAKURA_BOTTLE_NAMES} <= model_names


def test_sakura_joint_stream_parser() -> None:
    sample_stream = f"""
header {{
  stamp {{
    sec: 2
    nsec: 500000000
  }}
}}
joint {{
  name: "{LIFT_JOINT_NAME}"
  axis1 {{
    position: 0.122
  }}
}}
joint {{
  name: "{SLIDE_JOINT_NAME}"
  axis1 {{
    position: 0.131
  }}
}}
joint {{
  name: "{FORK_JOINT_NAMES[0]}"
  axis1 {{
    position: 0.045
  }}
}}
"""
    parser = SakuraJointStreamParser()
    samples = []
    for line in sample_stream.splitlines():
        s = parser.feed_line(line)
        if s is not None:
            samples.append(s)
    tail = parser.flush()
    if tail is not None:
        samples.append(tail)

    assert len(samples) == 1
    assert samples[0].sim_time == pytest.approx(2.5)
    assert samples[0].lift_m == pytest.approx(0.122)
    assert samples[0].slide_m == pytest.approx(0.131)
    assert samples[0].fork_0_m == pytest.approx(0.045)
    assert samples[0].fork_1_m == pytest.approx(0.0)


def test_analyze_sakura_telemetry_pass_and_failure_detection(tmp_path: Path) -> None:
    params = SakuraHandParams()
    ts = compute_sakura_phase_timestamps(params)
    centers = params.slot_center_xs_m
    y_c = params.common_zone_center_y_m
    r_xs = params.robot_drop_xs_m

    robot_poses = [
        ObjectPose(ts.t_approach_start, "harurobo_cad", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        ObjectPose(ts.t_pickup_check, "harurobo_cad", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        ObjectPose(ts.t_transport_start + 0.5, "harurobo_cad", 0.35, 0.0, 0.0, 0.0, 0.0, 0.0),
        ObjectPose(ts.t_transport_check, "harurobo_cad", r_xs[0], 0.0, 0.0, 0.0, 0.0, 0.0),
        ObjectPose(ts.t_end_phase3, "harurobo_cad", r_xs[2], 0.0, 0.0, 0.0, 0.0, 0.0),
    ]

    # Nominal passing telemetry for all 3 bottles
    bottle_map: dict[str, list[ObjectPose]] = {}
    for idx, bname in enumerate(SAKURA_BOTTLE_NAMES):
        poses = [
            ObjectPose(ts.t_approach_start, bname, SAKURA_SLOT_OFFSETS_X_M[idx], params.pickup_bottle_y_m, 0.001, 0.0, 0.0, 0.0),
            ObjectPose(ts.t_pickup_check, bname, SAKURA_SLOT_OFFSETS_X_M[idx], SAKURA_BASE_BOTTLE_Y_M, 0.128, 0.0, 0.0, 0.0),
            ObjectPose(ts.t_transport_check, bname, r_xs[0] + SAKURA_SLOT_OFFSETS_X_M[idx], SAKURA_BASE_BOTTLE_Y_M, 0.128, 0.0, 0.0, 0.0),
        ]
        for prev in range(idx):
            poses.append(
                ObjectPose(ts.t_slot_after_lift[prev], bname, r_xs[prev] + SAKURA_SLOT_OFFSETS_X_M[idx], y_c, 0.128, 0.0, 0.0, 0.0)
            )
        poses.append(ObjectPose(ts.t_slot_drop_start[idx] + 0.1, bname, centers[idx], y_c, 0.004, 0.03, 0.02, 0.0))
        poses.append(ObjectPose(ts.t_end_phase3, bname, centers[idx] + 0.005, y_c - 0.003, 0.0005, 0.01, 0.01, 0.0))
        bottle_map[bname] = poses

    report = analyze_sakura_trial_telemetry(
        trial_index=1,
        max_phase=3,
        params=params,
        bottle_poses_map=bottle_map,
        robot_poses=robot_poses,
        timestamps=ts,
        sim_time_reached=ts.t_end_phase3,
        timed_out=False,
        fatal_errors=(),
    )
    assert report.phase1_passed
    assert report.phase2_passed
    assert report.phase3_all_independent
    assert report.phase3_upright_count == 3
    assert report.phase3_in_slot_count == 3
    assert report.phase3_passed

    summary = summarize_sakura_trials([report], params)
    md = render_sakura_report_markdown(summary)
    assert "Sakura 3-Bottle Neck-Hook Hand" in md
    assert "PASS" in md

    json_path, md_path = write_sakura_diagnostic_reports(summary, tmp_path)
    assert json_path.is_file() and md_path.is_file()

    # Coupled premature drop on bottle 2 during slot 0 drop must be caught
    bad_map = {k: list(v) for k, v in bottle_map.items()}
    bad_map[SAKURA_BOTTLE_NAMES[2]] = [
        ObjectPose(p.sim_time, p.name, p.x, p.y, 0.001 if abs(p.sim_time - ts.t_slot_after_lift[0]) < 1e-6 else p.z, p.roll, p.pitch, p.yaw)
        for p in bad_map[SAKURA_BOTTLE_NAMES[2]]
    ]
    bad_report = analyze_sakura_trial_telemetry(
        trial_index=2,
        max_phase=3,
        params=params,
        bottle_poses_map=bad_map,
        robot_poses=robot_poses,
        timestamps=ts,
        sim_time_reached=ts.t_end_phase3,
        timed_out=False,
        fatal_errors=(),
    )
    assert not bad_report.phase3_all_independent
    assert not bad_report.phase3_passed


# =============================================================================
# Headless Gazebo Fortress Physics Tests (Executed in Docker CI `sim-ci.yml`)
# =============================================================================
@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
def test_sakura_phase1_pickup_and_lift() -> None:
    params = SakuraHandParams()
    report = run_sakura_hand_trial(
        params,
        trial_index=1,
        max_phase=1,
        timeout_sec=90.0,
    )
    assert not report.timed_out, f"Phase 1 timed out at sim_time={report.sim_time_reached_s:.2f}s"
    assert not report.fatal_errors, f"Fatal Gazebo errors: {report.fatal_errors}"
    assert report.phase1_no_knockdown, f"Phase 1 knockdown: {report.failure_reasons}"
    assert report.phase1_all_lifted, f"Phase 1 lift failed: {report.failure_reasons}"


@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
def test_sakura_phase2_transport_retention() -> None:
    params = SakuraHandParams()
    report = run_sakura_hand_trial(
        params,
        trial_index=1,
        max_phase=2,
        timeout_sec=90.0,
    )
    assert not report.timed_out, f"Phase 2 timed out at sim_time={report.sim_time_reached_s:.2f}s"
    assert not report.fatal_errors, f"Fatal Gazebo errors: {report.fatal_errors}"
    assert report.phase1_passed, f"Phase 1 prerequisite failed: {report.failure_reasons}"
    assert report.phase2_all_retained, (
        f"Phase 2 transport retention failed (dist={report.phase2_transport_distance_m:.2f}m, "
        f"v_peak={report.phase2_peak_speed_mps:.2f}m/s): {report.failure_reasons}"
    )


@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
def test_sakura_phase3_individual_drop_repeatability_3_trials() -> None:
    params = SakuraHandParams()
    trials = []
    try:
        for idx in range(1, 4):
            trials.append(
                run_sakura_hand_trial(
                    params,
                    trial_index=idx,
                    max_phase=3,
                    timeout_sec=120.0,
                )
            )
    finally:
        if trials:
            summary = summarize_sakura_trials(trials, params)
            eval_dir = os.environ.get(EVAL_DIR_ENV)
            if eval_dir:
                write_sakura_diagnostic_reports(summary, Path(eval_dir))
            print("\n" + render_sakura_report_markdown(summary))

    assert len(trials) == 3
    pass_count = sum(1 for t in trials if t.phase3_passed)
    assert pass_count == 3, (
        f"Phase 3 repeatability below 3/3 ({pass_count}/3 passed). "
        f"See printed diagnostic table / sakura_hand_report.md for physics root cause."
    )
