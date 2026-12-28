"""Unit and headless Gazebo Fortress integration tests for the front herbicide swing-arm.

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

from sim.controllers.herbicide_thrower import (
    CLAMP_LEFT_JOINT_NAME,
    CLAMP_RIGHT_JOINT_NAME,
    DEFAULT_CAD_BUILD_DIR,
    HERBICIDE_BODY_H_M,
    HERBICIDE_BODY_R_M,
    HERBICIDE_CAP_H_M,
    HERBICIDE_CAP_R_M,
    HERBICIDE_COM_Z_M,
    HERBICIDE_MASS_KG,
    HERBICIDE_NECK_H_M,
    HERBICIDE_NECK_R_M,
    HERBICIDE_TOTAL_H_M,
    SWING_JOINT_NAME,
    WEED_BODY_R_M,
    WEED_COM_Z_M,
    WEED_MASS_KG,
    WEED_TOTAL_H_M,
    HerbicideThrowParams,
    JointStateSample,
    JointStateStreamParser,
    analyze_trial_telemetry,
    compute_bottom_weighted_bottle_inertia,
    compute_phase_timestamps,
    cradle_hold_center_robot_frame,
    elevation_deg_to_joint_rad,
    generate_herbicide_test_world_sdf,
    get_preset_params,
    herbicide_pickup_bottle_xy_local,
    inject_herbicide_control_plugins,
    joint_rad_to_elevation_deg,
    render_herbicide_report_markdown,
    render_side_view_replay_html,
    render_three_tier_bottle_sdf,
    run_herbicide_throw_trial,
    summarize_repeatability_trials,
    write_herbicide_diagnostic_reports,
)
from sim.eval.eval_metrics import EVAL_DIR_ENV
from sim.eval.objects_runner import ObjectPose

HAS_IGN = shutil.which("ign") is not None
HAS_CAD_BUILD = (DEFAULT_CAD_BUILD_DIR / "inertial_params.xacro").is_file()


# =============================================================================
# Lightweight Unit Tests (Always run in Antigravity & CI)
# =============================================================================
def test_elevation_joint_angle_roundtrip_and_direction() -> None:
    from cad import spec as cad_spec

    assert elevation_deg_to_joint_rad(cad_spec.HERBICIDE_STOWED_ANGLE_DEG) == pytest.approx(0.0, abs=1e-9)
    # Windup (+185 deg) is negative joint angle; release (+120 deg) and pickup (-58 deg) are positive
    assert elevation_deg_to_joint_rad(185.0) < 0.0
    assert elevation_deg_to_joint_rad(120.0) > 0.0
    assert elevation_deg_to_joint_rad(-58.0) > elevation_deg_to_joint_rad(120.0)

    for deg in (-58.0, 0.0, 90.0, 120.0, 155.0, 185.0):
        q = elevation_deg_to_joint_rad(deg)
        assert joint_rad_to_elevation_deg(q) == pytest.approx(deg, abs=1e-9)


def test_pickup_bottle_xy_matches_cad_geometry() -> None:
    bx, by = herbicide_pickup_bottle_xy_local()
    assert bx == pytest.approx(0.200 + 0.260 * math.cos(math.radians(-58.0)), abs=1e-6)
    assert by == pytest.approx(0.0, abs=1e-9)

    cx, cy, cz = cradle_hold_center_robot_frame(-58.0)
    assert cx == pytest.approx(bx, abs=1e-6)
    assert cy == pytest.approx(0.0, abs=1e-9)
    assert cz == pytest.approx(0.179507, abs=1e-4)


def test_three_tier_bottle_inertia_is_physically_valid() -> None:
    for mass, r, h, com_z in (
        (HERBICIDE_MASS_KG, HERBICIDE_BODY_R_M, HERBICIDE_TOTAL_H_M, HERBICIDE_COM_Z_M),
        (WEED_MASS_KG, WEED_BODY_R_M, WEED_TOTAL_H_M, WEED_COM_Z_M),
    ):
        ixx, iyy, izz = compute_bottom_weighted_bottle_inertia(mass, r, h, com_z)
        assert ixx > 0.0 and iyy > 0.0 and izz > 0.0
        assert ixx == pytest.approx(iyy)
        assert ixx + iyy >= izz
        assert iyy + izz >= ixx
        assert izz + ixx >= iyy


def test_render_three_tier_bottle_sdf_has_three_distinct_cylinder_collisions() -> None:
    sdf = render_three_tier_bottle_sdf(
        "test_herbicide",
        0.338,
        0.0,
        0.001,
        body_radius_m=HERBICIDE_BODY_R_M,
        body_height_m=HERBICIDE_BODY_H_M,
        neck_radius_m=HERBICIDE_NECK_R_M,
        neck_height_m=HERBICIDE_NECK_H_M,
        cap_radius_m=HERBICIDE_CAP_R_M,
        cap_height_m=HERBICIDE_CAP_H_M,
        mass_kg=HERBICIDE_MASS_KG,
        com_z_m=HERBICIDE_COM_Z_M,
        rgba="0.95 0.85 0.10 1",
    )
    model = ET.fromstring(sdf)
    assert model.tag == "model"
    link = model.find("link")
    assert link is not None
    cols = {c.get("name"): c for c in link.findall("collision")}
    assert set(cols.keys()) == {"body_collision", "neck_collision", "cap_collision"}
    assert float(cols["body_collision"].findtext("geometry/cylinder/radius") or 0) == pytest.approx(
        0.0335, abs=1e-5
    )
    assert float(cols["neck_collision"].findtext("geometry/cylinder/radius") or 0) == pytest.approx(
        0.014, abs=1e-5
    )
    assert float(cols["cap_collision"].findtext("geometry/cylinder/radius") or 0) == pytest.approx(
        0.017, abs=1e-5
    )


def test_inject_herbicide_control_plugins_and_world_sdf() -> None:
    dummy_robot = f"""<sdf version="1.7">
      <model name="harurobo_cad">
        <link name="base_link"/>
        <joint name="{SWING_JOINT_NAME}" type="revolute">
          <axis><xyz>0 1 0</xyz><limit><effort>10</effort><velocity>5</velocity></limit></axis>
        </joint>
        <joint name="{CLAMP_LEFT_JOINT_NAME}" type="revolute"/>
        <joint name="{CLAMP_RIGHT_JOINT_NAME}" type="revolute"/>
        <joint name="sakura_lift_left_joint" type="prismatic"/>
        <joint name="dice_lift_joint" type="prismatic"/>
      </model>
    </sdf>"""
    params = HerbicideThrowParams(swing_effort_nm=28.0, swing_damping=0.08)
    assert -7.0 <= params.clamp_closed_deg < 0.0
    assert params.clamp_open_deg == pytest.approx(55.0)
    injected = inject_herbicide_control_plugins(dummy_robot, params)
    model = ET.fromstring(injected)

    joints = {j.get("name"): j for j in model.findall("joint")}
    assert joints["sakura_lift_left_joint"].get("type") == "fixed"
    assert joints["dice_lift_joint"].get("type") == "fixed"
    assert float(joints[SWING_JOINT_NAME].findtext("axis/limit/effort") or 0) == pytest.approx(28.0)
    assert float(
        joints[SWING_JOINT_NAME].findtext("axis/dynamics/damping") or 0
    ) == pytest.approx(0.08)

    plugin_names = [p.get("name") for p in model.findall("plugin")]
    assert "ignition::gazebo::systems::JointStatePublisher" in plugin_names
    assert plugin_names.count("ignition::gazebo::systems::JointPositionController") == 3

    world_xml = generate_herbicide_test_world_sdf(injected, params, include_weed_target=True)
    world_root = ET.fromstring(world_xml)
    model_names = {m.get("name") for m in world_root.findall("world/model")}
    assert {"test_floor", "common_zone_rails", "harurobo_cad", "herbicide_bottle_target", "weed_bottle_target"} <= model_names


def test_joint_state_stream_parser_parses_multiple_frames() -> None:
    sample_stream = f"""
header {{
  stamp {{
    sec: 1
    nsec: 250000000
  }}
}}
joint {{
  name: "{SWING_JOINT_NAME}"
  axis1 {{
    position: 0.261799
    velocity: 8.5
  }}
}}
joint {{
  name: "{CLAMP_LEFT_JOINT_NAME}"
  axis1 {{
    position: 0.785398
    velocity: 0.0
  }}
}}

header {{
  stamp {{
    sec: 1
    nsec: 300000000
  }}
}}
joint {{
  name: "{SWING_JOINT_NAME}"
  axis1 {{
    position: 0.300000
    velocity: 0.1
  }}
}}
"""
    parser = JointStateStreamParser()
    samples = []
    for line in sample_stream.splitlines():
        s = parser.feed_line(line)
        if s is not None:
            samples.append(s)
    tail = parser.flush()
    if tail is not None:
        samples.append(tail)

    from cad import spec as cad_spec

    assert len(samples) == 2
    assert samples[0].sim_time == pytest.approx(1.25)
    assert samples[0].elevation_deg == pytest.approx(cad_spec.HERBICIDE_STOWED_ANGLE_DEG - 15.0, abs=1e-2)
    assert samples[0].swing_vel_radps == pytest.approx(8.5)
    assert samples[1].sim_time == pytest.approx(1.30)


def test_analyze_trial_telemetry_and_report_rendering(tmp_path: Path) -> None:
    params = HerbicideThrowParams()
    t_pick, t_wind, t_throw = compute_phase_timestamps(params)
    bx, _ = herbicide_pickup_bottle_xy_local()

    # Build synthetic nominal trajectory (Phase 1 + Phase 2 + Phase 3 all pass)
    robot_poses = [
        ObjectPose(t, "harurobo_cad", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        for t in (t_pick, t_wind, t_throw, t_throw + 0.10, t_throw + 0.15, t_throw + 0.30, t_throw + 0.60)
    ]
    cx_w, _, cz_w = cradle_hold_center_robot_frame(params.windup_angle_deg)
    bottle_poses = [
        ObjectPose(t_pick, "herbicide_bottle_target", bx, 0.0, 0.001, 0.0, 0.0, 0.0),
        ObjectPose(t_wind, "herbicide_bottle_target", cx_w, 0.0, cz_w - 0.18, 0.0, 0.0, 0.0),
        ObjectPose(t_throw, "herbicide_bottle_target", cx_w, 0.0, cz_w - 0.18, 0.0, 0.0, 0.0),
        # Release near 120 deg with forward/upward velocity
        ObjectPose(t_throw + 0.10, "herbicide_bottle_target", 0.15, 0.0, 0.55, 0.0, 0.2, 0.0),
        ObjectPose(t_throw + 0.15, "herbicide_bottle_target", 0.28, 0.0, 0.63, 0.0, 0.3, 0.0),
        # Passing over Common Zone rails [0.550, 0.926] well above 0.089 m
        ObjectPose(t_throw + 0.30, "herbicide_bottle_target", 0.72, 0.01, 0.48, 0.0, 0.6, 0.0),
        # Landing near 1.22 m, y = +12 mm
        ObjectPose(t_throw + 0.60, "herbicide_bottle_target", 1.22, 0.012, 0.05, 0.0, 1.4, 0.0),
    ]
    weed_poses = [
        ObjectPose(t_pick, "weed_bottle_target", 1.20, 0.0, 0.001, 0.0, 0.0, 0.0),
        ObjectPose(t_throw + 0.60, "weed_bottle_target", 1.25, 0.02, 0.04, 0.0, 1.45, 0.0),
    ]
    joint_samples = [
        JointStateSample(t_pick, elevation_deg_to_joint_rad(params.pickup_angle_deg), 0.0, 0.0, 0.0),
        JointStateSample(t_wind, elevation_deg_to_joint_rad(params.windup_angle_deg), 0.0, 0.0, 0.0),
        JointStateSample(t_throw, elevation_deg_to_joint_rad(params.windup_angle_deg), 0.0, 0.78, 0.78),
        JointStateSample(t_throw + 0.10, elevation_deg_to_joint_rad(122.0), 8.2, 0.78, 0.78),
        JointStateSample(t_throw + 0.15, elevation_deg_to_joint_rad(120.0), 0.2, 0.78, 0.78),
        JointStateSample(t_throw + 0.60, elevation_deg_to_joint_rad(120.0), 0.0, 0.78, 0.78),
    ]

    report = analyze_trial_telemetry(
        trial_index=1,
        params=params,
        bottle_poses=bottle_poses,
        robot_poses=robot_poses,
        weed_poses=weed_poses,
        joint_samples=joint_samples,
        t_pickup_check=t_pick,
        t_windup_check=t_wind,
        t_throw_start=t_throw,
        sim_time_reached=t_throw + 0.60,
        timed_out=False,
        fatal_errors=(),
    )
    assert report.phase1_passed
    assert report.phase2_passed
    assert report.phase3_weed_toppled
    assert report.wood_clearance_z_m == pytest.approx(0.48)
    assert report.landing_x_m == pytest.approx(1.22)

    summary = summarize_repeatability_trials([report], params)
    md = render_herbicide_report_markdown(summary)
    assert "Herbicide Swing-Arm" in md
    assert "PASS" in md

    json_path, md_path = write_herbicide_diagnostic_reports(summary, tmp_path)
    assert json_path.is_file() and md_path.is_file()

    assert get_preset_params("run4").release_angle_deg == pytest.approx(112.0)
    assert get_preset_params("run5").throw_clamp_open_delay_sec == pytest.approx(0.010)
    html = render_side_view_replay_html(
        params=params,
        report=report,
        robot_poses=robot_poses,
        bottle_poses=bottle_poses,
        weed_poses=weed_poses,
        joint_samples=joint_samples,
        t_throw_start=t_throw,
    )
    assert "<canvas" in html and "Jump to Throw" in html


# =============================================================================
# Headless Gazebo Fortress Physics Tests (Executed in Docker CI `sim-ci.yml`)
# =============================================================================
@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
def test_herbicide_phase1_pickup_and_windup() -> None:
    params = HerbicideThrowParams()
    report = run_herbicide_throw_trial(
        params,
        trial_index=1,
        run_throw=False,
        include_weed_target=False,
        timeout_sec=90.0,
    )
    assert not report.timed_out, f"Phase 1 timed out at sim_time={report.sim_time_reached_s:.2f}s"
    assert not report.fatal_errors, f"Fatal Gazebo errors: {report.fatal_errors}"
    assert report.phase1_pickup_engaged, f"Phase 1 pickup failed: {report.failure_reasons}"
    assert report.phase1_windup_held, (
        f"Phase 1 windup retention failed (dist={report.windup_bottle_dist_m*1000:.1f}mm): "
        f"{report.failure_reasons}"
    )


@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
def test_herbicide_phase2_release_and_trajectory() -> None:
    params = HerbicideThrowParams()
    report = run_herbicide_throw_trial(
        params,
        trial_index=1,
        run_throw=True,
        include_weed_target=False,
        timeout_sec=90.0,
    )
    assert not report.timed_out, f"Phase 2 timed out at sim_time={report.sim_time_reached_s:.2f}s"
    assert not report.fatal_errors, f"Fatal Gazebo errors: {report.fatal_errors}"
    assert report.phase1_passed, f"Phase 1 prerequisite failed: {report.failure_reasons}"
    assert report.phase2_preopen_held, f"Pre-open failed: {report.failure_reasons}"
    assert report.phase2_no_centrifugal_slip, (
        f"Premature centrifugal slip at elev={report.release.arm_elevation_deg:.1f}deg: "
        f"{report.failure_reasons}"
    )
    assert report.phase2_clean_release, f"Snagged or low-speed release: {report.failure_reasons}"
    assert report.phase2_cleared_wood_frames, (
        f"Wood clearance failed (wood_z={report.wood_clearance_z_m}, land_x={report.landing_x_m:.3f}m)"
    )
    assert report.phase2_range_in_target_band, (
        f"Landing X={report.landing_x_m:.3f}m out of [1.0, 1.5]m "
        f"(release v=({report.release.bottle_vx_mps:.2f}, {report.release.bottle_vz_mps:.2f}) m/s)"
    )
    assert report.phase2_lateral_within_tolerance, (
        f"Lateral deviation Y={report.landing_y_m*1000:.1f}mm exceeds +/-60 mm"
    )


@pytest.mark.gazebo
@pytest.mark.skipif(
    not (HAS_IGN and HAS_CAD_BUILD),
    reason="Requires Gazebo Fortress (`ign`) and exported `cad/build/` STL/Xacro assets",
)
def test_herbicide_phase3_target_hit_repeatability_5_trials() -> None:
    params = HerbicideThrowParams()
    trials = []
    try:
        for idx in range(1, 6):
            trials.append(
                run_herbicide_throw_trial(
                    params,
                    trial_index=idx,
                    run_throw=True,
                    include_weed_target=True,
                    timeout_sec=90.0,
                )
            )
    finally:
        if trials:
            summary = summarize_repeatability_trials(trials, params)
            eval_dir = os.environ.get(EVAL_DIR_ENV)
            if eval_dir:
                write_herbicide_diagnostic_reports(summary, Path(eval_dir))
            print("\n" + render_herbicide_report_markdown(summary))

    assert len(trials) == 5
    topple_count = sum(1 for t in trials if t.phase3_weed_toppled)
    assert topple_count >= 4, (
        f"Phase 3 repeatability below 4/5 ({topple_count}/5 toppled). "
        f"See printed diagnostic table / herbicide_throw_report.md for physics root cause."
    )
