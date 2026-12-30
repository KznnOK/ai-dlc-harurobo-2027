"""Unit and Gazebo Fortress integration tests for v2 Step 1 continuous-curve drive."""

from __future__ import annotations

import ast
import json
import math
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import pytest

from sim.controllers.v2_curve_drive import (
    STOWED_MECHANISM_JOINT_PREFIXES,
    TelemetrySample,
    V2CurveDriveParams,
    evaluate_v2_curve_telemetry,
    generate_v2_world_sdf,
    lock_all_mechanisms_stowed_sdf,
    render_v2_curve_report_markdown,
    run_v2_curve_drive,
    sample_route_command,
    write_v2_curve_reports,
)
from sim.localization import (
    CircleObstacle2D,
    EkfLocalizerConfig,
    SensorFusionLocalization,
    SensorNoiseConfig,
    SensorSuiteSimulator,
    compute_localization_metrics,
)
from sim.navigation.curve_tracker import (
    HARD_MAX_ACCEL_MPS2,
    HARD_MAX_OMEGA_RPS,
    HARD_MAX_SPEED_MPS,
    CurveTracker,
    DriveLimits,
    FieldObstacleMap,
    build_fillet_curve_path,
    build_plan_b_route,
    plan_time_optimal_profile,
    wrap_angle,
)
from sim.worlds.field_map import RED_DICE_SQUARE, RED_SPAWN_XY
from sim.worlds.objects_spec import RED_WEED_BOTTLE_Y, RED_WEED_ZONE_CENTER_X


def test_hard_physical_limits_rejected_when_exceeded() -> None:
    """Any configuration exceeding 2.5 m/s, 3.5 m/s^2, or 4.0 rad/s MUST fail."""
    with pytest.raises(ValueError):
        DriveLimits(v_max_mps=2.51)
    with pytest.raises(ValueError):
        DriveLimits(a_max_mps2=3.51)
    with pytest.raises(ValueError):
        DriveLimits(omega_max_rps=4.01)
    with pytest.raises(ValueError):
        DriveLimits(j_max_mps3=0.0)
    with pytest.raises(ValueError):
        DriveLimits(a_lat_max_mps2=3.40, a_max_mps2=3.20)

    # Exact boundary limits are accepted
    lim = DriveLimits(
        v_max_mps=HARD_MAX_SPEED_MPS,
        a_max_mps2=HARD_MAX_ACCEL_MPS2,
        a_lat_max_mps2=HARD_MAX_ACCEL_MPS2,
        omega_max_rps=HARD_MAX_OMEGA_RPS,
    )
    assert lim.v_max_mps == HARD_MAX_SPEED_MPS
    assert lim.a_max_mps2 == HARD_MAX_ACCEL_MPS2
    assert lim.omega_max_rps == HARD_MAX_OMEGA_RPS


def test_strict_ground_truth_isolation_in_curve_tracker() -> None:
    """AST verification: `sim/navigation/curve_tracker.py` never imports ground-truth types."""
    tracker_path = (
        Path(__file__).resolve().parents[1] / "sim" / "navigation" / "curve_tracker.py"
    )
    tree = ast.parse(tracker_path.read_text(encoding="utf-8"))

    forbidden = {
        "ObjectPose",
        "GroundTruthLocalization",
        "PoseVStreamParser",
        "dynamic_pose",
    }
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.module:
            assert "objects_runner" not in node.module
            for alias in node.names:
                assert alias.name not in forbidden
        elif isinstance(node, ast.Name):
            assert node.id not in forbidden


def test_fillet_curve_and_profile_respect_kinematics_and_parallel_yaw() -> None:
    """Fillet curve connects corners smoothly with bounded curvature and parallel yaw."""
    curve = build_fillet_curve_path(
        [(0.5, 0.5), (2.5, 0.5), (2.5, 2.5)],
        fillet_radii_m=(0.80,),
        ds=0.02,
    )
    assert curve.total_length_m > 3.5
    assert curve.effective_radii_m[0] == pytest.approx(0.80, abs=1e-3)

    lim = DriveLimits(v_max_mps=2.40, a_max_mps2=3.20, a_lat_max_mps2=2.40, omega_max_rps=3.50)
    prof = plan_time_optimal_profile(
        curve, lim, yaw_start_rad=0.0, yaw_end_rad=math.pi
    )
    assert prof.max_speed_mps <= lim.v_max_mps + 1e-6
    assert prof.max_accel_mps2 <= lim.a_max_mps2 + 1e-3
    assert prof.max_lat_accel_mps2 <= lim.a_lat_max_mps2 + 1e-3
    assert prof.max_omega_rps <= lim.omega_max_rps + 1e-6
    # Yaw finishes simultaneously with translation (no in-place spin tail)
    assert wrap_angle(prof.samples[-1].yaw - math.pi) == pytest.approx(0.0, abs=1e-3)
    assert prof.samples[0].speed == pytest.approx(0.0, abs=1e-3)
    assert prof.samples[-1].speed == pytest.approx(0.0, abs=1e-3)


def test_plan_b_route_geometry_clearances_and_nonstop_slalom() -> None:
    """Verify full Plan B route clears all 38x89 mm wood frames, stays < 38 s, and never stop-and-goes."""
    plan = build_plan_b_route()
    obs_map = FieldObstacleMap()

    assert plan.total_duration_s <= 38.0, f"Planned time too high: {plan.total_duration_s:.2f}s"
    assert plan.theoretical_min_total_s < plan.total_duration_s
    assert plan.min_wood_clearance_m >= 0.040, (
        f"Tight wood clearance: {plan.min_wood_clearance_m * 1000:.1f} mm"
    )
    assert plan.slalom_min_pass_through_speed_mps >= 0.70, (
        f"Slalom pass-through speed too slow: {plan.slalom_min_pass_through_speed_mps:.2f} m/s"
    )

    for leg in plan.legs:
        assert leg.profile.max_speed_mps <= HARD_MAX_SPEED_MPS + 1e-6
        assert leg.profile.max_accel_mps2 <= HARD_MAX_ACCEL_MPS2 + 1e-3
        assert leg.profile.max_omega_rps <= HARD_MAX_OMEGA_RPS + 1e-6
        assert leg.min_wood_clearance_m >= 0.040
        # Verify tall circular obstacles (dice & red weed bottles) are cleared everywhere
        for sp in leg.profile.samples[::5]:
            clr_obs, obs_name = obs_map.min_circle_obstacle_clearance(sp.x, sp.y)
            assert clr_obs > 0.020, (
                f"Leg {leg.spec.name} too close to {obs_name}: {clr_obs * 1000:.1f} mm"
            )


def test_closed_loop_sensor_iekf_curve_tracking_and_report(tmp_path: Path) -> None:
    """Full 35 s closed-loop kinematic simulation using ONLY PR #40 IEKF + CurveTracker."""
    params = V2CurveDriveParams()
    plan = build_plan_b_route(
        cruise_limits=params.cruise_limits,
        sakura_limits=params.sakura_limits,
        startup_settle_s=params.startup_settle_s,
    )
    tracker = CurveTracker(params.tracker_config)
    sensor_sim = SensorSuiteSimulator(SensorNoiseConfig(seed=42))
    sensor_loc = SensorFusionLocalization(
        RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.0, config=EkfLocalizerConfig()
    )
    dyn_obs = [
        CircleObstacle2D(RED_DICE_SQUARE.center[0], RED_DICE_SQUARE.center[1], 0.085),
        *[CircleObstacle2D(RED_WEED_ZONE_CENTER_X, wy, 0.041) for wy in RED_WEED_BOTTLE_Y],
    ]

    # Simulated 2D holonomic plant with realistic first-order chassis lag (tau = 45 ms)
    dt = 0.02
    tau = 0.045
    gx, gy, gyaw = RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.0
    vx_true, vy_true, wz_true = 0.0, 0.0, 0.0

    samples: list[TelemetrySample] = []
    est_poses: list[tuple[float, float, float]] = []
    gt_poses: list[tuple[float, float, float]] = []

    t = 0.0
    step = 0
    while t <= plan.total_duration_s + 0.05:
        odom_imu = sensor_sim.sample_odom_and_imu(t, gx, gy, gyaw)
        if odom_imu is not None:
            sensor_loc.ingest_odom_and_imu(odom_imu[0], odom_imu[1])
        if step % 4 == 0:
            scans = sensor_sim.sample_lidar_scans(t, gx, gy, gyaw, dynamic_obstacles=dyn_obs)
            sensor_loc.ingest_lidar_scans(scans)

        est = sensor_loc.get_robot_pose()
        assert est is not None

        cmd, leg_name, stage, is_stop, done = sample_route_command(t, est, plan, tracker, dt)
        samples.append(
            TelemetrySample(
                sim_time=t,
                leg_name=leg_name,
                stage=stage,
                is_stop_phase=is_stop,
                gt_x=gx,
                gt_y=gy,
                gt_yaw=gyaw,
                est_x=est.x,
                est_y=est.y,
                est_yaw=est.yaw,
                cmd_vx_w=cmd.vx_world_mps,
                cmd_vy_w=cmd.vy_world_mps,
                cmd_wz=cmd.wz_rps,
                cmd_speed=cmd.speed_mps,
                cmd_accel=cmd.accel_mps2,
                cross_track_err_m=cmd.cross_track_error_m,
            )
        )
        est_poses.append((est.x, est.y, est.yaw))
        gt_poses.append((gx, gy, gyaw))

        if done:
            break

        # Body command -> true world velocity with chassis lag
        c, s = math.cos(gyaw), math.sin(gyaw)
        vx_tgt = c * cmd.vx_body_mps - s * cmd.vy_body_mps
        vy_tgt = s * cmd.vx_body_mps + c * cmd.vy_body_mps
        alpha = dt / (tau + dt)
        vx_true += alpha * (vx_tgt - vx_true)
        vy_true += alpha * (vy_tgt - vy_true)
        wz_true += alpha * (cmd.wz_rps - wz_true)
        gx += vx_true * dt
        gy += vy_true * dt
        gyaw = wrap_angle(gyaw + wz_true * dt)
        t += dt
        step += 1

    loc_metrics = compute_localization_metrics(
        est_poses, gt_poses, lidar_update_count=sensor_loc.lidar_update_count
    )
    report = evaluate_v2_curve_telemetry(
        samples, plan, params, localization_metrics=loc_metrics
    )
    assert report.passed, f"Closed-loop v2 Step 1 failed: {report.failure_reasons}"
    assert report.total_duration_s <= 38.0
    assert report.max_cmd_speed_mps <= HARD_MAX_SPEED_MPS
    assert report.max_cmd_accel_mps2 <= HARD_MAX_ACCEL_MPS2
    assert report.max_cmd_omega_rps <= HARD_MAX_OMEGA_RPS
    assert report.wood_contact_violations == 0
    assert report.referee_violation_count == 0
    assert report.slalom_min_pass_speed_mps >= 0.50
    assert report.sakura_transport.max_lat_accel_g < 0.30
    assert loc_metrics.pos_rmse_mm <= 15.0
    assert loc_metrics.yaw_rmse_deg <= 1.5

    # Regression check: Common Zone 1..6 placement hops must glide monotonically
    # into each slot with <= 20 mm overshoot and no reverse-back oscillation.
    leg_by_name = {lg.spec.name: lg for lg in plan.legs}
    for lname, lg in leg_by_name.items():
        if not lname.startswith("leg4_cz") or "north_goal" in lname:
            continue
        end_pt = lg.curve.samples[-1]
        leg_samples = [s for s in samples if s.leg_name == lname]
        assert leg_samples
        max_overshoot_m = max(
            (s.gt_x - end_pt.x) * end_pt.tx + (s.gt_y - end_pt.y) * end_pt.ty
            for s in leg_samples
        )
        min_cmd_along = min(
            s.cmd_vx_w * end_pt.tx + s.cmd_vy_w * end_pt.ty
            for s in leg_samples
        )
        assert max_overshoot_m <= 0.020, (
            f"{lname} overshot target by {max_overshoot_m * 1000:.1f} mm (> 20 mm)"
        )
        assert min_cmd_along >= -0.08, (
            f"{lname} reversed back at {min_cmd_along:.3f} m/s (< -0.08 m/s)"
        )

    # Verify JSON and Markdown report outputs
    json_path, md_path = write_v2_curve_reports(report, tmp_path)
    assert json_path.is_file() and md_path.is_file()
    data = json.loads(json_path.read_text(encoding="utf-8"))
    assert data["passed"] is True
    assert "sakura_transport" in data
    md_text = render_v2_curve_report_markdown(report)
    assert "Sakura Transport Section Audit" in md_text
    assert "PASS" in md_text


def test_stowed_mechanism_sdf_lock_and_world_generation() -> None:
    """Verify all 3 upper mechanisms are rigidly locked `fixed` and world includes all objects."""
    joint_xml = "\n".join(
        [
            '<joint name="herbicide_swing_joint" type="revolute"/>',
            '<joint name="herbicide_clamp_left_joint" type="revolute"/>',
            '<joint name="dice_lift_joint" type="prismatic"/>',
            '<joint name="dice_wrist_roll_joint" type="revolute"/>',
            '<joint name="sakura_lift_left_joint" type="prismatic"/>',
            '<joint name="sakura_slide_right_joint" type="prismatic"/>',
            '<joint name="wheel_fl_joint" type="continuous"/>',
        ]
    )
    dummy = f'<sdf version="1.7"><model name="harurobo_cad"><link name="base_link"/>{joint_xml}</model></sdf>'
    locked = lock_all_mechanisms_stowed_sdf(dummy)
    model = ET.fromstring(locked)
    joints = {j.get("name"): j for j in model.findall("joint")}
    for jn, j_el in joints.items():
        if any(jn.startswith(p) for p in STOWED_MECHANISM_JOINT_PREFIXES):
            assert j_el.get("type") == "fixed"
    assert joints["wheel_fl_joint"].get("type") == "continuous"
    assert model.findall("plugin") == []

    world_xml = generate_v2_world_sdf(locked, V2CurveDriveParams())
    root = ET.fromstring(world_xml)
    model_names = {m.get("name") for m in root.findall("world/model")}
    assert {"field", "harurobo_cad", "red_dice", "red_weed_01", "red_sakura_01", "red_herbicide_01"} <= model_names


@pytest.mark.gazebo
def test_v2_step1_curve_drive_gazebo_full_route() -> None:
    """Headless Gazebo Fortress integration test: v2 Step 1 Plan B nonstop continuous-curve drive."""
    if shutil.which("ign") is None:
        pytest.skip("Gazebo Fortress (`ign`) is not installed in this environment")

    eval_dir_env = os.environ.get("HARUROBO_EVAL_DIR")
    out_dir = Path(eval_dir_env) if eval_dir_env else None
    report = run_v2_curve_drive(
        V2CurveDriveParams(),
        gui=False,
        hold_gui=False,
        real_time_factor=1.0,
        output_dir=out_dir,
    )
    assert report.passed, (
        f"v2 Step 1 Gazebo curve drive failed: {report.failure_reasons}\n"
        f"{render_v2_curve_report_markdown(report)}"
    )
