"""Unit tests for sensor-based localization (measuring wheels + IMU + dual 2D LiDAR EKF).

Verifies:
1. Strict ground-truth isolation in `sim/localization/ekf_localizer.py`.
2. Official wood-frame 2D wall-segment extraction and raycasting at z=70 mm.
3. Full 115 s match-trajectory EKF+LiDAR convergence under realistic encoder quantization,
   wheel scale bias, micro-slip, IMU gyro drift, 8 mm LiDAR noise, and dynamic obstacles
   (asserting position RMSE <= 15 mm and yaw RMSE <= 1.5 deg).
"""

from __future__ import annotations

import ast
import math
from pathlib import Path

import pytest

from sim.controllers.full_match import (
    BLUE_WEED_ZONE_CENTER_X,
    HERBICIDE_PICKUP_XY_M,
    FullMatchParams,
    build_full_match_plan,
    build_sakura_pickup_placements,
    sample_full_match_setpoint,
)
from sim.localization import (
    CircleObstacle2D,
    EkfLidarLocalizer,
    EkfLocalizerConfig,
    SensorFusionLocalization,
    SensorNoiseConfig,
    SensorSuiteSimulator,
    build_field_wall_segments,
    compute_localization_metrics,
    raycast_2d,
)
from sim.worlds.field_map import COURT_INNER_MAX_M, COURT_INNER_MIN_M, RED_DICE_SQUARE, RED_SPAWN_XY
from sim.worlds.objects_spec import RED_WEED_BOTTLE_Y, RED_WEED_ZONE_CENTER_X


def test_strict_ground_truth_isolation_in_ekf_module() -> None:
    """Ensure the robot-side localizer never imports or references ground-truth types."""
    ekf_path = Path(__file__).resolve().parents[1] / "sim" / "localization" / "ekf_localizer.py"
    source = ekf_path.read_text(encoding="utf-8")
    tree = ast.parse(source)

    forbidden_identifiers = {
        "ObjectPose",
        "GroundTruthLocalization",
        "dynamic_pose",
        "PoseVStreamParser",
    }
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.module:
            assert "objects_runner" not in node.module
            for alias in node.names:
                assert alias.name not in forbidden_identifiers
        elif isinstance(node, ast.Name):
            assert node.id not in forbidden_identifiers

    # SensorFusionLocalization must not expose any ground-truth update method
    loc = SensorFusionLocalization(RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.0)
    assert not hasattr(loc, "update_from_object_pose")
    assert loc.get_robot_pose() is None


def test_field_wall_segments_and_raycast_accuracy() -> None:
    segs = build_field_wall_segments(laser_z_m=0.070)
    assert len(segs) >= 40  # Outer 4 + center + common ladder + slalom + weed dividers

    # Raycast from Red Start Zone center (0.388, 0.388) toward West (-X) hits wall_west at x=0.038
    r_west = raycast_2d(0.388, 0.388, -1.0, 0.0, segs)
    assert r_west == pytest.approx(0.388 - COURT_INNER_MIN_M, abs=1e-4)

    # Raycast toward South (-Y) hits wall_south at y=0.038
    r_south = raycast_2d(0.388, 0.388, 0.0, -1.0, segs)
    assert r_south == pytest.approx(0.388 - COURT_INNER_MIN_M, abs=1e-4)

    # Raycast above wood-frame height (89 mm) sees no walls
    assert len(build_field_wall_segments(laser_z_m=0.120)) == 0

    # Dynamic bottle obstacle in front of wall intercepts ray cleanly
    obs = [CircleObstacle2D(0.200, 0.388, 0.0335)]
    r_obs = raycast_2d(0.388, 0.388, -1.0, 0.0, segs, obstacles=obs)
    assert r_obs == pytest.approx(0.388 - 0.200 - 0.0335, abs=1e-4)


def test_sensor_fusion_beats_dead_reckoning_on_full_match_trajectory() -> None:
    """Verify EKF + Single 2D LiDAR achieves <= 15 mm pos RMSE and <= 1.5 deg yaw RMSE
    across the complete Phase B match trajectory (including herbicide pickup & throw)."""
    params = FullMatchParams(localization_mode="sensor")
    plan = build_full_match_plan(params)

    noise_cfg = SensorNoiseConfig(seed=42)
    sim_dr = SensorSuiteSimulator(noise_cfg)
    sim_ekf = SensorSuiteSimulator(noise_cfg)

    dr_only = EkfLidarLocalizer(RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.0, config=EkfLocalizerConfig())
    fusion = SensorFusionLocalization(RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.0, config=EkfLocalizerConfig())

    # Include dynamic obstacles (dice + 6 sakura + 1 herbicide + 6 red/blue weed bottles)
    dyn_obs = [
        CircleObstacle2D(RED_DICE_SQUARE.center[0], RED_DICE_SQUARE.center[1], 0.085),
        *[CircleObstacle2D(bx, by, 0.0335) for _n, bx, by in build_sakura_pickup_placements()],
        CircleObstacle2D(HERBICIDE_PICKUP_XY_M[0], HERBICIDE_PICKUP_XY_M[1], 0.0335),
        *[CircleObstacle2D(RED_WEED_ZONE_CENTER_X, wy, 0.041) for wy in RED_WEED_BOTTLE_Y],
        *[CircleObstacle2D(BLUE_WEED_ZONE_CENTER_X, wy, 0.041) for wy in RED_WEED_BOTTLE_Y],
    ]

    dt = 0.02  # 50 Hz odometry + IMU
    lidar_stride = 4  # 12.5 Hz single 2D LiDAR updates
    dr_poses: list[tuple[float, float, float]] = []
    ekf_poses: list[tuple[float, float, float]] = []
    gt_poses: list[tuple[float, float, float]] = []
    checkpoint_errs: dict[str, tuple[float, float]] = {}

    step = 0
    t = 0.0
    while t <= plan.total_duration_s:
        sp = sample_full_match_setpoint(t, plan, params)
        gx, gy, gyaw = sp.robot_ref_x_m, sp.robot_ref_y_m, sp.robot_ref_yaw_rad

        r_dr = sim_dr.sample_odom_and_imu(t, gx, gy, gyaw)
        r_ekf = sim_ekf.sample_odom_and_imu(t, gx, gy, gyaw)
        if r_dr is not None and r_ekf is not None:
            dr_only.predict(r_dr[0], r_dr[1])
            fusion.ingest_odom_and_imu(r_ekf[0], r_ekf[1])

            if step % lidar_stride == 0:
                scans = sim_ekf.sample_lidar_scans(t, gx, gy, gyaw, dynamic_obstacles=dyn_obs)
                assert len(scans) == 1 and scans[0].sensor_name == "lidar_front"
                fusion.ingest_lidar_scans(scans)

            est = fusion.get_robot_pose()
            assert est is not None
            dr_poses.append((dr_only.x, dr_only.y, dr_only.yaw))
            ekf_poses.append((est.x, est.y, est.yaw))
            gt_poses.append((gx, gy, gyaw))

            if sp.phase in ("pickup_herbicide", "throw_herbicide") and sp.phase not in checkpoint_errs:
                pos_err_mm = math.hypot(est.x - gx, est.y - gy) * 1000.0
                dyaw = abs(math.degrees(math.atan2(math.sin(est.yaw - gyaw), math.cos(est.yaw - gyaw))))
                checkpoint_errs[sp.phase] = (pos_err_mm, dyaw)

        t += dt
        step += 1

    dr_metrics = compute_localization_metrics(dr_poses, gt_poses)
    ekf_metrics = compute_localization_metrics(
        ekf_poses, gt_poses, lidar_update_count=fusion.lidar_update_count
    )

    # Dead-reckoning alone drifts significantly (> 50 mm or > 5 deg) due to gyro + wheel bias
    assert dr_metrics.pos_max_mm > 50.0 or dr_metrics.yaw_max_deg > 5.0

    # EKF + Single 2D LiDAR keeps error tightly bounded across the entire Phase B match
    assert ekf_metrics.lidar_update_count > 500
    assert ekf_metrics.pos_rmse_mm <= 15.0, f"Position RMSE too high: {ekf_metrics}"
    assert ekf_metrics.yaw_rmse_deg <= 1.5, f"Yaw RMSE too high: {ekf_metrics}"
    assert ekf_metrics.pos_max_mm <= 35.0, f"Position max error too high: {ekf_metrics}"
    assert ekf_metrics.yaw_max_deg <= 3.0, f"Yaw max error too high: {ekf_metrics}"
    assert set(checkpoint_errs.keys()) == {"pickup_herbicide", "throw_herbicide"}
    for ck_name, (p_mm, y_deg) in checkpoint_errs.items():
        assert p_mm <= 12.0, f"{ck_name} pos error too high: {p_mm:.2f} mm"
        assert y_deg <= 1.0, f"{ck_name} yaw error too high: {y_deg:.3f} deg"
