"""Sensor-fusion EKF + 2D LiDAR wood-frame scan-to-map localizer (NO ground truth).

Fuses high-rate orthogonal measuring-wheel odometry + IMU yaw rate with dual 2D LiDAR
point-to-segment scan matching against the known static official wood-frame map.

STRICT GROUND-TRUTH ISOLATION:
This module NEVER imports or accepts Gazebo `ObjectPose` or any ground-truth state.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import threading
from typing import Sequence

from sim.localization.field_segments import (
    WallSegment2D,
    build_field_wall_segments,
    nearest_wall_match,
)
from sim.localization.sensor_sim import ImuReading, LidarScan2D, WheelEncoderReading


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _invert_3x3(m: list[list[float]]) -> list[list[float]] | None:
    """Analytical 3x3 symmetric/general matrix inverse, or None if singular."""
    a, b, c = m[0]
    d, e, f = m[1]
    g, h, i = m[2]
    det = (
        a * (e * i - f * h)
        - b * (d * i - f * g)
        + c * (d * h - e * g)
    )
    if abs(det) < 1e-24:
        return None
    inv_det = 1.0 / det
    return [
        [(e * i - f * h) * inv_det, (c * h - b * i) * inv_det, (b * f - c * e) * inv_det],
        [(f * g - d * i) * inv_det, (a * i - c * g) * inv_det, (c * d - a * f) * inv_det],
        [(d * h - e * g) * inv_det, (b * g - a * h) * inv_det, (a * e - b * d) * inv_det],
    ]


def _mat3_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [
            a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c]
            for c in range(3)
        ]
        for r in range(3)
    ]


def _mat3_transpose(a: list[list[float]]) -> list[list[float]]:
    return [[a[c][r] for c in range(3)] for r in range(3)]


@dataclass(frozen=True)
class EstimatedPose2D:
    """2D robot pose estimated exclusively from onboard sensors."""

    sim_time: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class EkfLocalizerConfig:
    """Tuning parameters for EKF dead-reckoning + 2D LiDAR scan-to-map correction."""

    init_pos_std_m: float = 0.015
    init_yaw_std_rad: float = math.radians(1.0)

    # Dead-reckoning process noise
    odom_pos_noise_per_m: float = 0.030  # 3% std per meter traveled
    odom_pos_noise_floor_m: float = 0.0005
    gyro_noise_std_rps: float = 0.025  # Covers bias + white noise

    # 2D LiDAR scan-to-map Iterated EKF (Gauss-Newton MAP) settings
    lidar_meas_std_m: float = 0.020  # Effective per-ray std (inflated slightly for correlated rays)
    lidar_gate_m: float = 0.14  # Reject dynamic bottles/dice > 140 mm from any static wall
    lidar_huber_delta_m: float = 0.030  # Huber robust threshold
    lidar_ray_stride: int = 2  # Subsample every 2nd ray for fast, uncorrelated updates
    lidar_min_inliers: int = 12
    lidar_iekf_iters: int = 3
    max_step_xy_m: float = 0.08
    max_step_yaw_rad: float = math.radians(6.0)


class EkfLidarLocalizer:
    """Iterated EKF fusing measuring-wheel odometry, IMU gyro, and dual 2D LiDAR scans."""

    def __init__(
        self,
        init_x: float,
        init_y: float,
        init_yaw: float,
        *,
        config: EkfLocalizerConfig | None = None,
        wall_segments: Sequence[WallSegment2D] | None = None,
    ) -> None:
        self.config = config or EkfLocalizerConfig()
        self._segments = (
            tuple(wall_segments)
            if wall_segments is not None
            else build_field_wall_segments()
        )
        self.x: float = init_x
        self.y: float = init_y
        self.yaw: float = _wrap_angle(init_yaw)
        self.sim_time: float = 0.0
        self.lidar_update_count: int = 0
        self.last_inlier_count: int = 0

        p_xy = self.config.init_pos_std_m ** 2
        p_th = self.config.init_yaw_std_rad ** 2
        self.P: list[list[float]] = [
            [p_xy, 0.0, 0.0],
            [0.0, p_xy, 0.0],
            [0.0, 0.0, p_th],
        ]

    @property
    def pose(self) -> EstimatedPose2D:
        return EstimatedPose2D(self.sim_time, self.x, self.y, self.yaw)

    def predict(self, wheel: WheelEncoderReading, imu: ImuReading) -> EstimatedPose2D:
        """High-rate dead-reckoning prediction from measuring wheels + IMU gyro."""
        cfg = self.config
        dt = max(1e-5, imu.dt)
        dtheta = imu.wz_rps * dt
        yaw_mid = self.yaw + 0.5 * dtheta
        cm, sm = math.cos(yaw_mid), math.sin(yaw_mid)

        dx_b = wheel.dx_body_m
        dy_b = wheel.dy_body_m
        dx_w = cm * dx_b - sm * dy_b
        dy_w = sm * dx_b + cm * dy_b

        self.x += dx_w
        self.y += dy_w
        self.yaw = _wrap_angle(self.yaw + dtheta)
        self.sim_time = max(self.sim_time, wheel.sim_time, imu.sim_time)

        # Jacobian F = d(x_new) / d(x_old)
        F = [
            [1.0, 0.0, -dy_w],
            [0.0, 1.0, dx_w],
            [0.0, 0.0, 1.0],
        ]
        dist = math.hypot(dx_b, dy_b)
        q_xy = (cfg.odom_pos_noise_per_m * dist + cfg.odom_pos_noise_floor_m) ** 2
        q_th = (cfg.gyro_noise_std_rps * dt) ** 2 + (0.002 * dist) ** 2

        FP = _mat3_mul(F, self.P)
        P_new = _mat3_mul(FP, _mat3_transpose(F))
        P_new[0][0] += q_xy
        P_new[1][1] += q_xy
        P_new[2][2] += q_th
        # Enforce symmetry
        for r in range(3):
            for c in range(r + 1, 3):
                avg = 0.5 * (P_new[r][c] + P_new[c][r])
                P_new[r][c] = avg
                P_new[c][r] = avg
        self.P = P_new
        return self.pose

    def update_lidar(self, scans: Sequence[LidarScan2D]) -> EstimatedPose2D:
        """Iterated EKF (Gauss-Newton MAP) scan-to-map correction against static wood frames."""
        cfg = self.config
        if not scans:
            return self.pose

        # Convert scan ranges to robot-local 2D hit points
        local_pts: list[tuple[float, float]] = []
        stride = max(1, cfg.lidar_ray_stride)
        latest_t = self.sim_time
        for scan in scans:
            latest_t = max(latest_t, scan.sim_time)
            for idx in range(0, len(scan.ranges_m), stride):
                r = scan.ranges_m[idx]
                if not math.isfinite(r) or r < scan.min_range_m or r > scan.max_range_m:
                    continue
                ang = scan.mount_yaw_rad + scan.angle_min_rad + idx * scan.angle_increment_rad
                lx = scan.mount_x_m + r * math.cos(ang)
                ly = scan.mount_y_m + r * math.sin(ang)
                local_pts.append((lx, ly))

        if len(local_pts) < cfg.lidar_min_inliers:
            self.sim_time = latest_t
            return self.pose

        P_prior_inv = _invert_3x3(self.P)
        if P_prior_inv is None:
            self.sim_time = latest_t
            return self.pose

        x_prior, y_prior, yaw_prior = self.x, self.y, self.yaw
        est_x, est_y, est_yaw = x_prior, y_prior, yaw_prior
        inv_r = 1.0 / (cfg.lidar_meas_std_m ** 2)
        inliers = 0
        final_info: list[list[float]] | None = None

        for _ in range(cfg.lidar_iekf_iters):
            cy, sy = math.cos(est_yaw), math.sin(est_yaw)
            # Normal equations: (P_prior_inv + sum w_i H_i^T R^-1 H_i) delta = rhs
            A = [[P_prior_inv[r][c] for c in range(3)] for r in range(3)]
            dx_p = est_x - x_prior
            dy_p = est_y - y_prior
            dyaw_p = _wrap_angle(est_yaw - yaw_prior)
            b = [
                -(P_prior_inv[0][0] * dx_p + P_prior_inv[0][1] * dy_p + P_prior_inv[0][2] * dyaw_p),
                -(P_prior_inv[1][0] * dx_p + P_prior_inv[1][1] * dy_p + P_prior_inv[1][2] * dyaw_p),
                -(P_prior_inv[2][0] * dx_p + P_prior_inv[2][1] * dy_p + P_prior_inv[2][2] * dyaw_p),
            ]
            inliers = 0

            for lx, ly in local_pts:
                wx = est_x + lx * cy - ly * sy
                wy = est_y + lx * sy + ly * cy
                match = nearest_wall_match(wx, wy, self._segments, max_dist_m=cfg.lidar_gate_m)
                if match is None:
                    continue
                err, nx, ny, abs_d = match
                inliers += 1

                # Huber robust weight
                w_rob = 1.0 if abs_d <= cfg.lidar_huber_delta_m else (cfg.lidar_huber_delta_m / abs_d)
                wt = w_rob * inv_r

                # Measurement Jacobian H = [nx, ny, d(err)/d(yaw)]
                dwx_dyaw = -lx * sy - ly * cy
                dwy_dyaw = lx * cy - ly * sy
                h0 = nx
                h1 = ny
                h2 = nx * dwx_dyaw + ny * dwy_dyaw
                h = (h0, h1, h2)

                for r_idx in range(3):
                    b[r_idx] -= wt * h[r_idx] * err
                    for c_idx in range(3):
                        A[r_idx][c_idx] += wt * h[r_idx] * h[c_idx]

            if inliers < cfg.lidar_min_inliers:
                break

            A_inv = _invert_3x3(A)
            if A_inv is None:
                break

            step_x = A_inv[0][0] * b[0] + A_inv[0][1] * b[1] + A_inv[0][2] * b[2]
            step_y = A_inv[1][0] * b[0] + A_inv[1][1] * b[1] + A_inv[1][2] * b[2]
            step_yaw = A_inv[2][0] * b[0] + A_inv[2][1] * b[1] + A_inv[2][2] * b[2]

            # Clamp step for numerical safety
            step_x = max(-cfg.max_step_xy_m, min(cfg.max_step_xy_m, step_x))
            step_y = max(-cfg.max_step_xy_m, min(cfg.max_step_xy_m, step_y))
            step_yaw = max(-cfg.max_step_yaw_rad, min(cfg.max_step_yaw_rad, step_yaw))

            est_x += step_x
            est_y += step_y
            est_yaw = _wrap_angle(est_yaw + step_yaw)
            final_info = A_inv

            if abs(step_x) < 1e-4 and abs(step_y) < 1e-4 and abs(step_yaw) < 1e-4:
                break

        if inliers >= cfg.lidar_min_inliers and final_info is not None:
            self.x = est_x
            self.y = est_y
            self.yaw = est_yaw
            # Floor covariance slightly to keep filter responsive
            for r_idx in range(3):
                for c_idx in range(r_idx + 1, 3):
                    avg = 0.5 * (final_info[r_idx][c_idx] + final_info[c_idx][r_idx])
                    final_info[r_idx][c_idx] = avg
                    final_info[c_idx][r_idx] = avg
            final_info[0][0] = max(final_info[0][0], 4e-6)
            final_info[1][1] = max(final_info[1][1], 4e-6)
            final_info[2][2] = max(final_info[2][2], 9e-6)
            self.P = final_info
            self.lidar_update_count += 1
            self.last_inlier_count = inliers

        self.sim_time = latest_t
        return self.pose


class SensorFusionLocalization:
    """Thread-safe `LocalizationSource` backed strictly by onboard sensors (no ground truth)."""

    def __init__(
        self,
        init_x: float,
        init_y: float,
        init_yaw: float,
        *,
        config: EkfLocalizerConfig | None = None,
        wall_segments: Sequence[WallSegment2D] | None = None,
    ) -> None:
        self._lock = threading.Lock()
        self._ekf = EkfLidarLocalizer(
            init_x,
            init_y,
            init_yaw,
            config=config,
            wall_segments=wall_segments,
        )
        self._initialized: bool = False

    def ingest_odom_and_imu(self, wheel: WheelEncoderReading, imu: ImuReading) -> EstimatedPose2D:
        with self._lock:
            self._initialized = True
            return self._ekf.predict(wheel, imu)

    def ingest_lidar_scans(self, scans: Sequence[LidarScan2D]) -> EstimatedPose2D:
        with self._lock:
            self._initialized = True
            return self._ekf.update_lidar(scans)

    def get_robot_pose(self) -> EstimatedPose2D | None:
        with self._lock:
            if not self._initialized:
                return None
            return self._ekf.pose

    @property
    def lidar_update_count(self) -> int:
        with self._lock:
            return self._ekf.lidar_update_count


@dataclass(frozen=True)
class LocalizationMetrics:
    """Quantitative estimation error metrics (evaluated against ground truth post-hoc)."""

    sample_count: int
    pos_mean_mm: float
    pos_rmse_mm: float
    pos_max_mm: float
    yaw_mean_deg: float
    yaw_rmse_deg: float
    yaw_max_deg: float
    lidar_update_count: int


def compute_localization_metrics(
    estimated_poses: Sequence[tuple[float, float, float]],
    ground_truth_poses: Sequence[tuple[float, float, float]],
    *,
    lidar_update_count: int = 0,
) -> LocalizationMetrics:
    """Compute position (mm) and yaw (deg) Mean / RMSE / Max estimation errors."""
    n = min(len(estimated_poses), len(ground_truth_poses))
    if n == 0:
        return LocalizationMetrics(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, lidar_update_count)

    pos_errs_mm: list[float] = []
    yaw_errs_deg: list[float] = []
    for i in range(n):
        ex, ey, eyaw = estimated_poses[i]
        gx, gy, gyaw = ground_truth_poses[i]
        pos_errs_mm.append(math.hypot(ex - gx, ey - gy) * 1000.0)
        yaw_errs_deg.append(abs(math.degrees(_wrap_angle(eyaw - gyaw))))

    pos_mean = sum(pos_errs_mm) / n
    pos_rmse = math.sqrt(sum(e * e for e in pos_errs_mm) / n)
    pos_max = max(pos_errs_mm)
    yaw_mean = sum(yaw_errs_deg) / n
    yaw_rmse = math.sqrt(sum(e * e for e in yaw_errs_deg) / n)
    yaw_max = max(yaw_errs_deg)

    return LocalizationMetrics(
        sample_count=n,
        pos_mean_mm=round(pos_mean, 2),
        pos_rmse_mm=round(pos_rmse, 2),
        pos_max_mm=round(pos_max, 2),
        yaw_mean_deg=round(yaw_mean, 3),
        yaw_rmse_deg=round(yaw_rmse, 3),
        yaw_max_deg=round(yaw_max, 3),
        lidar_update_count=lidar_update_count,
    )
