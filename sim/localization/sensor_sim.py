"""Physical sensor suite simulator (plant/simulator side ONLY).

Generates realistic noisy sensor readings from the simulated physical world:
- Independent orthogonal measuring wheels (Ø38 mm, 1024 PPR quantization, scale bias,
  micro-slip Gaussian noise, axis orthogonality skew)
- 6-DoF IMU yaw gyro (constant bias + Gaussian rate noise, or passthrough from Gazebo IMU)
- Dual 2D LiDARs (+X front & -X rear at z=70 mm, ±75 deg FOV, 151 rays each,
  8 mm range Gaussian noise, 1% dropout, hitting wood frames + dynamic bottles/dice)

STRICT ISOLATION: This module lives on the plant/simulator side and emits ONLY
local sensor-frame measurements (`WheelEncoderReading`, `ImuReading`, `LidarScan2D`).
World coordinates are NEVER exposed in any reading dataclass.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Sequence

from cad import spec as cad_spec
from sim.localization.field_segments import (
    CircleObstacle2D,
    WallSegment2D,
    build_field_wall_segments,
    raycast_2d,
)


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


@dataclass(frozen=True)
class WheelEncoderReading:
    """Incremental orthogonal measuring-wheel encoder reading in robot body frame."""

    sim_time: float
    dt: float
    ticks_x: int
    ticks_y: int
    dx_body_m: float
    dy_body_m: float


@dataclass(frozen=True)
class ImuReading:
    """IMU yaw-rate measurement in robot body frame (rad/s)."""

    sim_time: float
    dt: float
    wz_rps: float


@dataclass(frozen=True)
class LidarScan2D:
    """2D LiDAR scan ranges in sensor local frame (analogous to sensor_msgs/LaserScan)."""

    sim_time: float
    sensor_name: str
    mount_x_m: float
    mount_y_m: float
    mount_yaw_rad: float
    angle_min_rad: float
    angle_increment_rad: float
    min_range_m: float
    max_range_m: float
    ranges_m: tuple[float, ...]


@dataclass(frozen=True)
class SensorNoiseConfig:
    """Realistic hardware calibration/noise parameters for localization sensors."""

    # Measuring wheels (Ø38 mm, 1024 PPR -> ~0.1166 mm/tick)
    wheel_diameter_m: float = cad_spec.ODOM_WHEEL_DIAMETER_MM * 1e-3
    encoder_ppr: int = 1024
    wheel_scale_bias_x: float = 0.004  # +0.4% calibration scale error
    wheel_scale_bias_y: float = -0.003  # -0.3% calibration scale error
    wheel_slip_std_ratio: float = 0.003  # 0.3% micro-slip noise per meter
    wheel_skew_rad: float = math.radians(0.20)  # 0.2 deg mounting non-orthogonality

    # IMU gyro
    gyro_bias_rps: float = 0.0035  # ~0.20 deg/s constant bias (~23 deg over 115 s uncorrected!)
    gyro_noise_std_rps: float = 0.005  # ~0.29 deg/s white noise

    # Dual 2D LiDARs (front +X and rear -X at z=70 mm)
    lidar_fov_half_deg: float = cad_spec.LIDAR_FOV_HALF_DEG
    lidar_num_rays: int = cad_spec.LIDAR_NUM_RAYS
    lidar_min_range_m: float = cad_spec.LIDAR_MIN_RANGE_M
    lidar_max_range_m: float = cad_spec.LIDAR_MAX_RANGE_M
    lidar_range_noise_std_m: float = 0.008  # 8 mm 1-sigma ToF noise
    lidar_dropout_prob: float = 0.01  # 1% missed return probability

    seed: int = 202701

    @property
    def meters_per_tick(self) -> float:
        return (math.pi * self.wheel_diameter_m) / float(self.encoder_ppr)


class SensorSuiteSimulator:
    """Plant-side simulator turning physical world state into noisy local sensor packets."""

    def __init__(
        self,
        config: SensorNoiseConfig | None = None,
        *,
        wall_segments: Sequence[WallSegment2D] | None = None,
    ) -> None:
        self.config = config or SensorNoiseConfig()
        self._rng = random.Random(self.config.seed)
        self._segments = (
            tuple(wall_segments)
            if wall_segments is not None
            else build_field_wall_segments(laser_z_m=cad_spec.LIDAR_LASER_PLANE_Z_MM * 1e-3)
        )
        self._prev_state: tuple[float, float, float, float] | None = None
        self._frac_ticks_x: float = 0.0
        self._frac_ticks_y: float = 0.0

        # Precompute mount poses from CAD spec (meters)
        self._lidar_mounts: tuple[tuple[str, float, float, float], ...] = (
            (
                "lidar_front",
                cad_spec.LIDAR_FRONT_POS_MM[0] * 1e-3,
                cad_spec.LIDAR_FRONT_POS_MM[1] * 1e-3,
                0.0,
            ),
            (
                "lidar_rear",
                cad_spec.LIDAR_REAR_POS_MM[0] * 1e-3,
                cad_spec.LIDAR_REAR_POS_MM[1] * 1e-3,
                math.pi,
            ),
        )

    def sample_odom_and_imu(
        self,
        sim_time: float,
        true_x: float,
        true_y: float,
        true_yaw: float,
        *,
        gazebo_imu_wz_rps: float | None = None,
    ) -> tuple[WheelEncoderReading, ImuReading] | None:
        """Produce incremental measuring-wheel ticks and IMU gyro rate from physics motion."""
        if self._prev_state is None:
            self._prev_state = (sim_time, true_x, true_y, true_yaw)
            return None

        prev_t, prev_x, prev_y, prev_yaw = self._prev_state
        dt = sim_time - prev_t
        if dt <= 1e-5:
            return None
        self._prev_state = (sim_time, true_x, true_y, true_yaw)

        cfg = self.config
        dx_w = true_x - prev_x
        dy_w = true_y - prev_y
        dyaw = _wrap_angle(true_yaw - prev_yaw)

        # Rotate world displacement into midpoint robot body frame
        yaw_mid = prev_yaw + 0.5 * dyaw
        cm, sm = math.cos(yaw_mid), math.sin(yaw_mid)
        dx_true_b = cm * dx_w + sm * dy_w
        dy_true_b = -sm * dx_w + cm * dy_w

        # Apply realistic scale bias, axis skew, and micro-slip noise
        dist = math.hypot(dx_true_b, dy_true_b)
        slip_x = self._rng.gauss(0.0, cfg.wheel_slip_std_ratio * dist + 1e-5)
        slip_y = self._rng.gauss(0.0, cfg.wheel_slip_std_ratio * dist + 1e-5)

        raw_dx = (1.0 + cfg.wheel_scale_bias_x) * dx_true_b + math.sin(cfg.wheel_skew_rad) * dy_true_b + slip_x
        raw_dy = (1.0 + cfg.wheel_scale_bias_y) * dy_true_b + slip_y

        # Encoder tick quantization (preserving sub-tick remainder like a real quadrature encoder)
        mpt = cfg.meters_per_tick
        self._frac_ticks_x += raw_dx / mpt
        self._frac_ticks_y += raw_dy / mpt
        ticks_x = int(math.trunc(self._frac_ticks_x))
        ticks_y = int(math.trunc(self._frac_ticks_y))
        self._frac_ticks_x -= ticks_x
        self._frac_ticks_y -= ticks_y

        wheel = WheelEncoderReading(
            sim_time=sim_time,
            dt=dt,
            ticks_x=ticks_x,
            ticks_y=ticks_y,
            dx_body_m=ticks_x * mpt,
            dy_body_m=ticks_y * mpt,
        )

        if gazebo_imu_wz_rps is not None:
            wz_meas = gazebo_imu_wz_rps + cfg.gyro_bias_rps
        else:
            wz_meas = (dyaw / dt) + cfg.gyro_bias_rps + self._rng.gauss(0.0, cfg.gyro_noise_std_rps)

        imu = ImuReading(sim_time=sim_time, dt=dt, wz_rps=wz_meas)
        return (wheel, imu)

    def sample_lidar_scans(
        self,
        sim_time: float,
        true_x: float,
        true_y: float,
        true_yaw: float,
        *,
        dynamic_obstacles: Sequence[CircleObstacle2D] = (),
    ) -> tuple[LidarScan2D, ...]:
        """Simulate front (+X) and rear (-X) 2D LiDAR scans at laser plane z = 70 mm."""
        cfg = self.config
        n_rays = cfg.lidar_num_rays
        fov_half_rad = math.radians(cfg.lidar_fov_half_deg)
        angle_min = -fov_half_rad
        angle_inc = (2.0 * fov_half_rad) / max(1, n_rays - 1)

        cy, sy = math.cos(true_yaw), math.sin(true_yaw)
        scans: list[LidarScan2D] = []

        for name, mx, my, myaw in self._lidar_mounts:
            ox = true_x + mx * cy - my * sy
            oy = true_y + mx * sy + my * cy
            base_yaw = true_yaw + myaw
            ranges: list[float] = []

            for i in range(n_rays):
                if self._rng.random() < cfg.lidar_dropout_prob:
                    ranges.append(math.inf)
                    continue
                ang = base_yaw + angle_min + i * angle_inc
                r = raycast_2d(
                    ox,
                    oy,
                    math.cos(ang),
                    math.sin(ang),
                    self._segments,
                    obstacles=dynamic_obstacles,
                    min_range_m=cfg.lidar_min_range_m,
                    max_range_m=cfg.lidar_max_range_m,
                )
                if math.isfinite(r):
                    r_noisy = r + self._rng.gauss(0.0, cfg.lidar_range_noise_std_m)
                    if cfg.lidar_min_range_m <= r_noisy <= cfg.lidar_max_range_m:
                        ranges.append(r_noisy)
                    else:
                        ranges.append(math.inf)
                else:
                    ranges.append(math.inf)

            scans.append(
                LidarScan2D(
                    sim_time=sim_time,
                    sensor_name=name,
                    mount_x_m=mx,
                    mount_y_m=my,
                    mount_yaw_rad=myaw,
                    angle_min_rad=angle_min,
                    angle_increment_rad=angle_inc,
                    min_range_m=cfg.lidar_min_range_m,
                    max_range_m=cfg.lidar_max_range_m,
                    ranges_m=tuple(ranges),
                )
            )

        return tuple(scans)
