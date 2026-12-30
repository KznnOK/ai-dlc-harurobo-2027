"""Sensor-based localization package (measuring wheels + IMU + dual 2D LiDAR EKF)."""

from __future__ import annotations

from sim.localization.ekf_localizer import (
    EkfLidarLocalizer,
    EkfLocalizerConfig,
    EstimatedPose2D,
    LocalizationMetrics,
    SensorFusionLocalization,
    compute_localization_metrics,
)
from sim.localization.field_segments import (
    CircleObstacle2D,
    WallSegment2D,
    build_field_wall_segments,
    nearest_wall_match,
    raycast_2d,
)
from sim.localization.sensor_sim import (
    ImuReading,
    LidarScan2D,
    SensorNoiseConfig,
    SensorSuiteSimulator,
    WheelEncoderReading,
)

__all__ = [
    "CircleObstacle2D",
    "EkfLidarLocalizer",
    "EkfLocalizerConfig",
    "EstimatedPose2D",
    "ImuReading",
    "LidarScan2D",
    "LocalizationMetrics",
    "SensorFusionLocalization",
    "SensorNoiseConfig",
    "SensorSuiteSimulator",
    "WallSegment2D",
    "WheelEncoderReading",
    "build_field_wall_segments",
    "compute_localization_metrics",
    "nearest_wall_match",
    "raycast_2d",
]
