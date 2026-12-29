"""Gazebo Fortress physics verification controller & runner for the 3-bottle sakura hand.

Verifies Mechanism 2 (+Y left 3-bottle neck-hook sakura hand: Z-lift + lateral slide +
3 independent sliding U-forks) from `sim/robot/harurobo_cad.urdf.xacro` across 3 phases:

- Phase 1 (Pickup & Lift):
    Approach 3 upright 3-tier 500 ml sakura bottles (150 g, bottom-weighted CoM) arranged at
    slot pitch (82 mm), engage the 30 mm U-forks around the Ø28 mm necks without knocking
    any bottle over, lift all 3 simultaneously by the Ø34 mm cap/flange, and retract slide.
- Phase 2 (Transport Retention):
    Translate the robot with match-representative acceleration/deceleration while carrying
    all 3 bottles and verify none drop from the neck-hook U-forks.
- Phase 3 (Individual Drop & Upright Placement):
    Move sequentially to 3 Common Zone slots (inner width 300 mm, wood rails 38 x 89 mm,
    500 mm pitch), retract each U-fork independently 1-by-1 without disturbing the remaining
    held bottles, and verify all 3 land upright (full base contact) inside their slots
    without wood-frame contact.

This module uses only the Python standard library at import time (`rclpy` is imported
lazily inside the Gazebo trial runner) so unit tests run cleanly without ROS 2 / Gazebo.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import tempfile
import threading
import time
from typing import Any, Mapping, Sequence
import uuid
import xml.etree.ElementTree as ET

from cad import spec as cad_spec
from sim.controllers.herbicide_thrower import (
    CAD_URDF_XACRO,
    DEFAULT_CAD_BUILD_DIR,
    ROBOT_CMD_VEL_TOPIC,
    ROBOT_MODEL_NAME,
    bottle_tilt_deg,
    render_three_tier_bottle_sdf,
)
from sim.eval.objects_runner import ObjectPose, PoseVStreamParser
from sim.eval.world_runner import build_gazebo_env, find_fatal_log_errors
from sim.worlds.field_map import (
    COMMON_ZONE_INNER_WIDTH_M,
    COMMON_ZONE_PITCH_M,
    WOOD_HEIGHT_M,
    WOOD_WIDTH_M,
)

WORLD_NAME = "sakura_hand_test"
SAKURA_BOTTLE_NAMES: tuple[str, str, str] = (
    "sakura_bottle_0",
    "sakura_bottle_1",
    "sakura_bottle_2",
)

LIFT_JOINT_NAME = "sakura_lift_left_joint"
SLIDE_JOINT_NAME = "sakura_slide_left_joint"
FORK_JOINT_NAMES: tuple[str, str, str] = (
    "sakura_fork_left_0_joint",
    "sakura_fork_left_1_joint",
    "sakura_fork_left_2_joint",
)
ALL_ACTIVE_JOINTS: tuple[str, ...] = (
    LIFT_JOINT_NAME,
    SLIDE_JOINT_NAME,
    *FORK_JOINT_NAMES,
)

LIFT_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{LIFT_JOINT_NAME}/cmd_pos"
SLIDE_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{SLIDE_JOINT_NAME}/cmd_pos"
FORK_CMD_TOPICS: tuple[str, str, str] = tuple(
    f"/model/{ROBOT_MODEL_NAME}/joint/{jn}/cmd_pos" for jn in FORK_JOINT_NAMES
)
JOINT_STATE_TOPIC = f"/world/{WORLD_NAME}/model/{ROBOT_MODEL_NAME}/joint_state"
DYNAMIC_POSE_TOPIC = f"/world/{WORLD_NAME}/dynamic_pose/info"

# =============================================================================
# 3-Tier Sakura Bottle Physical Specifications (500 ml PET, 150 g, bottom-weighted)
# =============================================================================
SAKURA_BODY_R_M: float = cad_spec.SAKURA_BOTTLE_BODY_DIAMETER_MM * 1e-3 / 2.0  # 0.0335
SAKURA_BODY_H_M: float = cad_spec.SAKURA_BOTTLE_BODY_HEIGHT_MM * 1e-3  # 0.170
SAKURA_NECK_R_M: float = cad_spec.SAKURA_BOTTLE_NECK_DIAMETER_MM * 1e-3 / 2.0  # 0.014
SAKURA_NECK_H_M: float = cad_spec.SAKURA_BOTTLE_NECK_HEIGHT_MM * 1e-3  # 0.025
SAKURA_CAP_R_M: float = cad_spec.SAKURA_BOTTLE_CAP_DIAMETER_MM * 1e-3 / 2.0  # 0.017
SAKURA_CAP_H_M: float = cad_spec.SAKURA_BOTTLE_CAP_HEIGHT_MM * 1e-3  # 0.020
SAKURA_TOTAL_H_M: float = SAKURA_BODY_H_M + SAKURA_NECK_H_M + SAKURA_CAP_H_M  # 0.215
SAKURA_MASS_KG: float = cad_spec.SAKURA_BOTTLE_MASS_KG  # 0.150
SAKURA_COM_Z_M: float = 0.065  # Bottom-weighted by internal superballs (150 g)
SAKURA_RGBA: str = "0.95 0.40 0.65 1"

# Nominal robot-frame geometry derived from cad/spec.py
SAKURA_SLOT_PITCH_X_M: float = cad_spec.SAKURA_SLOT_PITCH_X_MM * 1e-3  # 0.082
SAKURA_SLOT_OFFSETS_X_M: tuple[float, float, float] = (
    -SAKURA_SLOT_PITCH_X_M,
    0.0,
    SAKURA_SLOT_PITCH_X_M,
)
SAKURA_BASE_BOTTLE_Y_M: float = (
    cad_spec.SAKURA_RAIL_Y_INNER_MM
    + cad_spec.SAKURA_RAIL_DEPTH_Y_MM
    + cad_spec.SAKURA_LIFT_CARRIAGE_DEPTH_Y_MM
    + cad_spec.SAKURA_SLIDE_RAIL_MIN_Y_MM
    + cad_spec.SAKURA_HOUSING_DEPTH_Y_MM
    + cad_spec.SAKURA_BOTTLE_OFFSET_Y_FROM_HOUSING_MM
) * 1e-3  # 0.297 m at slide = 0
SAKURA_Z_STROKE_MAX_M: float = cad_spec.SAKURA_Z_STROKE_MAX_MM * 1e-3  # 0.130
SAKURA_SLIDE_STROKE_MAX_M: float = cad_spec.SAKURA_SLIDE_STROKE_MAX_MM * 1e-3  # 0.150
SAKURA_FORK_RETRACT_MAX_M: float = cad_spec.SAKURA_FORK_RETRACT_STROKE_MM * 1e-3  # 0.045
SAKURA_STOWED_FORK_Z_M: float = cad_spec.SAKURA_STOWED_FORK_Z_MM * 1e-3  # 0.320
SAKURA_FORK_NECK_Z_M: float = cad_spec.SAKURA_FORK_NECK_Z_CENTER_MM * 1e-3  # 0.190


# =============================================================================
# Tunable Control & Physics Parameters (logged in every diagnostic report)
# =============================================================================
@dataclass(frozen=True)
class SakuraHandParams:
    """Tunable joint, PID, timing, and layout parameters for sakura hand verification."""

    # Joint physical limits & dynamics
    lift_effort_n: float = 50.0
    lift_velocity_mps: float = 0.50
    lift_damping: float = 5.0
    lift_friction: float = 0.20

    slide_effort_n: float = 40.0
    slide_velocity_mps: float = 0.50
    slide_damping: float = 2.0
    slide_friction: float = 0.10

    fork_effort_n: float = 20.0
    fork_velocity_mps: float = 0.50
    fork_damping: float = 0.20
    fork_friction: float = 0.02

    # JointPositionController PID gains
    # Lift supports ~1.5 kg (~15 N) against gravity -> integral term removes steady-state sag
    lift_p_gain: float = 1500.0
    lift_i_gain: float = 200.0
    lift_i_max: float = 25.0
    lift_d_gain: float = 80.0

    # Horizontal slide (~1.0 kg)
    slide_p_gain: float = 600.0
    slide_i_gain: float = 0.0
    slide_d_gain: float = 50.0

    # Lightweight independent U-forks (~0.03 kg each) -> critically damped to prevent chatter
    fork_p_gain: float = 60.0
    fork_i_gain: float = 0.0
    fork_d_gain: float = 2.8

    # Key joint setpoints (meters)
    pickup_lift_m: float = 0.130  # Fork z_mid = 190 mm (clears Ø67 body 170 mm & Ø34 cap 195 mm)
    carry_lift_m: float = 0.000  # Fork z_mid = 320 mm (bottle bottom ~129 mm, clears 89 mm rails)
    drop_lift_m: float = 0.130  # Full stroke: soft-land bottle & unload cap (1 mm clearance) before fork pull
    pickup_slide_m: float = 0.080  # Bottle center y = 0.297 + 0.080 = 0.377 m (22.5 mm initial gap)
    carry_slide_m: float = 0.000  # Retracted within compact footprint during transport
    fork_hold_m: float = 0.000
    fork_retract_m: float = 0.045  # Full 45 mm retraction (4 mm clear of Ø34 mm cap)

    # Common Zone layout along +Y of robot (3 consecutive official-pitch slots along +X)
    common_zone_near_rail_y_m: float = 0.240  # Near rail y in [0.240, 0.278] (14 mm clear of lower frame)
    common_zone_width_m: float = COMMON_ZONE_INNER_WIDTH_M  # 0.300 -> inner y in [0.278, 0.578]
    common_zone_first_slot_x_min_m: float = 1.000  # Slot 0 inner x in [1.000, 1.462], center 1.231
    common_zone_pitch_x_m: float = COMMON_ZONE_PITCH_M  # 0.500 -> Slot 1: 1.731, Slot 2: 2.231

    # Motion timing & speed profiles
    settle_sec: float = 0.35
    pickup_lower_sec: float = 0.45
    pickup_slide_engage_sec: float = 0.50
    pickup_engage_settle_sec: float = 0.15
    pickup_lift_sec: float = 0.50
    pickup_slide_retract_sec: float = 0.35
    pickup_hold_sec: float = 0.20

    # Phase 2 transport & Phase 3 inter-slot translation (match-representative accel/speed)
    transport_max_speed_mps: float = 0.70
    transport_accel_mps2: float = 1.40
    transport_settle_sec: float = 0.30

    # Phase 3 per-slot drop timing
    drop_slide_deploy_sec: float = 0.40
    drop_lower_sec: float = 0.45
    drop_pre_release_settle_sec: float = 0.15
    drop_fork_retract_sec: float = 0.25
    drop_post_release_settle_sec: float = 0.40
    drop_lift_after_sec: float = 0.40
    drop_slide_retract_sec: float = 0.35
    final_observe_sec: float = 0.50

    # Evaluation thresholds
    approach_max_tilt_deg: float = 25.0
    lifted_min_z_m: float = 0.085
    grounded_max_z_m: float = 0.015
    upright_max_tilt_deg: float = 5.0

    # Bottle contact surface properties (realistic PET on linoleum)
    bottle_mu: float = 0.50
    bottle_restitution: float = 0.05

    # Physics step size (1 ms is stable for low-speed prismatic contact and fast in CI)
    physics_step_sec: float = 0.001

    @property
    def pickup_bottle_y_m(self) -> float:
        return SAKURA_BASE_BOTTLE_Y_M + self.pickup_slide_m

    @property
    def common_zone_y_min_m(self) -> float:
        return self.common_zone_near_rail_y_m + WOOD_WIDTH_M

    @property
    def common_zone_y_max_m(self) -> float:
        return self.common_zone_y_min_m + self.common_zone_width_m

    @property
    def common_zone_center_y_m(self) -> float:
        return 0.5 * (self.common_zone_y_min_m + self.common_zone_y_max_m)

    @property
    def drop_slide_m(self) -> float:
        return self.common_zone_center_y_m - SAKURA_BASE_BOTTLE_Y_M

    @property
    def slot_inner_x_bounds(self) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float]]:
        inner_len = self.common_zone_pitch_x_m - WOOD_WIDTH_M  # 0.462 m
        return tuple(
            (
                self.common_zone_first_slot_x_min_m + i * self.common_zone_pitch_x_m,
                self.common_zone_first_slot_x_min_m + i * self.common_zone_pitch_x_m + inner_len,
            )
            for i in range(3)
        )  # type: ignore[return-value]

    @property
    def slot_center_xs_m(self) -> tuple[float, float, float]:
        bounds = self.slot_inner_x_bounds
        return (
            0.5 * (bounds[0][0] + bounds[0][1]),
            0.5 * (bounds[1][0] + bounds[1][1]),
            0.5 * (bounds[2][0] + bounds[2][1]),
        )

    @property
    def robot_drop_xs_m(self) -> tuple[float, float, float]:
        centers = self.slot_center_xs_m
        return (
            centers[0] - SAKURA_SLOT_OFFSETS_X_M[0],
            centers[1] - SAKURA_SLOT_OFFSETS_X_M[1],
            centers[2] - SAKURA_SLOT_OFFSETS_X_M[2],
        )


# =============================================================================
# Kinematics & Trajectory Profile Helpers
# =============================================================================
def sakura_pickup_bottle_positions_xy(params: SakuraHandParams) -> tuple[tuple[float, float], ...]:
    """Return initial (x, y) positions in meters for the 3 upright sakura bottles."""
    y = params.pickup_bottle_y_m
    return tuple((dx, y) for dx in SAKURA_SLOT_OFFSETS_X_M)


def trapezoid_move_duration(distance_m: float, v_max_mps: float, a_max_mps2: float) -> float:
    """Compute exact duration (s) for a 1D rest-to-rest trapezoidal/triangular move."""
    d = abs(distance_m)
    if d <= 1e-9:
        return 0.0
    v = max(1e-4, v_max_mps)
    a = max(1e-4, a_max_mps2)
    t_accel = v / a
    d_accel = 0.5 * a * t_accel * t_accel
    if 2.0 * d_accel >= d:
        return 2.0 * math.sqrt(d / a)
    d_cruise = d - 2.0 * d_accel
    return 2.0 * t_accel + d_cruise / v


def sample_trapezoid_move(
    t: float,
    x0: float,
    x1: float,
    v_max_mps: float,
    a_max_mps2: float,
) -> tuple[float, float]:
    """Sample reference (position_m, velocity_mps) along a 1D rest-to-rest trapezoid move."""
    dx = x1 - x0
    d = abs(dx)
    if d <= 1e-9:
        return (x1, 0.0)
    sign = 1.0 if dx >= 0.0 else -1.0
    v = max(1e-4, v_max_mps)
    a = max(1e-4, a_max_mps2)
    t_total = trapezoid_move_duration(d, v, a)
    if t <= 0.0:
        return (x0, 0.0)
    if t >= t_total:
        return (x1, 0.0)

    t_accel = v / a
    d_accel = 0.5 * a * t_accel * t_accel
    if 2.0 * d_accel >= d:
        # Triangular profile
        t_half = 0.5 * t_total
        if t <= t_half:
            pos = 0.5 * a * t * t
            vel = a * t
        else:
            rem = t_total - t
            pos = d - 0.5 * a * rem * rem
            vel = a * rem
    else:
        t_cruise = (d - 2.0 * d_accel) / v
        if t <= t_accel:
            pos = 0.5 * a * t * t
            vel = a * t
        elif t <= t_accel + t_cruise:
            pos = d_accel + v * (t - t_accel)
            vel = v
        else:
            rem = t_total - t
            pos = d - 0.5 * a * rem * rem
            vel = a * rem
    return (x0 + sign * pos, sign * vel)


def _lerp(a: float, b: float, frac: float) -> float:
    f = min(1.0, max(0.0, frac))
    return a + (b - a) * f


@dataclass(frozen=True)
class SakuraPhaseTimestamps:
    """Deterministic simulation timestamps (s) for phase checkpoints."""

    t_approach_start: float
    t_approach_end: float
    t_pickup_check: float
    t_transport_start: float
    t_transport_check: float
    t_slot_drop_start: tuple[float, float, float]
    t_slot_after_lift: tuple[float, float, float]
    t_end_phase1: float
    t_end_phase2: float
    t_end_phase3: float


def compute_sakura_phase_timestamps(params: SakuraHandParams) -> SakuraPhaseTimestamps:
    """Compute exact simulation timestamps for Phases 1, 2, and 3."""
    t = params.settle_sec
    t += params.pickup_lower_sec
    t_approach_start = t
    t += params.pickup_slide_engage_sec
    t_approach_end = t
    t += params.pickup_engage_settle_sec
    t += params.pickup_lift_sec
    t += params.pickup_slide_retract_sec
    t += params.pickup_hold_sec
    t_pickup_check = t
    t_end_phase1 = t

    robot_xs = params.robot_drop_xs_m
    t_transport_start = t
    dur_transport = trapezoid_move_duration(
        robot_xs[0] - 0.0,
        params.transport_max_speed_mps,
        params.transport_accel_mps2,
    )
    t += dur_transport + params.transport_settle_sec
    t_transport_check = t
    t_end_phase2 = t

    slot_drop_starts: list[float] = []
    slot_after_lifts: list[float] = []
    for idx in range(3):
        if idx > 0:
            dur_move = trapezoid_move_duration(
                robot_xs[idx] - robot_xs[idx - 1],
                params.transport_max_speed_mps,
                params.transport_accel_mps2,
            )
            t += dur_move + params.transport_settle_sec
        t += params.drop_slide_deploy_sec
        t += params.drop_lower_sec
        t += params.drop_pre_release_settle_sec
        slot_drop_starts.append(t)
        t += params.drop_fork_retract_sec
        t += params.drop_post_release_settle_sec
        if idx < 2:
            t += params.drop_lift_after_sec
            slot_after_lifts.append(t)
            t += params.drop_slide_retract_sec
        else:
            t += params.drop_lift_after_sec
            t += params.final_observe_sec
            slot_after_lifts.append(t)

    return SakuraPhaseTimestamps(
        t_approach_start=t_approach_start,
        t_approach_end=t_approach_end,
        t_pickup_check=t_pickup_check,
        t_transport_start=t_transport_start,
        t_transport_check=t_transport_check,
        t_slot_drop_start=(slot_drop_starts[0], slot_drop_starts[1], slot_drop_starts[2]),
        t_slot_after_lift=(slot_after_lifts[0], slot_after_lifts[1], slot_after_lifts[2]),
        t_end_phase1=t_end_phase1,
        t_end_phase2=t_end_phase2,
        t_end_phase3=t,
    )


@dataclass(frozen=True)
class SakuraCommandSetpoint:
    """Instantaneous command setpoints for joints and robot base trajectory."""

    lift_m: float
    slide_m: float
    forks_m: tuple[float, float, float]
    robot_ref_x_m: float
    robot_ref_vx_mps: float
    done: bool


def compute_sakura_command_profile(
    sim_t: float,
    params: SakuraHandParams,
    *,
    max_phase: int = 3,
) -> SakuraCommandSetpoint:
    """Compute time-indexed joint positions and base reference trajectory for Phases 1..max_phase."""
    if max_phase not in (1, 2, 3):
        raise ValueError(f"max_phase must be 1, 2, or 3, got {max_phase}")

    f_hold = params.fork_hold_m
    f_ret = params.fork_retract_m
    robot_xs = params.robot_drop_xs_m

    # --- Phase 1: Settle -> Lower -> Slide Engage -> Lift -> Retract Slide -> Hold ---
    t = 0.0
    t_next = t + params.settle_sec
    if sim_t < t_next:
        return SakuraCommandSetpoint(params.carry_lift_m, params.carry_slide_m, (f_hold, f_hold, f_hold), 0.0, 0.0, False)
    t = t_next

    t_next = t + params.pickup_lower_sec
    if sim_t < t_next:
        lift = _lerp(params.carry_lift_m, params.pickup_lift_m, (sim_t - t) / max(1e-4, params.pickup_lower_sec))
        return SakuraCommandSetpoint(lift, params.carry_slide_m, (f_hold, f_hold, f_hold), 0.0, 0.0, False)
    t = t_next

    t_next = t + params.pickup_slide_engage_sec
    if sim_t < t_next:
        slide = _lerp(params.carry_slide_m, params.pickup_slide_m, (sim_t - t) / max(1e-4, params.pickup_slide_engage_sec))
        return SakuraCommandSetpoint(params.pickup_lift_m, slide, (f_hold, f_hold, f_hold), 0.0, 0.0, False)
    t = t_next

    t_next = t + params.pickup_engage_settle_sec
    if sim_t < t_next:
        return SakuraCommandSetpoint(params.pickup_lift_m, params.pickup_slide_m, (f_hold, f_hold, f_hold), 0.0, 0.0, False)
    t = t_next

    t_next = t + params.pickup_lift_sec
    if sim_t < t_next:
        lift = _lerp(params.pickup_lift_m, params.carry_lift_m, (sim_t - t) / max(1e-4, params.pickup_lift_sec))
        return SakuraCommandSetpoint(lift, params.pickup_slide_m, (f_hold, f_hold, f_hold), 0.0, 0.0, False)
    t = t_next

    t_next = t + params.pickup_slide_retract_sec
    if sim_t < t_next:
        slide = _lerp(params.pickup_slide_m, params.carry_slide_m, (sim_t - t) / max(1e-4, params.pickup_slide_retract_sec))
        return SakuraCommandSetpoint(params.carry_lift_m, slide, (f_hold, f_hold, f_hold), 0.0, 0.0, False)
    t = t_next

    t_next = t + params.pickup_hold_sec
    if sim_t < t_next:
        return SakuraCommandSetpoint(params.carry_lift_m, params.carry_slide_m, (f_hold, f_hold, f_hold), 0.0, 0.0, False)
    t = t_next

    if max_phase == 1:
        return SakuraCommandSetpoint(params.carry_lift_m, params.carry_slide_m, (f_hold, f_hold, f_hold), 0.0, 0.0, True)

    # --- Phase 2: Transport to Slot 0 X Position ---
    dur_transport = trapezoid_move_duration(
        robot_xs[0] - 0.0,
        params.transport_max_speed_mps,
        params.transport_accel_mps2,
    )
    t_next = t + dur_transport
    if sim_t < t_next:
        x_ref, vx_ref = sample_trapezoid_move(
            sim_t - t,
            0.0,
            robot_xs[0],
            params.transport_max_speed_mps,
            params.transport_accel_mps2,
        )
        return SakuraCommandSetpoint(params.carry_lift_m, params.carry_slide_m, (f_hold, f_hold, f_hold), x_ref, vx_ref, False)
    t = t_next

    t_next = t + params.transport_settle_sec
    if sim_t < t_next:
        return SakuraCommandSetpoint(params.carry_lift_m, params.carry_slide_m, (f_hold, f_hold, f_hold), robot_xs[0], 0.0, False)
    t = t_next

    if max_phase == 2:
        return SakuraCommandSetpoint(params.carry_lift_m, params.carry_slide_m, (f_hold, f_hold, f_hold), robot_xs[0], 0.0, True)

    # --- Phase 3: Sequential Individual Drop at Slots 0, 1, 2 ---
    drop_slide = params.drop_slide_m
    for idx in range(3):
        forks_before = tuple(f_ret if j < idx else f_hold for j in range(3))
        forks_after = tuple(f_ret if j <= idx else f_hold for j in range(3))

        if idx > 0:
            dur_move = trapezoid_move_duration(
                robot_xs[idx] - robot_xs[idx - 1],
                params.transport_max_speed_mps,
                params.transport_accel_mps2,
            )
            t_next = t + dur_move
            if sim_t < t_next:
                x_ref, vx_ref = sample_trapezoid_move(
                    sim_t - t,
                    robot_xs[idx - 1],
                    robot_xs[idx],
                    params.transport_max_speed_mps,
                    params.transport_accel_mps2,
                )
                return SakuraCommandSetpoint(
                    params.carry_lift_m,
                    params.carry_slide_m,
                    forks_before,  # type: ignore[arg-type]
                    x_ref,
                    vx_ref,
                    False,
                )
            t = t_next

            t_next = t + params.transport_settle_sec
            if sim_t < t_next:
                return SakuraCommandSetpoint(
                    params.carry_lift_m,
                    params.carry_slide_m,
                    forks_before,  # type: ignore[arg-type]
                    robot_xs[idx],
                    0.0,
                    False,
                )
            t = t_next

        # Deploy slide over Common Zone while lifted above 89 mm rails
        t_next = t + params.drop_slide_deploy_sec
        if sim_t < t_next:
            slide = _lerp(params.carry_slide_m, drop_slide, (sim_t - t) / max(1e-4, params.drop_slide_deploy_sec))
            return SakuraCommandSetpoint(
                params.carry_lift_m,
                slide,
                forks_before,  # type: ignore[arg-type]
                robot_xs[idx],
                0.0,
                False,
            )
        t = t_next

        # Lower to low-drop release height
        t_next = t + params.drop_lower_sec
        if sim_t < t_next:
            lift = _lerp(params.carry_lift_m, params.drop_lift_m, (sim_t - t) / max(1e-4, params.drop_lower_sec))
            return SakuraCommandSetpoint(
                lift,
                drop_slide,
                forks_before,  # type: ignore[arg-type]
                robot_xs[idx],
                0.0,
                False,
            )
        t = t_next

        # Brief settle before retracting fork[idx]
        t_next = t + params.drop_pre_release_settle_sec
        if sim_t < t_next:
            return SakuraCommandSetpoint(
                params.drop_lift_m,
                drop_slide,
                forks_before,  # type: ignore[arg-type]
                robot_xs[idx],
                0.0,
                False,
            )
        t = t_next

        # Retract ONLY fork[idx]
        t_next = t + params.drop_fork_retract_sec
        if sim_t < t_next:
            f_val = _lerp(f_hold, f_ret, (sim_t - t) / max(1e-4, params.drop_fork_retract_sec))
            forks_mid = tuple(
                f_ret if j < idx else (f_val if j == idx else f_hold) for j in range(3)
            )
            return SakuraCommandSetpoint(
                params.drop_lift_m,
                drop_slide,
                forks_mid,  # type: ignore[arg-type]
                robot_xs[idx],
                0.0,
                False,
            )
        t = t_next

        # Post-release settle while bottle lands on floor
        t_next = t + params.drop_post_release_settle_sec
        if sim_t < t_next:
            return SakuraCommandSetpoint(
                params.drop_lift_m,
                drop_slide,
                forks_after,  # type: ignore[arg-type]
                robot_xs[idx],
                0.0,
                False,
            )
        t = t_next

        if idx < 2:
            # Lift remaining held bottles back above rails & placed bottle
            t_next = t + params.drop_lift_after_sec
            if sim_t < t_next:
                lift = _lerp(params.drop_lift_m, params.carry_lift_m, (sim_t - t) / max(1e-4, params.drop_lift_after_sec))
                return SakuraCommandSetpoint(
                    lift,
                    drop_slide,
                    forks_after,  # type: ignore[arg-type]
                    robot_xs[idx],
                    0.0,
                    False,
                )
            t = t_next

            # Retract slide before translating to next slot so sway guide clears placed bottle
            t_next = t + params.drop_slide_retract_sec
            if sim_t < t_next:
                slide = _lerp(drop_slide, params.carry_slide_m, (sim_t - t) / max(1e-4, params.drop_slide_retract_sec))
                return SakuraCommandSetpoint(
                    params.carry_lift_m,
                    slide,
                    forks_after,  # type: ignore[arg-type]
                    robot_xs[idx],
                    0.0,
                    False,
                )
            t = t_next
        else:
            # Lift hand clear of the final placed bottle so freestanding stability is verified
            t_next = t + params.drop_lift_after_sec
            if sim_t < t_next:
                lift = _lerp(params.drop_lift_m, params.carry_lift_m, (sim_t - t) / max(1e-4, params.drop_lift_after_sec))
                return SakuraCommandSetpoint(
                    lift,
                    drop_slide,
                    forks_after,  # type: ignore[arg-type]
                    robot_xs[idx],
                    0.0,
                    False,
                )
            t = t_next

            t_next = t + params.final_observe_sec
            if sim_t < t_next:
                return SakuraCommandSetpoint(
                    params.carry_lift_m,
                    drop_slide,
                    forks_after,  # type: ignore[arg-type]
                    robot_xs[idx],
                    0.0,
                    False,
                )
            t = t_next

    return SakuraCommandSetpoint(
        params.carry_lift_m,
        drop_slide,
        (f_ret, f_ret, f_ret),
        robot_xs[2],
        0.0,
        True,
    )


# =============================================================================
# SDF Plugin Injection & Test World Builder
# =============================================================================
def inject_sakura_control_plugins(
    robot_sdf_xml: str,
    params: SakuraHandParams,
    *,
    robot_pose_xyz: tuple[float, float, float] = (0.0, 0.0, 0.002),
) -> str:
    """Modify an `ign sdf -p` converted `harurobo_cad` SDF `<model>` for sakura hand tests.

    - Locks unused `herbicide_*`, `dice_*`, and `sakura_*_right*` joints to `fixed`.
    - Applies tunable limits & dynamics to the 5 active left sakura joints.
    - Injects `JointStatePublisher` and 5 `JointPositionController` plugins.
    """
    root = ET.fromstring(robot_sdf_xml)
    model = root.find("model") if root.tag == "sdf" else root
    if model is None or model.tag != "model":
        raise ValueError("Expected <sdf><model>...</model></sdf> or <model> root element")

    model.set("name", ROBOT_MODEL_NAME)

    pose_el = model.find("pose")
    if pose_el is None:
        pose_el = ET.Element("pose")
        model.insert(0, pose_el)
    pose_el.text = f"{robot_pose_xyz[0]:.6f} {robot_pose_xyz[1]:.6f} {robot_pose_xyz[2]:.6f} 0 0 0"

    active_set = set(ALL_ACTIVE_JOINTS)
    for joint in model.findall("joint"):
        jname = joint.get("name", "")
        if jname.startswith(("herbicide_", "dice_")) or (
            jname.startswith("sakura_") and jname not in active_set
        ):
            joint.set("type", "fixed")
            continue

        if jname in active_set:
            if jname == LIFT_JOINT_NAME:
                effort, vel, damp, fric = (
                    params.lift_effort_n,
                    params.lift_velocity_mps,
                    params.lift_damping,
                    params.lift_friction,
                )
            elif jname == SLIDE_JOINT_NAME:
                effort, vel, damp, fric = (
                    params.slide_effort_n,
                    params.slide_velocity_mps,
                    params.slide_damping,
                    params.slide_friction,
                )
            else:
                effort, vel, damp, fric = (
                    params.fork_effort_n,
                    params.fork_velocity_mps,
                    params.fork_damping,
                    params.fork_friction,
                )
            axis = joint.find("axis")
            if axis is not None:
                limit = axis.find("limit")
                if limit is None:
                    limit = ET.SubElement(axis, "limit")
                for tag, val in (("effort", effort), ("velocity", vel)):
                    el = limit.find(tag)
                    if el is None:
                        el = ET.SubElement(limit, tag)
                    el.text = f"{val:.6f}"
                dyn = axis.find("dynamics")
                if dyn is None:
                    dyn = ET.SubElement(axis, "dynamics")
                for tag, val in (("damping", damp), ("friction", fric)):
                    el = dyn.find(tag)
                    if el is None:
                        el = ET.SubElement(dyn, tag)
                    el.text = f"{val:.6f}"

    # JointStatePublisher for the 5 active left sakura joints
    jsp = ET.SubElement(
        model,
        "plugin",
        {
            "filename": "ignition-gazebo-joint-state-publisher-system",
            "name": "ignition::gazebo::systems::JointStatePublisher",
        },
    )
    for jn in ALL_ACTIVE_JOINTS:
        ET.SubElement(jsp, "joint_name").text = jn
    ET.SubElement(jsp, "topic").text = JOINT_STATE_TOPIC

    def _add_pos_controller(
        joint_name: str,
        topic: str,
        p_gain: float,
        i_gain: float,
        d_gain: float,
        effort: float,
        init_pos: float,
        i_max: float = 1.0,
    ) -> None:
        pl = ET.SubElement(
            model,
            "plugin",
            {
                "filename": "ignition-gazebo-joint-position-controller-system",
                "name": "ignition::gazebo::systems::JointPositionController",
            },
        )
        ET.SubElement(pl, "joint_name").text = joint_name
        ET.SubElement(pl, "topic").text = topic
        ET.SubElement(pl, "p_gain").text = f"{p_gain:.6f}"
        ET.SubElement(pl, "i_gain").text = f"{i_gain:.6f}"
        ET.SubElement(pl, "d_gain").text = f"{d_gain:.6f}"
        ET.SubElement(pl, "i_max").text = f"{i_max:.6f}"
        ET.SubElement(pl, "i_min").text = f"{-i_max:.6f}"
        ET.SubElement(pl, "cmd_max").text = f"{effort:.6f}"
        ET.SubElement(pl, "cmd_min").text = f"{-effort:.6f}"
        ET.SubElement(pl, "initial_position").text = f"{init_pos:.6f}"

    _add_pos_controller(
        LIFT_JOINT_NAME,
        LIFT_CMD_TOPIC,
        params.lift_p_gain,
        params.lift_i_gain,
        params.lift_d_gain,
        params.lift_effort_n,
        params.carry_lift_m,
        i_max=params.lift_i_max,
    )
    _add_pos_controller(
        SLIDE_JOINT_NAME,
        SLIDE_CMD_TOPIC,
        params.slide_p_gain,
        params.slide_i_gain,
        params.slide_d_gain,
        params.slide_effort_n,
        params.carry_slide_m,
    )
    for jn, topic in zip(FORK_JOINT_NAMES, FORK_CMD_TOPICS):
        _add_pos_controller(
            jn,
            topic,
            params.fork_p_gain,
            params.fork_i_gain,
            params.fork_d_gain,
            params.fork_effort_n,
            params.fork_hold_m,
        )

    return ET.tostring(model, encoding="unicode")


def build_sakura_cad_robot_sdf(
    params: SakuraHandParams,
    *,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    urdf_xacro_path: Path = CAD_URDF_XACRO,
    robot_pose_xyz: tuple[float, float, float] = (0.0, 0.0, 0.002),
    base_env: Mapping[str, str] | None = None,
) -> str:
    """Expand `harurobo_cad.urdf.xacro` -> URDF -> Ignition SDF and inject sakura hand plugins."""
    resolved_cad = Path(cad_build_dir).resolve()
    if not (resolved_cad / "inertial_params.xacro").is_file():
        raise FileNotFoundError(
            f"CAD build directory missing inertial_params.xacro: {resolved_cad}. "
            "Run `python3 -m cad.export --output-dir cad/build` first."
        )
    env = dict(os.environ if base_env is None else base_env)

    with tempfile.TemporaryDirectory(prefix="harurobo_sakura_sdf_") as tmpdir:
        urdf_path = Path(tmpdir) / "harurobo_cad.urdf"
        xacro_proc = subprocess.run(
            [
                "xacro",
                str(Path(urdf_xacro_path).resolve()),
                f"cad_build_dir:={resolved_cad}",
            ],
            capture_output=True,
            text=True,
            timeout=30.0,
            env=env,
        )
        if xacro_proc.returncode != 0:
            raise RuntimeError(f"xacro failed (rc={xacro_proc.returncode}):\n{xacro_proc.stderr}")
        urdf_path.write_text(xacro_proc.stdout, encoding="utf-8")

        sdf_proc = subprocess.run(
            ["ign", "sdf", "-p", str(urdf_path)],
            capture_output=True,
            text=True,
            timeout=30.0,
            env=env,
        )
        if sdf_proc.returncode != 0:
            raise RuntimeError(
                f"ign sdf -p failed (rc={sdf_proc.returncode}):\n{sdf_proc.stderr}"
            )

    return inject_sakura_control_plugins(
        sdf_proc.stdout,
        params,
        robot_pose_xyz=robot_pose_xyz,
    )


def generate_sakura_test_world_sdf(
    robot_model_sdf: str,
    params: SakuraHandParams,
    *,
    real_time_factor: float = 1.0,
) -> str:
    """Generate a self-contained Gazebo Fortress world SDF for 3-bottle sakura hand tests."""
    bottle_blocks: list[str] = []
    for name, (bx, by) in zip(SAKURA_BOTTLE_NAMES, sakura_pickup_bottle_positions_xy(params)):
        bottle_blocks.append(
            render_three_tier_bottle_sdf(
                name,
                bx,
                by,
                0.001,
                body_radius_m=SAKURA_BODY_R_M,
                body_height_m=SAKURA_BODY_H_M,
                neck_radius_m=SAKURA_NECK_R_M,
                neck_height_m=SAKURA_NECK_H_M,
                cap_radius_m=SAKURA_CAP_R_M,
                cap_height_m=SAKURA_CAP_H_M,
                mass_kg=SAKURA_MASS_KG,
                com_z_m=SAKURA_COM_Z_M,
                rgba=SAKURA_RGBA,
                mu=params.bottle_mu,
                restitution=params.bottle_restitution,
            )
        )
    bottles_xml = "\n\n".join(bottle_blocks)

    # Common Zone 3-slot wood rails (width 300 mm clear, 38x89 mm rails, 500 mm slot pitch)
    x_start = params.common_zone_first_slot_x_min_m - WOOD_WIDTH_M
    x_end = params.common_zone_first_slot_x_min_m + 3.0 * params.common_zone_pitch_x_m
    rail_len_x = x_end - x_start
    rail_cx = 0.5 * (x_start + x_end)
    near_rail_cy = params.common_zone_near_rail_y_m + 0.5 * WOOD_WIDTH_M
    far_rail_cy = params.common_zone_y_max_m + 0.5 * WOOD_WIDTH_M
    rail_cz = 0.5 * WOOD_HEIGHT_M

    def _wood_box(tag: str, cx: float, cy: float, sx: float, sy: float) -> str:
        return f"""        <collision name="{tag}_col">
          <pose>{cx:.6f} {cy:.6f} {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{sx:.6f} {sy:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
        </collision>
        <visual name="{tag}_vis">
          <pose>{cx:.6f} {cy:.6f} {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{sx:.6f} {sy:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
          <material>
            <ambient>0.62 0.43 0.25 1</ambient>
            <diffuse>0.62 0.43 0.25 1</diffuse>
          </material>
        </visual>"""

    rail_parts = [
        _wood_box("near_rail", rail_cx, near_rail_cy, rail_len_x, WOOD_WIDTH_M),
        _wood_box("far_rail", rail_cx, far_rail_cy, rail_len_x, WOOD_WIDTH_M),
    ]
    # 4 transverse rung dividers forming 3 official 300x462 mm Common Zone slots
    for rung_idx in range(4):
        rung_cx = (
            params.common_zone_first_slot_x_min_m
            + rung_idx * params.common_zone_pitch_x_m
            - 0.5 * WOOD_WIDTH_M
        )
        rail_parts.append(
            _wood_box(
                f"rung_{rung_idx}",
                rung_cx,
                params.common_zone_center_y_m,
                WOOD_WIDTH_M,
                params.common_zone_width_m,
            )
        )
    rails_xml = "\n".join(rail_parts)

    return f"""<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="{WORLD_NAME}">
    <physics name="sakura_dart" type="dart">
      <max_step_size>{params.physics_step_sec:.6f}</max_step_size>
      <real_time_factor>{real_time_factor:.4f}</real_time_factor>
      <real_time_update_rate>{int(round(real_time_factor / params.physics_step_sec))}</real_time_update_rate>
    </physics>

    <plugin
      filename="ignition-gazebo-physics-system"
      name="ignition::gazebo::systems::Physics">
    </plugin>
    <plugin
      filename="ignition-gazebo-scene-broadcaster-system"
      name="ignition::gazebo::systems::SceneBroadcaster">
    </plugin>

    <gravity>0 0 -9.81</gravity>

    <model name="test_floor">
      <static>true</static>
      <link name="floor_link">
        <collision name="floor_collision">
          <pose>1.5 0.25 -0.025 0 0 0</pose>
          <geometry>
            <box>
              <size>6.0 4.0 0.05</size>
            </box>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>0.60</mu>
                <mu2>0.60</mu2>
              </ode>
            </friction>
          </surface>
        </collision>
        <visual name="floor_visual">
          <pose>1.5 0.25 -0.025 0 0 0</pose>
          <geometry>
            <box>
              <size>6.0 4.0 0.05</size>
            </box>
          </geometry>
          <material>
            <ambient>0.14 0.52 0.20 1</ambient>
            <diffuse>0.14 0.52 0.20 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Common Zone 3-slot wood frames (width 300 mm, pitch 500 mm, rails 38 x 89 mm) -->
    <model name="common_zone_rails">
      <static>true</static>
      <link name="rails_link">
{rails_xml}
      </link>
    </model>

{robot_model_sdf}

{bottles_xml}
  </world>
</sdf>
"""


# =============================================================================
# JointState Stream Parser (`ignition.msgs.Model` from JointStatePublisher)
# =============================================================================
@dataclass(frozen=True)
class SakuraJointSample:
    """Single timestamped snapshot of the 5 left sakura hand prismatic joints (m)."""

    sim_time: float
    lift_m: float
    slide_m: float
    fork_0_m: float
    fork_1_m: float
    fork_2_m: float


_JS_NUM_RE = re.compile(r"^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*([-+0-9.eE]+)\s*$")
_JS_STR_RE = re.compile(r'^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*"([^"]*)"\s*$')


def parse_sakura_joint_state_text(text: str) -> SakuraJointSample | None:
    """Parse protobuf DebugString output of `ignition.msgs.Model` for sakura hand joints."""
    stack: list[str] = []
    sec = 0
    nsec = 0
    cur_joint: str | None = None
    joints: dict[str, float] = {}
    cur_pos = 0.0

    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if line.endswith("{"):
            block = line[:-1].strip()
            stack.append(block)
            if stack == ["joint"]:
                cur_joint = None
                cur_pos = 0.0
            continue
        if line == "}":
            if stack == ["joint"] and cur_joint is not None:
                joints[cur_joint] = cur_pos
                cur_joint = None
            if stack:
                stack.pop()
            continue

        m_str = _JS_STR_RE.match(line)
        if m_str and stack == ["joint"] and m_str.group(1) == "name":
            cur_joint = m_str.group(2)
            continue

        m_num = _JS_NUM_RE.match(line)
        if not m_num:
            continue
        key, val = m_num.group(1), float(m_num.group(2))
        if stack == ["header", "stamp"]:
            if key == "sec":
                sec = int(val)
            elif key == "nsec":
                nsec = int(val)
        elif stack == ["joint", "axis1"] and key == "position":
            cur_pos = val

    if not joints:
        return None
    return SakuraJointSample(
        sim_time=sec + nsec * 1e-9,
        lift_m=joints.get(LIFT_JOINT_NAME, 0.0),
        slide_m=joints.get(SLIDE_JOINT_NAME, 0.0),
        fork_0_m=joints.get(FORK_JOINT_NAMES[0], 0.0),
        fork_1_m=joints.get(FORK_JOINT_NAMES[1], 0.0),
        fork_2_m=joints.get(FORK_JOINT_NAMES[2], 0.0),
    )


class SakuraJointStreamParser:
    """Streaming parser for `ign topic -e -t <joint_state_topic>` output."""

    def __init__(self) -> None:
        self._buf: list[str] = []
        self._seen_header = False

    def feed_line(self, line: str) -> SakuraJointSample | None:
        stripped = line.strip()
        if stripped == "header {" and self._seen_header:
            sample = parse_sakura_joint_state_text("\n".join(self._buf))
            self._buf = [line]
            return sample
        if stripped == "header {":
            self._seen_header = True
        if self._seen_header:
            self._buf.append(line)
        return None

    def flush(self) -> SakuraJointSample | None:
        if not self._buf:
            return None
        sample = parse_sakura_joint_state_text("\n".join(self._buf))
        self._buf.clear()
        self._seen_header = False
        return sample


# =============================================================================
# Telemetry Analysis & Diagnostics
# =============================================================================
@dataclass(frozen=True)
class BottleSlotDiagnostics:
    """Quantitative placement & independence diagnostics for one sakura bottle."""

    slot_index: int
    bottle_name: str
    target_x_m: float
    target_y_m: float
    approach_max_tilt_deg: float
    pickup_lifted_z_m: float
    transport_held_z_m: float
    independent_release: bool
    landing_max_tilt_deg: float
    final_x_m: float
    final_y_m: float
    final_z_m: float
    final_tilt_deg: float
    pos_error_x_mm: float
    pos_error_y_mm: float
    pos_error_xy_mm: float
    upright_grounded: bool
    inside_slot_no_wood_contact: bool
    slot_passed: bool


@dataclass(frozen=True)
class SakuraTrialReport:
    """Complete quantitative diagnostics for one sakura hand Gazebo trial."""

    trial_index: int
    max_phase: int
    phase1_no_knockdown: bool
    phase1_all_lifted: bool
    phase1_passed: bool
    phase2_transport_distance_m: float
    phase2_peak_speed_mps: float
    phase2_all_retained: bool
    phase2_passed: bool
    phase3_all_independent: bool
    phase3_upright_count: int
    phase3_in_slot_count: int
    phase3_passed: bool
    bottles: tuple[BottleSlotDiagnostics, ...]
    sim_time_reached_s: float
    timed_out: bool
    fatal_errors: tuple[str, ...]
    failure_reasons: tuple[str, ...]


def _nearest_pose(poses: Sequence[ObjectPose], t_query: float) -> ObjectPose | None:
    if not poses:
        return None
    return min(poses, key=lambda p: abs(p.sim_time - t_query))


def analyze_sakura_trial_telemetry(
    *,
    trial_index: int,
    max_phase: int,
    params: SakuraHandParams,
    bottle_poses_map: Mapping[str, Sequence[ObjectPose]],
    robot_poses: Sequence[ObjectPose],
    timestamps: SakuraPhaseTimestamps,
    sim_time_reached: float,
    timed_out: bool,
    fatal_errors: Sequence[str],
) -> SakuraTrialReport:
    """Evaluate Phase 1, Phase 2, and Phase 3 pass/fail metrics from recorded poses."""
    failures: list[str] = []
    if timed_out:
        failures.append(f"Trial timed out at sim_time={sim_time_reached:.2f}s")
    if fatal_errors:
        failures.append(f"Fatal Gazebo log errors: {len(fatal_errors)}")

    if not robot_poses or any(not bottle_poses_map.get(n) for n in SAKURA_BOTTLE_NAMES):
        failures.append("Missing bottle or robot pose telemetry")
        return SakuraTrialReport(
            trial_index=trial_index,
            max_phase=max_phase,
            phase1_no_knockdown=False,
            phase1_all_lifted=False,
            phase1_passed=False,
            phase2_transport_distance_m=0.0,
            phase2_peak_speed_mps=0.0,
            phase2_all_retained=False,
            phase2_passed=False,
            phase3_all_independent=False,
            phase3_upright_count=0,
            phase3_in_slot_count=0,
            phase3_passed=False,
            bottles=(),
            sim_time_reached_s=sim_time_reached,
            timed_out=timed_out,
            fatal_errors=tuple(fatal_errors),
            failure_reasons=tuple(failures),
        )

    # Phase 2 robot transport distance and peak speed
    t_tr0 = timestamps.t_transport_start
    t_tr1 = timestamps.t_transport_check
    r_tr0 = _nearest_pose(robot_poses, t_tr0)
    r_tr1 = _nearest_pose(robot_poses, t_tr1)
    transport_dist = abs(r_tr1.x - r_tr0.x) if (r_tr0 and r_tr1 and max_phase >= 2) else 0.0

    peak_speed = 0.0
    if max_phase >= 2:
        tr_poses = [p for p in robot_poses if t_tr0 <= p.sim_time <= t_tr1]
        for p0, p1 in zip(tr_poses, tr_poses[1:]):
            dt = p1.sim_time - p0.sim_time
            if dt >= 1e-3:
                spd = math.hypot(p1.x - p0.x, p1.y - p0.y) / dt
                if spd > peak_speed:
                    peak_speed = spd

    slot_bounds = params.slot_inner_x_bounds
    slot_centers = params.slot_center_xs_m
    y_slot_min = params.common_zone_y_min_m
    y_slot_max = params.common_zone_y_max_m
    y_target = params.common_zone_center_y_m

    bottle_diags: list[BottleSlotDiagnostics] = []
    for idx, bname in enumerate(SAKURA_BOTTLE_NAMES):
        bposes = bottle_poses_map[bname]

        # Phase 1a: No knockdown during slide engage approach
        approach_poses = [
            p
            for p in bposes
            if timestamps.t_approach_start <= p.sim_time <= timestamps.t_approach_end
        ]
        approach_max_tilt = max(
            (bottle_tilt_deg(p.roll, p.pitch) for p in approach_poses),
            default=0.0,
        )

        # Phase 1b: Lifted height at pickup check
        p_pick = _nearest_pose(bposes, timestamps.t_pickup_check)
        pickup_z = p_pick.z if p_pick is not None else 0.0

        # Phase 2: Held height after transport & deceleration
        p_tr = _nearest_pose(bposes, timestamps.t_transport_check)
        transport_z = p_tr.z if (p_tr is not None and max_phase >= 2) else pickup_z

        # Phase 3a: Independence check (still held high after earlier slots were dropped & lifted)
        independent = True
        if max_phase >= 3:
            for prev_idx in range(idx):
                p_prev = _nearest_pose(bposes, timestamps.t_slot_after_lift[prev_idx])
                if p_prev is None or p_prev.z < params.lifted_min_z_m:
                    independent = False
                    break

        # Phase 3b: Landing max tilt & final placement check
        if max_phase >= 3:
            drop_t0 = timestamps.t_slot_drop_start[idx]
            landing_poses = [p for p in bposes if p.sim_time >= drop_t0]
            landing_max_tilt = max(
                (bottle_tilt_deg(p.roll, p.pitch) for p in landing_poses),
                default=0.0,
            )
        else:
            landing_max_tilt = 0.0

        p_final = bposes[-1]
        final_tilt = bottle_tilt_deg(p_final.roll, p_final.pitch)
        tx = slot_centers[idx]
        ty = y_target
        err_x_mm = (p_final.x - tx) * 1000.0
        err_y_mm = (p_final.y - ty) * 1000.0
        err_xy_mm = math.hypot(err_x_mm, err_y_mm)

        upright_grounded = (
            max_phase >= 3
            and p_final.z <= params.grounded_max_z_m
            and final_tilt <= params.upright_max_tilt_deg
        )
        sx0, sx1 = slot_bounds[idx]
        inside_slot = (
            max_phase >= 3
            and (sx0 + SAKURA_BODY_R_M) <= p_final.x <= (sx1 - SAKURA_BODY_R_M)
            and (y_slot_min + SAKURA_BODY_R_M) <= p_final.y <= (y_slot_max - SAKURA_BODY_R_M)
        )
        slot_passed = independent and upright_grounded and inside_slot

        bottle_diags.append(
            BottleSlotDiagnostics(
                slot_index=idx,
                bottle_name=bname,
                target_x_m=tx,
                target_y_m=ty,
                approach_max_tilt_deg=approach_max_tilt,
                pickup_lifted_z_m=pickup_z,
                transport_held_z_m=transport_z,
                independent_release=independent,
                landing_max_tilt_deg=landing_max_tilt,
                final_x_m=p_final.x,
                final_y_m=p_final.y,
                final_z_m=p_final.z,
                final_tilt_deg=final_tilt,
                pos_error_x_mm=err_x_mm,
                pos_error_y_mm=err_y_mm,
                pos_error_xy_mm=err_xy_mm,
                upright_grounded=upright_grounded,
                inside_slot_no_wood_contact=inside_slot,
                slot_passed=slot_passed,
            )
        )

    phase1_no_knockdown = all(
        b.approach_max_tilt_deg <= params.approach_max_tilt_deg for b in bottle_diags
    )
    phase1_all_lifted = all(b.pickup_lifted_z_m >= params.lifted_min_z_m for b in bottle_diags)
    phase1_passed = phase1_no_knockdown and phase1_all_lifted and not timed_out and not fatal_errors

    if not phase1_no_knockdown:
        tilts = ", ".join(f"b{b.slot_index}={b.approach_max_tilt_deg:.1f}deg" for b in bottle_diags)
        failures.append(f"Phase 1 approach knockdown/excessive tilt ({tilts})")
    if not phase1_all_lifted:
        zs = ", ".join(f"b{b.slot_index}={b.pickup_lifted_z_m*1000:.1f}mm" for b in bottle_diags)
        failures.append(f"Phase 1 lift failed ({zs} < {params.lifted_min_z_m*1000:.0f}mm)")

    phase2_all_retained = (
        max_phase >= 2
        and transport_dist >= 1.0
        and all(b.transport_held_z_m >= params.lifted_min_z_m for b in bottle_diags)
    )
    phase2_passed = phase1_passed and phase2_all_retained
    if max_phase >= 2 and not phase2_all_retained:
        zs = ", ".join(f"b{b.slot_index}={b.transport_held_z_m*1000:.1f}mm" for b in bottle_diags)
        failures.append(
            f"Phase 2 transport retention failed (dist={transport_dist:.2f}m, {zs})"
        )

    phase3_all_independent = max_phase >= 3 and all(b.independent_release for b in bottle_diags)
    phase3_upright_count = sum(1 for b in bottle_diags if b.upright_grounded)
    phase3_in_slot_count = sum(1 for b in bottle_diags if b.inside_slot_no_wood_contact)
    phase3_passed = (
        phase2_passed
        and phase3_all_independent
        and phase3_upright_count == 3
        and phase3_in_slot_count == 3
    )
    if max_phase >= 3:
        if not phase3_all_independent:
            bad = [b.slot_index for b in bottle_diags if not b.independent_release]
            failures.append(f"Phase 3 premature/coupled drop on slots {bad}")
        if phase3_upright_count < 3:
            bad = [
                f"b{b.slot_index}(z={b.final_z_m*1000:.1f}mm,tilt={b.final_tilt_deg:.1f}deg)"
                for b in bottle_diags
                if not b.upright_grounded
            ]
            failures.append(f"Phase 3 not upright/grounded: {', '.join(bad)}")
        if phase3_in_slot_count < 3:
            bad = [
                f"b{b.slot_index}(err={b.pos_error_xy_mm:.1f}mm)"
                for b in bottle_diags
                if not b.inside_slot_no_wood_contact
            ]
            failures.append(f"Phase 3 outside slot / wood contact: {', '.join(bad)}")

    return SakuraTrialReport(
        trial_index=trial_index,
        max_phase=max_phase,
        phase1_no_knockdown=phase1_no_knockdown,
        phase1_all_lifted=phase1_all_lifted,
        phase1_passed=phase1_passed,
        phase2_transport_distance_m=transport_dist,
        phase2_peak_speed_mps=peak_speed,
        phase2_all_retained=phase2_all_retained,
        phase2_passed=phase2_passed,
        phase3_all_independent=phase3_all_independent,
        phase3_upright_count=phase3_upright_count,
        phase3_in_slot_count=phase3_in_slot_count,
        phase3_passed=phase3_passed,
        bottles=tuple(bottle_diags),
        sim_time_reached_s=sim_time_reached,
        timed_out=timed_out,
        fatal_errors=tuple(fatal_errors),
        failure_reasons=tuple(failures),
    )


# =============================================================================
# Summary & Markdown/JSON Diagnostic Report Generation
# =============================================================================
def summarize_sakura_trials(
    trials: Sequence[SakuraTrialReport],
    params: SakuraHandParams,
) -> dict[str, Any]:
    """Aggregate multi-trial sakura hand results into a JSON-serializable quantitative report."""
    n = len(trials)
    p1_ok = sum(1 for t in trials if t.phase1_passed)
    p2_ok = sum(1 for t in trials if t.phase2_passed)
    p3_ok = sum(1 for t in trials if t.phase3_passed)
    indep_ok = sum(1 for t in trials if t.phase3_all_independent)

    all_bottles = [b for t in trials for b in t.bottles]
    total_bottles = len(all_bottles)
    upright_bottles = sum(1 for b in all_bottles if b.upright_grounded)
    in_slot_bottles = sum(1 for b in all_bottles if b.inside_slot_no_wood_contact)

    def _stats(vals: list[float]) -> dict[str, float]:
        if not vals:
            return {"mean": 0.0, "std": 0.0, "min": 0.0, "max": 0.0}
        return {
            "mean": round(statistics.mean(vals), 3),
            "std": round(statistics.stdev(vals), 3) if len(vals) > 1 else 0.0,
            "min": round(min(vals), 3),
            "max": round(max(vals), 3),
        }

    err_xys = [b.pos_error_xy_mm for b in all_bottles]
    landing_tilts = [b.landing_max_tilt_deg for b in all_bottles]
    final_tilts = [b.final_tilt_deg for b in all_bottles]

    return {
        "trial_count": n,
        "phase1_pass_count": p1_ok,
        "phase1_pass_rate": round(p1_ok / n, 4) if n > 0 else 0.0,
        "phase2_pass_count": p2_ok,
        "phase2_pass_rate": round(p2_ok / n, 4) if n > 0 else 0.0,
        "phase3_pass_count": p3_ok,
        "phase3_pass_rate": round(p3_ok / n, 4) if n > 0 else 0.0,
        "independence_pass_count": indep_ok,
        "independence_pass_rate": round(indep_ok / n, 4) if n > 0 else 0.0,
        "total_bottles": total_bottles,
        "upright_bottle_count": upright_bottles,
        "upright_bottle_rate": round(upright_bottles / total_bottles, 4) if total_bottles > 0 else 0.0,
        "in_slot_bottle_count": in_slot_bottles,
        "in_slot_bottle_rate": round(in_slot_bottles / total_bottles, 4) if total_bottles > 0 else 0.0,
        "pos_error_xy_mm": _stats(err_xys),
        "landing_max_tilt_deg": _stats(landing_tilts),
        "final_tilt_deg": _stats(final_tilts),
        "params": asdict(params),
        "trials": [asdict(t) for t in trials],
    }


def render_sakura_report_markdown(summary: Mapping[str, Any]) -> str:
    """Render a concise Markdown diagnostic report for CI Job Summary and artifacts."""
    n = int(summary["trial_count"])
    p1 = int(summary["phase1_pass_count"])
    p2 = int(summary["phase2_pass_count"])
    p3 = int(summary["phase3_pass_count"])
    indep = int(summary["independence_pass_count"])
    nb = int(summary["total_bottles"])
    up_b = int(summary["upright_bottle_count"])
    in_b = int(summary["in_slot_bottle_count"])
    params = summary["params"]

    lines = [
        "## Sakura 3-Bottle Neck-Hook Hand Gazebo Physics Report",
        "",
        f"- **Trials**: {n} | **Phase 1 (3-Bottle Pickup)**: {p1}/{n} | "
        f"**Phase 2 (Transport)**: {p2}/{n} | **Phase 3 (Individual Drop)**: {p3}/{n}",
        f"- **Independence**: {indep}/{n} trials | **Upright Grounded**: {up_b}/{nb} bottles | "
        f"**Inside Slot (No Wood Contact)**: {in_b}/{nb} bottles",
        f"- **Control Profile**: pickup_lift={params['pickup_lift_m']*1000:.0f} mm, "
        f"drop_lift={params['drop_lift_m']*1000:.0f} mm (~{max(0.0, (0.129 - params['drop_lift_m'])*1000):.0f} mm drop), "
        f"transport_v={params['transport_max_speed_mps']:.2f} m/s, "
        f"transport_a={params['transport_accel_mps2']:.2f} m/s²",
        "",
        "### Per-Trial Diagnostics",
        "| Trial | P1 | P2 | P3 | Indep | Upright | In Slot | Max Pos Err | Max Land Tilt | Final Max Tilt | Notes |",
        "| :---: | :---: | :---: | :---: | :---: | :---: | :---: | ---: | ---: | ---: | --- |",
    ]
    for t in summary["trials"]:
        bottles = t["bottles"]
        max_err = max((b["pos_error_xy_mm"] for b in bottles), default=0.0)
        max_ltilt = max((b["landing_max_tilt_deg"] for b in bottles), default=0.0)
        max_ftilt = max((b["final_tilt_deg"] for b in bottles), default=0.0)
        notes = "; ".join(t["failure_reasons"]) if t["failure_reasons"] else "OK"
        lines.append(
            f"| #{t['trial_index']} "
            f"| {'PASS' if t['phase1_passed'] else 'FAIL'} "
            f"| {'PASS' if t['phase2_passed'] else 'FAIL'} "
            f"| {'PASS' if t['phase3_passed'] else 'FAIL'} "
            f"| {'YES' if t['phase3_all_independent'] else 'NO'} "
            f"| {t['phase3_upright_count']}/3 "
            f"| {t['phase3_in_slot_count']}/3 "
            f"| {max_err:.1f} mm "
            f"| {max_ltilt:.1f}° "
            f"| {max_ftilt:.1f}° "
            f"| {notes} |"
        )

    pe = summary["pos_error_xy_mm"]
    lt = summary["landing_max_tilt_deg"]
    ft = summary["final_tilt_deg"]
    lines.extend(
        [
            "",
            "### Repeatability Statistics (All Placed Bottles)",
            "| Metric | Mean | Std | Min | Max |",
            "| --- | ---: | ---: | ---: | ---: |",
            f"| Slot Position Error XY (mm) | {pe['mean']:.1f} | {pe['std']:.1f} | {pe['min']:.1f} | {pe['max']:.1f} |",
            f"| Landing Max Tilt (deg) | {lt['mean']:.1f} | {lt['std']:.1f} | {lt['min']:.1f} | {lt['max']:.1f} |",
            f"| Final Rest Tilt (deg) | {ft['mean']:.1f} | {ft['std']:.1f} | {ft['min']:.1f} | {ft['max']:.1f} |",
            "",
        ]
    )
    return "\n".join(lines)


def write_sakura_diagnostic_reports(
    summary: Mapping[str, Any],
    output_dir: Path,
) -> tuple[Path, Path]:
    """Write `sakura_hand_report.json` and `sakura_hand_report.md` into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / "sakura_hand_report.json"
    md_path = output_dir / "sakura_hand_report.md"
    json_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    md_path.write_text(render_sakura_report_markdown(summary) + "\n", encoding="utf-8")
    return (json_path, md_path)


# =============================================================================
# Headless Gazebo Fortress Trial Runner (Requires Docker CI / ROS 2 / Ignition)
# =============================================================================
def _terminate_process(proc: subprocess.Popen[str] | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=4.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=3.0)


def _wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def run_sakura_hand_trial(
    params: SakuraHandParams,
    *,
    trial_index: int = 1,
    max_phase: int = 3,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    timeout_sec: float = 120.0,
    base_env: Mapping[str, str] | None = None,
    gui: bool = False,
    real_time_factor: float = 1.0,
) -> SakuraTrialReport:
    """Execute one Gazebo Fortress trial for the 3-bottle sakura hand."""
    if shutil.which("ign") is None:
        raise RuntimeError("Gazebo Fortress (`ign`) is not installed in this environment")

    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64

    robot_sdf = build_sakura_cad_robot_sdf(
        params,
        cad_build_dir=cad_build_dir,
        robot_pose_xyz=(0.0, 0.0, 0.002),
        base_env=base_env,
    )
    world_sdf_text = generate_sakura_test_world_sdf(
        robot_sdf,
        params,
        real_time_factor=real_time_factor,
    )
    timestamps = compute_sakura_phase_timestamps(params)

    with tempfile.TemporaryDirectory(prefix="harurobo_sakura_trial_") as tmpdir:
        world_path = Path(tmpdir) / "sakura_hand_test.sdf"
        world_path.write_text(world_sdf_text, encoding="utf-8")

        env = build_gazebo_env(world_path, base_env=base_env)
        unique_id = uuid.uuid4().hex[:8]
        env["IGN_PARTITION"] = f"harurobo_sakura_{unique_id}"
        domain_id = 30 + (int(unique_id[:4], 16) % 60)
        env["ROS_DOMAIN_ID"] = str(domain_id)
        os.environ["ROS_DOMAIN_ID"] = str(domain_id)

        bottle_poses_map: dict[str, list[ObjectPose]] = {n: [] for n in SAKURA_BOTTLE_NAMES}
        robot_poses: list[ObjectPose] = []
        joint_samples: list[SakuraJointSample] = []
        sim_time_reached = 0.0
        lock = threading.Lock()
        stop_event = threading.Event()

        bridge_cmd = [
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            f"{LIFT_CMD_TOPIC}@std_msgs/msg/Float64]ignition.msgs.Double",
            f"{SLIDE_CMD_TOPIC}@std_msgs/msg/Float64]ignition.msgs.Double",
            *(f"{t}@std_msgs/msg/Float64]ignition.msgs.Double" for t in FORK_CMD_TOPICS),
            f"{ROBOT_CMD_VEL_TOPIC}@geometry_msgs/msg/Twist]ignition.msgs.Twist",
        ]

        gz_cmd = ["ign", "gazebo", "-r", "-v", "2", str(world_path)]
        if not gui:
            gz_cmd.insert(2, "-s")

        with (
            tempfile.TemporaryFile(mode="w+", encoding="utf-8") as gz_log,
            tempfile.TemporaryFile(mode="w+", encoding="utf-8") as bridge_log,
        ):
            gz_proc = subprocess.Popen(
                gz_cmd,
                stdout=gz_log,
                stderr=subprocess.STDOUT,
                text=True,
                env=env,
            )
            bridge_proc = subprocess.Popen(
                bridge_cmd,
                stdout=bridge_log,
                stderr=subprocess.STDOUT,
                text=True,
                env=env,
            )
            pose_proc = subprocess.Popen(
                ["stdbuf", "-oL", "ign", "topic", "-e", "-t", DYNAMIC_POSE_TOPIC],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                env=env,
            )
            js_proc = subprocess.Popen(
                ["stdbuf", "-oL", "ign", "topic", "-e", "-t", JOINT_STATE_TOPIC],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                env=env,
            )

            def _pose_reader() -> None:
                nonlocal sim_time_reached
                parser = PoseVStreamParser()
                assert pose_proc.stdout is not None
                for raw_line in pose_proc.stdout:
                    if stop_event.is_set():
                        break
                    frame = parser.feed_line(raw_line)
                    if frame is None:
                        continue
                    with lock:
                        if frame.sim_time > sim_time_reached:
                            sim_time_reached = frame.sim_time
                        for bname in SAKURA_BOTTLE_NAMES:
                            if bname in frame.poses:
                                bottle_poses_map[bname].append(frame.poses[bname])
                        if ROBOT_MODEL_NAME in frame.poses:
                            robot_poses.append(frame.poses[ROBOT_MODEL_NAME])

            def _js_reader() -> None:
                nonlocal sim_time_reached
                parser = SakuraJointStreamParser()
                assert js_proc.stdout is not None
                for raw_line in js_proc.stdout:
                    if stop_event.is_set():
                        break
                    sample = parser.feed_line(raw_line)
                    if sample is None:
                        continue
                    with lock:
                        if sample.sim_time > sim_time_reached:
                            sim_time_reached = sample.sim_time
                        joint_samples.append(sample)

            pose_thread = threading.Thread(target=_pose_reader, daemon=True)
            js_thread = threading.Thread(target=_js_reader, daemon=True)
            pose_thread.start()
            js_thread.start()

            timed_out = False
            rclpy_inited = False
            node = None
            sim_t0: float | None = None
            try:
                if not rclpy.ok():
                    rclpy.init()
                    rclpy_inited = True
                node = rclpy.create_node(f"sakura_hand_ctrl_{unique_id}")
                pub_lift = node.create_publisher(Float64, LIFT_CMD_TOPIC, 10)
                pub_slide = node.create_publisher(Float64, SLIDE_CMD_TOPIC, 10)
                pub_forks = [node.create_publisher(Float64, t, 10) for t in FORK_CMD_TOPICS]
                pub_vel = node.create_publisher(Twist, ROBOT_CMD_VEL_TOPIC, 10)

                deadline = time.monotonic() + timeout_sec
                while True:
                    if gz_proc.poll() is not None:
                        break
                    if time.monotonic() >= deadline:
                        timed_out = True
                        break
                    with lock:
                        cur_sim_t = sim_time_reached
                        has_telemetry = (
                            len(robot_poses) > 0
                            and len(joint_samples) > 0
                            and all(len(bottle_poses_map[n]) > 0 for n in SAKURA_BOTTLE_NAMES)
                        )
                        cur_robot = robot_poses[-1] if robot_poses else None
                    bridge_ready = (
                        pub_lift.get_subscription_count() > 0
                        and pub_slide.get_subscription_count() > 0
                        and pub_vel.get_subscription_count() > 0
                        and all(pf.get_subscription_count() > 0 for pf in pub_forks)
                    )
                    if has_telemetry and bridge_ready and sim_t0 is None:
                        sim_t0 = cur_sim_t
                    if sim_t0 is not None and cur_robot is not None:
                        elapsed_sim = cur_sim_t - sim_t0
                        cmd = compute_sakura_command_profile(
                            elapsed_sim, params, max_phase=max_phase
                        )
                        # Feedforward + closed-loop base trajectory tracking (X, Y, Yaw)
                        vx_world = cmd.robot_ref_vx_mps + 3.0 * (cmd.robot_ref_x_m - cur_robot.x)
                        vy_world = 3.0 * (0.0 - cur_robot.y)
                        wz_cmd = 3.0 * _wrap_angle(0.0 - cur_robot.yaw)
                        vx_world = max(-0.90, min(0.90, vx_world))
                        vy_world = max(-0.25, min(0.25, vy_world))
                        wz_cmd = max(-0.50, min(0.50, wz_cmd))
                        # Deadband when holding still so robot stays rock steady during pickup/drop
                        if (
                            abs(cmd.robot_ref_vx_mps) < 1e-4
                            and abs(cmd.robot_ref_x_m - cur_robot.x) < 0.0015
                            and abs(cur_robot.y) < 0.0015
                            and abs(_wrap_angle(cur_robot.yaw)) < 0.005
                        ):
                            vx_world = 0.0
                            vy_world = 0.0
                            wz_cmd = 0.0
                        cy = math.cos(cur_robot.yaw)
                        sy = math.sin(cur_robot.yaw)
                        vx_body = cy * vx_world + sy * vy_world
                        vy_body = -sy * vx_world + cy * vy_world

                        pub_lift.publish(Float64(data=cmd.lift_m))
                        pub_slide.publish(Float64(data=cmd.slide_m))
                        for pf, fv in zip(pub_forks, cmd.forks_m):
                            pf.publish(Float64(data=fv))
                        tw = Twist()
                        tw.linear.x = vx_body
                        tw.linear.y = vy_body
                        tw.angular.z = wz_cmd
                        pub_vel.publish(tw)

                        if cmd.done:
                            break
                    time.sleep(0.01)
            finally:
                stop_event.set()
                if node is not None:
                    node.destroy_node()
                if rclpy_inited and rclpy.ok():
                    rclpy.shutdown()
                _terminate_process(pose_proc)
                _terminate_process(js_proc)
                _terminate_process(bridge_proc)
                _terminate_process(gz_proc)
                pose_thread.join(timeout=3.0)
                js_thread.join(timeout=3.0)
                gz_log.seek(0)
                gazebo_output = gz_log.read()

    fatal_errors = tuple(find_fatal_log_errors(gazebo_output))
    with lock:
        t_offset = sim_t0 if sim_t0 is not None else (robot_poses[0].sim_time if robot_poses else 0.0)
        rel_robot = [
            ObjectPose(
                sim_time=p.sim_time - t_offset,
                name=p.name,
                x=p.x,
                y=p.y,
                z=p.z,
                roll=p.roll,
                pitch=p.pitch,
                yaw=p.yaw,
            )
            for p in robot_poses
        ]
        rel_bottles: dict[str, list[ObjectPose]] = {
            bname: [
                ObjectPose(
                    sim_time=p.sim_time - t_offset,
                    name=p.name,
                    x=p.x,
                    y=p.y,
                    z=p.z,
                    roll=p.roll,
                    pitch=p.pitch,
                    yaw=p.yaw,
                )
                for p in poses
            ]
            for bname, poses in bottle_poses_map.items()
        }
        reached = sim_time_reached - t_offset

    return analyze_sakura_trial_telemetry(
        trial_index=trial_index,
        max_phase=max_phase,
        params=params,
        bottle_poses_map=rel_bottles,
        robot_poses=rel_robot,
        timestamps=timestamps,
        sim_time_reached=reached,
        timed_out=timed_out,
        fatal_errors=fatal_errors,
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run Gazebo Fortress physics verification for the 3-bottle sakura hand."
    )
    parser.add_argument("--trials", type=int, default=3, help="Number of consecutive trials")
    parser.add_argument("--max-phase", type=int, choices=(1, 2, 3), default=3)
    parser.add_argument("--gui", action="store_true", help="Launch Gazebo with GUI")
    parser.add_argument("--output-dir", type=Path, default=None, help="Directory for JSON/MD reports")
    args = parser.parse_args(argv)

    params = SakuraHandParams()
    trials = [
        run_sakura_hand_trial(
            params,
            trial_index=i,
            max_phase=args.max_phase,
            gui=args.gui,
        )
        for i in range(1, args.trials + 1)
    ]
    summary = summarize_sakura_trials(trials, params)
    print(render_sakura_report_markdown(summary))
    if args.output_dir is not None:
        write_sakura_diagnostic_reports(summary, args.output_dir)
    return 0 if summary["phase3_pass_count"] == args.trials else 1


if __name__ == "__main__":
    raise SystemExit(main())
