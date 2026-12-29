"""Gazebo Fortress physics verification controller & runner for the rear dice rotator.

Verifies Mechanism 3 (-X rear 3-axis wrist-roll dice rotation mechanism + rear camera:
Z-lift + X-axis wrist roll + symmetric parallel clamp paddles + `dice_camera_link`) from
`sim/robot/harurobo_cad.urdf.xacro` across 3 phases:

- Phase 1 (Grasp & Lift):
    From `stowed` (z >= 110 mm) with fully open paddles (201 mm inner width), approach a
    150 mm sponge dice centered in a 700 x 700 mm Dice Zone bordered by official 38 x 89 mm
    outer and center-boundary wood frames, lower Z to grasp height (pivot z = 75 mm),
    squeeze-grasp within URDF limits (>= 138 mm) without lightweight-link chatter, and lift
    to rotation height (dice center z >= 130 mm) without dropping or wood-frame contact.
- Phase 2 (Wrist X-Axis Roll ±90° / 180° & Soft Place):
    Rotate the lifted dice by +90°, -90°, or 180° about the wrist X-axis while maintaining
    floor clearance through the 45° / 135° lowest corner orientations, lower Z to soft-land
    and unload on the floor, open paddles, retract Z, and back clear so the dice rests flat
    on the target top face ("6") inside the 700 x 700 mm zone without wood-frame contact.
- Phase 3 (Camera-Based Pre-Approach Planner & Multi-Pose Repeatability):
    Given any of the 6 initial dice orientations observed by `dice_camera_link` (-X pitched
    30° downward), select the optimal open approach side (Area 1 West or Area 2 North) and
    single-shot wrist roll angle (0° / ±90° / 180°), execute consecutive Gazebo trials
    covering all non-trivial initial orientations (180°, +90°, -90°, and 90° orthogonal
    Area 2 approaches), verify Referee 20-point dice-change scoring, and emit JSON / Markdown
    diagnostic reports.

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
from typing import Any, Literal, Mapping, Sequence
import uuid
import xml.etree.ElementTree as ET

from cad import spec as cad_spec
from sim.controllers.herbicide_thrower import (
    CAD_URDF_XACRO,
    DEFAULT_CAD_BUILD_DIR,
    ROBOT_CMD_VEL_TOPIC,
    ROBOT_MODEL_NAME,
)
from sim.controllers.sakura_hand import (
    sample_trapezoid_move,
    trapezoid_move_duration,
)
from sim.eval.objects_runner import ObjectPose, PoseVStreamParser
from sim.eval.world_runner import build_gazebo_env, find_fatal_log_errors
from sim.referee.models import DiceState, RefereeConfig, RobotState, WorldSnapshot
from sim.referee.scorer import SCORE_DICE_CHANGED, evaluate_run
from sim.worlds.field_map import RED_DICE_ZONE, WOOD_HEIGHT_M, WOOD_WIDTH_M
from sim.worlds.objects_spec import (
    DICE_MASS_KG,
    DICE_MU,
    DICE_RESTITUTION,
    DICE_SIDE_M,
    box_inertia,
)

WORLD_NAME = "dice_rotator_test"
DICE_MODEL_NAME = "sponge_dice"

LIFT_JOINT_NAME = "dice_lift_joint"
WRIST_JOINT_NAME = "dice_wrist_roll_joint"
CLAMP_LEFT_JOINT_NAME = "dice_clamp_left_joint"
CLAMP_RIGHT_JOINT_NAME = "dice_clamp_right_joint"
ALL_ACTIVE_JOINTS: tuple[str, ...] = (
    LIFT_JOINT_NAME,
    WRIST_JOINT_NAME,
    CLAMP_LEFT_JOINT_NAME,
    CLAMP_RIGHT_JOINT_NAME,
)

LIFT_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{LIFT_JOINT_NAME}/cmd_pos"
WRIST_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{WRIST_JOINT_NAME}/cmd_pos"
CLAMP_LEFT_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{CLAMP_LEFT_JOINT_NAME}/cmd_pos"
CLAMP_RIGHT_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{CLAMP_RIGHT_JOINT_NAME}/cmd_pos"
JOINT_STATE_TOPIC = f"/world/{WORLD_NAME}/model/{ROBOT_MODEL_NAME}/joint_state"
DYNAMIC_POSE_TOPIC = f"/world/{WORLD_NAME}/dynamic_pose/info"

ApproachDirection = Literal["area1_west", "area2_north"]

# =============================================================================
# Nominal Robot-Frame Geometry Derived from `cad/spec.py`
# =============================================================================
DICE_ZONE_SIZE_M: float = 0.700  # Official 700 x 700 mm inner Dice Zone
DICE_ZONE_HALF_M: float = DICE_ZONE_SIZE_M / 2.0  # 0.350 m
DICE_REST_Z_M: float = DICE_SIDE_M / 2.0  # 0.075 m

DICE_STOWED_PIVOT_Z_M: float = cad_spec.DICE_STOWED_PIVOT_Z_MM * 1e-3  # 0.185 m
DICE_GRASP_PIVOT_Z_M: float = cad_spec.DICE_GRASP_PIVOT_Z_MM * 1e-3  # 0.075 m
DICE_ROTATE_PIVOT_Z_M: float = cad_spec.DICE_ROTATE_PIVOT_Z_MM * 1e-3  # 0.145 m
DICE_Z_LIFT_LOWER_M: float = -cad_spec.DICE_Z_STROKE_MAX_MM * 1e-3  # -0.115 m
DICE_Z_LIFT_UPPER_M: float = 0.0

DICE_CLAMP_NOMINAL_WIDTH_M: float = cad_spec.DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM * 1e-3  # 0.151 m
DICE_CLAMP_SQUEEZE_MIN_WIDTH_M: float = cad_spec.DICE_CLAMP_SQUEEZE_MIN_WIDTH_MM * 1e-3  # 0.138 m
DICE_CLAMP_OPEN_WIDTH_M: float = cad_spec.DICE_CLAMP_OPEN_WIDTH_MM * 1e-3  # 0.201 m
DICE_CLAMP_LOWER_M: float = cad_spec.DICE_CLAMP_STROKE_LOWER_MM * 1e-3  # -0.0065 m
DICE_CLAMP_UPPER_M: float = cad_spec.DICE_CLAMP_STROKE_UPPER_MM * 1e-3  # +0.0250 m

DICE_WRIST_ROLL_MIN_RAD: float = math.radians(cad_spec.DICE_WRIST_ROLL_MIN_DEG)
DICE_WRIST_ROLL_MAX_RAD: float = math.radians(cad_spec.DICE_WRIST_ROLL_MAX_DEG)

# Robot center-to-dice center horizontal offset along robot -X (0.332 m)
DICE_CUBE_CENTER_OFFSET_M: float = abs(cad_spec.DICE_CUBE_CENTER_X_MM) * 1e-3  # 0.332 m
LOWER_FRAME_HALF_XY_M: float = cad_spec.LOWER_FRAME_OUTER_XY_MM * 1e-3 / 2.0  # 0.226 m

# Rear camera pose in robot frame (-X pitched 30 deg downward)
DICE_CAMERA_X_M: float = cad_spec.DICE_CAMERA_X_MM * 1e-3  # -0.246 m
DICE_CAMERA_Z_M: float = cad_spec.DICE_CAMERA_Z_MM * 1e-3  # 0.330 m
DICE_CAMERA_PITCH_DOWN_DEG: float = cad_spec.DICE_CAMERA_PITCH_DOWN_DEG  # 30.0 deg

# Standard opposite-sum-7 right-handed dice face local unit normals:
#   +Z = 1, -Z = 6, +X = 2, -X = 5, +Y = 3, -Y = 4
DICE_FACE_LOCAL_NORMALS: dict[int, tuple[float, float, float]] = {
    1: (0.0, 0.0, 1.0),
    6: (0.0, 0.0, -1.0),
    2: (1.0, 0.0, 0.0),
    5: (-1.0, 0.0, 0.0),
    3: (0.0, 1.0, 0.0),
    4: (0.0, -1.0, 0.0),
}

# Standard initial dice orientations (roll, pitch, yaw in radians) for verification:
# Maps a descriptive scenario label -> (roll_rad, pitch_rad, yaw_rad).
STANDARD_DICE_SCENARIOS: dict[str, tuple[float, float, float]] = {
    "top1_bottom6_180": (0.0, 0.0, 0.0),  # Top=1, 6 at -Z -> Area1 West, +180 deg
    "top6_already_0": (math.pi, 0.0, 0.0),  # Top=6, 6 at +Z -> Area1 West, 0 deg
    "face6_minus_y_plus90": (-math.pi / 2.0, 0.0, 0.0),  # 6 at -Y -> Area1 West, +90 deg
    "face6_plus_y_minus90": (math.pi / 2.0, 0.0, 0.0),  # 6 at +Y -> Area1 West, -90 deg
    "face6_minus_x_area2_plus90": (0.0, math.pi / 2.0, 0.0),  # 6 at -X -> Area2 North, +90 deg
    "face6_plus_x_area2_minus90": (0.0, -math.pi / 2.0, 0.0),  # 6 at +X -> Area2 North, -90 deg
}

# Default 5-trial Phase 3 repeatability suite covering all non-trivial initial orientations:
# 180 deg flip, +90 deg, -90 deg, and both 90 deg orthogonal Area 2 approaches.
PHASE3_SCENARIO_NAMES: tuple[str, ...] = (
    "top1_bottom6_180",
    "face6_minus_y_plus90",
    "face6_plus_y_minus90",
    "face6_minus_x_area2_plus90",
    "face6_plus_x_area2_minus90",
)


# =============================================================================
# Tunable Control & Physics Parameters (logged in every diagnostic report)
# =============================================================================
@dataclass(frozen=True)
class DiceRotatorParams:
    """Tunable joint, PID, timing, and evaluation parameters for dice rotator tests."""

    # Joint physical limits & dynamics
    lift_effort_n: float = 40.0
    lift_velocity_mps: float = 0.40
    lift_damping: float = 3.0
    lift_friction: float = 0.10

    wrist_effort_nm: float = 10.0
    wrist_velocity_rps: float = 4.0
    wrist_damping: float = 0.15
    wrist_friction: float = 0.02

    # Lightweight clamp paddles (~41 g each): moderate effort cap + overdamped D gain
    # prevents contact chatter against the rigid 150 mm dice box in DART.
    clamp_effort_n: float = 8.0
    clamp_velocity_mps: float = 0.40
    clamp_damping: float = 1.0
    clamp_friction: float = 0.05

    # JointPositionController PID gains
    # Lift supports ~0.64 kg (~6.3 N) against gravity -> integral term removes steady-state sag
    lift_p_gain: float = 800.0
    lift_i_gain: float = 120.0
    lift_i_max: float = 15.0
    lift_d_gain: float = 50.0

    # Wrist roll (~0.003 kg*m^2 with dice)
    wrist_p_gain: float = 12.0
    wrist_i_gain: float = 0.5
    wrist_i_max: float = 2.0
    wrist_d_gain: float = 1.2

    # Parallel clamp paddles (~0.041 kg each): p=1200, d=18.0 -> overdamped (zeta > 1.2);
    # at clamp_squeeze_m=-0.0040 (3.5 mm past contact at -0.0005), steady normal force ~4.2 N/side
    # -> max static friction >= 2 * 0.70 * 4.2 = 5.9 N (> 5x dice weight 0.98 N).
    clamp_p_gain: float = 1200.0
    clamp_i_gain: float = 0.0
    clamp_d_gain: float = 18.0

    # Key joint setpoints
    stowed_lift_m: float = 0.000  # pivot z = 185 mm (all dice parts >= 110 mm)
    rotate_lift_m: float = -0.040  # pivot z = 145 mm (45 deg corner z_min = 38.9 mm)
    grasp_lift_m: float = -0.110  # pivot z = 75 mm (matches resting 150 mm dice center)
    # For ±90 deg rolls, paddles lie above/below the dice; tilt back to ±58 deg at pivot_z=122 mm
    # (dice lowest corner z=18.7 mm, opened lower paddle bottom z=4.5 mm) so opening + horizontal
    # retreat drops the dice onto its target face '6' without the lower paddle scooping it up.
    orthogonal_place_lift_m: float = -0.063  # pivot z = 122 mm
    orthogonal_release_roll_deg: float = 58.0
    clamp_nominal_m: float = 0.000  # inner width 151 mm
    clamp_open_m: float = 0.025  # inner width 201 mm (full open, +25.5 mm/side clearance)
    clamp_squeeze_m: float = -0.0040  # inner width 143 mm (within URDF lower limit 138 mm)

    # Pre-approach standoff & post-release retreat distances (meters)
    approach_standoff_m: float = 0.250
    retreat_distance_m: float = 0.220
    approach_max_speed_mps: float = 0.35
    approach_accel_mps2: float = 0.80

    # Motion timing (seconds)
    settle_sec: float = 0.30
    open_clamp_sec: float = 0.25
    approach_settle_sec: float = 0.20
    lower_to_grasp_sec: float = 0.35
    grasp_close_sec: float = 0.35
    grasp_settle_sec: float = 0.20
    lift_to_rotate_sec: float = 0.40
    lift_hold_sec: float = 0.25
    wrist_rotate_speed_rps: float = 1.80  # ~0.87 s for 90 deg, ~1.75 s for 180 deg
    wrist_rotate_min_sec: float = 0.35
    rotate_settle_sec: float = 0.25
    lower_to_place_sec: float = 0.45
    place_settle_sec: float = 0.20
    release_open_sec: float = 0.20
    release_settle_sec: float = 0.10
    retreat_lift_sec: float = 0.35
    final_observe_sec: float = 0.70

    # Evaluation thresholds
    approach_max_displacement_m: float = 0.030
    lifted_min_center_z_m: float = 0.130  # Issue #35: dice center z >= 130 mm
    rotate_min_floor_clearance_m: float = 0.015  # Must stay strictly above floor during 45/135 deg
    final_max_tilt_deg: float = 8.0  # Strict flat-grounding check (Referee allows 15 deg)
    final_z_tol_m: float = 0.015
    static_max_linear_speed_mps: float = 0.05
    static_max_angular_speed_rps: float = 0.20
    camera_half_fov_deg: float = 30.0

    # Realistic sponge dice physical properties (from objects_spec.py; no cheat values)
    dice_side_m: float = DICE_SIDE_M  # 0.150 m
    dice_mass_kg: float = DICE_MASS_KG  # 0.100 kg
    dice_mu: float = DICE_MU  # 0.70
    dice_restitution: float = DICE_RESTITUTION  # 0.10

    # Physics step size (1 ms is stable for prismatic clamp contact and fast in CI)
    physics_step_sec: float = 0.001

    @property
    def clamp_squeeze_inner_width_mm(self) -> float:
        return (DICE_CLAMP_NOMINAL_WIDTH_M + 2.0 * self.clamp_squeeze_m) * 1000.0

    @property
    def clamp_open_inner_width_mm(self) -> float:
        return (DICE_CLAMP_NOMINAL_WIDTH_M + 2.0 * self.clamp_open_m) * 1000.0


# =============================================================================
# 3D Rotation, Dice Face Orientation, and Pre-Approach Camera Planner
# =============================================================================
def _wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def rpy_to_rot_matrix(
    roll: float, pitch: float, yaw: float
) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    """Return 3x3 rotation matrix R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _mat_vec(
    R: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
    v: tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
        R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
        R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
    )


def dice_face_world_normals(
    roll: float, pitch: float, yaw: float
) -> dict[int, tuple[float, float, float]]:
    """Compute world-frame outward unit normals for all 6 dice faces."""
    R = rpy_to_rot_matrix(roll, pitch, yaw)
    return {face: _mat_vec(R, n_loc) for face, n_loc in DICE_FACE_LOCAL_NORMALS.items()}


def dice_top_face_and_tilt_deg(roll: float, pitch: float, yaw: float) -> tuple[int, float]:
    """Return (top_face_number, tilt_from_vertical_deg) from world-frame dice RPY."""
    normals = dice_face_world_normals(roll, pitch, yaw)
    top_face = max(normals, key=lambda f: normals[f][2])
    cos_tilt = max(-1.0, min(1.0, normals[top_face][2]))
    return (top_face, math.degrees(math.acos(cos_tilt)))


def dice_min_corner_z_m(
    z_center: float,
    roll: float,
    pitch: float,
    yaw: float,
    side_m: float = DICE_SIDE_M,
) -> float:
    """Return exact lowest Z coordinate among all 8 corners of the rotated dice cube."""
    R = rpy_to_rot_matrix(roll, pitch, yaw)
    half = 0.5 * side_m
    half_z_extent = half * (abs(R[2][0]) + abs(R[2][1]) + abs(R[2][2]))
    return z_center - half_z_extent


def dice_xy_bounds(
    x_center: float,
    y_center: float,
    roll: float,
    pitch: float,
    yaw: float,
    side_m: float = DICE_SIDE_M,
) -> tuple[float, float, float, float]:
    """Return exact world-frame (min_x, max_x, min_y, max_y) of the rotated dice cube."""
    R = rpy_to_rot_matrix(roll, pitch, yaw)
    half = 0.5 * side_m
    half_x = half * (abs(R[0][0]) + abs(R[0][1]) + abs(R[0][2]))
    half_y = half * (abs(R[1][0]) + abs(R[1][1]) + abs(R[1][2]))
    return (x_center - half_x, x_center + half_x, y_center - half_y, y_center + half_y)


def apply_wrist_roll_to_face_normal(
    normal_world: tuple[float, float, float],
    robot_yaw_rad: float,
    wrist_roll_rad: float,
) -> tuple[float, float, float]:
    """Rotate a world-frame unit normal by `wrist_roll_rad` about robot local +X axis."""
    cy, sy = math.cos(robot_yaw_rad), math.sin(robot_yaw_rad)
    # World -> robot local (R_z(-yaw))
    nx = cy * normal_world[0] + sy * normal_world[1]
    ny = -sy * normal_world[0] + cy * normal_world[1]
    nz = normal_world[2]
    # Rotate about robot +X by wrist_roll_rad
    cr, sr = math.cos(wrist_roll_rad), math.sin(wrist_roll_rad)
    rx = nx
    ry = ny * cr - nz * sr
    rz = ny * sr + nz * cr
    # Robot local -> world (R_z(+yaw))
    return (cy * rx - sy * ry, sy * rx + cy * ry, rz)


def approach_robot_yaw_rad(approach: ApproachDirection) -> float:
    """Return robot world yaw (rad) so rear (-X) dice mechanism faces the dice center.

    Dice Zone (700 x 700 mm centered at origin) has wood frames on East (+X) and South (-Y):
    - `area1_west`: robot approaches from West (-X), rear (-X) points +X -> yaw = pi
    - `area2_north`: robot approaches from North (+Y), rear (-X) points -Y -> yaw = +pi/2
    """
    if approach == "area1_west":
        return math.pi
    if approach == "area2_north":
        return 0.5 * math.pi
    raise ValueError(f"Unknown approach direction: {approach!r}")


def approach_robot_xy(
    approach: ApproachDirection,
    distance_from_dice_m: float,
    dice_xy: tuple[float, float] = (0.0, 0.0),
) -> tuple[float, float]:
    """Compute robot world (x, y) positioned along the open approach axis from `dice_xy`."""
    yaw = approach_robot_yaw_rad(approach)
    # Robot +X points away from the dice along (cos(yaw), sin(yaw))
    return (
        dice_xy[0] + distance_from_dice_m * math.cos(yaw),
        dice_xy[1] + distance_from_dice_m * math.sin(yaw),
    )


def evaluate_rear_camera_visibility(
    standoff_m: float,
    params: DiceRotatorParams,
) -> tuple[float, bool]:
    """Return (elevation_offset_from_optical_axis_deg, in_fov) for `dice_camera_link`."""
    dice_x_robot = -(DICE_CUBE_CENTER_OFFSET_M + standoff_m)
    dx_rear = DICE_CAMERA_X_M - dice_x_robot  # Positive distance along camera -X look direction
    dz_down = DICE_CAMERA_Z_M - DICE_REST_Z_M
    sight_pitch_down_deg = math.degrees(math.atan2(dz_down, max(1e-6, dx_rear)))
    err_deg = abs(sight_pitch_down_deg - DICE_CAMERA_PITCH_DOWN_DEG)
    return (err_deg, err_deg <= params.camera_half_fov_deg)


@dataclass(frozen=True)
class DiceActionPlan:
    """Single-shot approach direction & wrist roll plan derived from pre-approach dice pose."""

    scenario_name: str
    approach_direction: ApproachDirection
    robot_yaw_rad: float
    target_roll_rad: float
    target_roll_deg: float
    initial_top_face: int
    target_face: int
    needs_rotation: bool
    camera_elevation_err_deg: float
    camera_in_fov: bool
    standoff_robot_xy: tuple[float, float]
    grasp_robot_xy: tuple[float, float]
    retreat_robot_xy: tuple[float, float]


def plan_dice_rotation(
    dice_roll: float,
    dice_pitch: float,
    dice_yaw: float,
    *,
    target_face: int = 6,
    preferred_approach: ApproachDirection = "area1_west",
    dice_xy: tuple[float, float] = (0.0, 0.0),
    params: DiceRotatorParams | None = None,
    scenario_name: str = "custom",
) -> DiceActionPlan:
    """Plan optimal open approach direction and single-shot X-axis wrist roll angle.

    Handles all 6 initial dice orientations (and arbitrary yaw multiples of 90°):
    - If `target_face` is already on top (+Z): `target_roll_deg = 0.0`, `needs_rotation = False`.
    - If `target_face` lies in the Y-Z plane of `preferred_approach` (`|nx_robot| < 0.5`):
      uses `preferred_approach` with `q_roll = atan2(ny_robot, nz_robot)` (±90° or +180°).
    - If `target_face` lies along ±X of `preferred_approach` (`|nx_robot| >= 0.5`):
      automatically switches to the 90° orthogonal open approach (`area2_north` <-> `area1_west`)
      so a single ±90° wrist roll brings `target_face` to +Z.
    """
    if not (1 <= target_face <= 6):
        raise ValueError(f"target_face must be in 1..6, got {target_face}")
    cfg = params or DiceRotatorParams()
    initial_top, _ = dice_top_face_and_tilt_deg(dice_roll, dice_pitch, dice_yaw)
    n_target_world = dice_face_world_normals(dice_roll, dice_pitch, dice_yaw)[target_face]

    alt_approach: ApproachDirection = (
        "area2_north" if preferred_approach == "area1_west" else "area1_west"
    )
    candidates: tuple[ApproachDirection, ApproachDirection] = (preferred_approach, alt_approach)

    chosen_approach: ApproachDirection = preferred_approach
    chosen_roll_rad = 0.0

    for cand in candidates:
        yaw = approach_robot_yaw_rad(cand)
        cy, sy = math.cos(yaw), math.sin(yaw)
        nx = cy * n_target_world[0] + sy * n_target_world[1]
        ny = -sy * n_target_world[0] + cy * n_target_world[1]
        nz = n_target_world[2]
        if abs(nx) < 0.5:
            chosen_approach = cand
            if nz > 0.9:
                chosen_roll_rad = 0.0
            elif nz < -0.9:
                chosen_roll_rad = math.pi
            else:
                chosen_roll_rad = math.atan2(ny, nz)
            break

    # Snap near-cardinal angles cleanly to exact 0 / ±90 / +180 deg
    roll_deg = math.degrees(chosen_roll_rad)
    for cardinal in (-90.0, 0.0, 90.0, 180.0):
        if abs(roll_deg - cardinal) < 1.0:
            roll_deg = cardinal
            chosen_roll_rad = math.radians(cardinal)
            break
    if abs(roll_deg + 180.0) < 1.0:
        roll_deg = 180.0
        chosen_roll_rad = math.pi

    robot_yaw = approach_robot_yaw_rad(chosen_approach)
    cam_err_deg, cam_in_fov = evaluate_rear_camera_visibility(cfg.approach_standoff_m, cfg)

    return DiceActionPlan(
        scenario_name=scenario_name,
        approach_direction=chosen_approach,
        robot_yaw_rad=robot_yaw,
        target_roll_rad=chosen_roll_rad,
        target_roll_deg=roll_deg,
        initial_top_face=initial_top,
        target_face=target_face,
        needs_rotation=abs(roll_deg) > 1.0,
        camera_elevation_err_deg=cam_err_deg,
        camera_in_fov=cam_in_fov,
        standoff_robot_xy=approach_robot_xy(
            chosen_approach, DICE_CUBE_CENTER_OFFSET_M + cfg.approach_standoff_m, dice_xy
        ),
        grasp_robot_xy=approach_robot_xy(chosen_approach, DICE_CUBE_CENTER_OFFSET_M, dice_xy),
        retreat_robot_xy=approach_robot_xy(
            chosen_approach, DICE_CUBE_CENTER_OFFSET_M + cfg.retreat_distance_m, dice_xy
        ),
    )


# =============================================================================
# Trajectory Profile & Phase Timestamps
# =============================================================================
def _lerp(a: float, b: float, frac: float) -> float:
    f = min(1.0, max(0.0, frac))
    return a + (b - a) * f


def _smoothstep(a: float, b: float, frac: float) -> float:
    f = min(1.0, max(0.0, frac))
    s = 0.5 * (1.0 - math.cos(math.pi * f))
    return a + (b - a) * s


@dataclass(frozen=True)
class DicePhaseTimestamps:
    """Deterministic simulation timestamps (s) for Phase 1 / 2 / 3 checkpoints."""

    t_approach_start: float
    t_approach_end: float
    t_grasp_end: float
    t_lift_check: float
    t_rotate_start: float
    t_rotate_end: float
    t_place_end: float
    t_release_end: float
    t_end_phase1: float
    t_end_phase2: float


def compute_dice_rotate_duration(target_roll_rad: float, params: DiceRotatorParams) -> float:
    """Compute smooth wrist rotation duration (s) proportional to roll angle."""
    return max(
        params.wrist_rotate_min_sec,
        abs(target_roll_rad) / max(1e-3, params.wrist_rotate_speed_rps),
    )


def compute_dice_phase_timestamps(
    plan: DiceActionPlan,
    params: DiceRotatorParams,
) -> DicePhaseTimestamps:
    """Compute exact simulation timestamps for Grasp/Lift (Phase 1) and Rotate/Place (Phase 2/3)."""
    dur_approach = trapezoid_move_duration(
        params.approach_standoff_m,
        params.approach_max_speed_mps,
        params.approach_accel_mps2,
    )
    dur_rotate = compute_dice_rotate_duration(plan.target_roll_rad, params)
    dur_retreat = trapezoid_move_duration(
        params.retreat_distance_m,
        params.approach_max_speed_mps,
        params.approach_accel_mps2,
    )

    t = params.settle_sec
    t += params.open_clamp_sec
    t_approach_start = t
    t += dur_approach
    t_approach_end = t
    t += params.approach_settle_sec
    t += params.lower_to_grasp_sec
    t += params.grasp_close_sec
    t_grasp_end = t
    t += params.grasp_settle_sec
    t += params.lift_to_rotate_sec
    t += params.lift_hold_sec
    t_lift_check = t
    t_end_phase1 = t

    t_rotate_start = t
    t += dur_rotate
    t_rotate_end = t
    t += params.rotate_settle_sec
    t += params.lower_to_place_sec
    t_place_end = t
    t += params.place_settle_sec
    t += params.release_open_sec
    t_release_end = t
    t += params.release_settle_sec
    t += params.retreat_lift_sec
    t += dur_retreat
    t += params.final_observe_sec

    return DicePhaseTimestamps(
        t_approach_start=t_approach_start,
        t_approach_end=t_approach_end,
        t_grasp_end=t_grasp_end,
        t_lift_check=t_lift_check,
        t_rotate_start=t_rotate_start,
        t_rotate_end=t_rotate_end,
        t_place_end=t_place_end,
        t_release_end=t_release_end,
        t_end_phase1=t_end_phase1,
        t_end_phase2=t,
    )


@dataclass(frozen=True)
class DiceCommandSetpoint:
    """Instantaneous command setpoints for the 4 dice joints and robot world pose."""

    lift_m: float
    wrist_roll_rad: float
    clamp_m: float
    robot_ref_x_m: float
    robot_ref_y_m: float
    robot_ref_vx_mps: float
    robot_ref_vy_mps: float
    robot_ref_yaw_rad: float
    done: bool


def compute_dice_command_profile(
    sim_t: float,
    plan: DiceActionPlan,
    params: DiceRotatorParams,
    *,
    max_phase: int = 3,
) -> DiceCommandSetpoint:
    """Compute time-indexed joint positions and robot base trajectory for Phases 1..max_phase."""
    if max_phase not in (1, 2, 3):
        raise ValueError(f"max_phase must be 1, 2, or 3, got {max_phase}")

    yaw = plan.robot_yaw_rad
    ux, uy = math.cos(yaw), math.sin(yaw)
    x_stand, y_stand = plan.standoff_robot_xy
    x_grasp, y_grasp = plan.grasp_robot_xy
    x_retreat, y_retreat = plan.retreat_robot_xy

    def _sp(
        lift: float,
        roll: float,
        clamp: float,
        rx: float,
        ry: float,
        vx: float = 0.0,
        vy: float = 0.0,
        done: bool = False,
    ) -> DiceCommandSetpoint:
        return DiceCommandSetpoint(lift, roll, clamp, rx, ry, vx, vy, yaw, done)

    # --- Phase 1: Settle -> Open Clamp -> Approach -> Lower -> Squeeze -> Lift -> Hold ---
    t = 0.0
    t_next = t + params.settle_sec
    if sim_t < t_next:
        return _sp(params.stowed_lift_m, 0.0, params.clamp_nominal_m, x_stand, y_stand)
    t = t_next

    t_next = t + params.open_clamp_sec
    if sim_t < t_next:
        c = _lerp(params.clamp_nominal_m, params.clamp_open_m, (sim_t - t) / max(1e-4, params.open_clamp_sec))
        return _sp(params.stowed_lift_m, 0.0, c, x_stand, y_stand)
    t = t_next

    dur_approach = trapezoid_move_duration(
        params.approach_standoff_m,
        params.approach_max_speed_mps,
        params.approach_accel_mps2,
    )
    t_next = t + dur_approach
    if sim_t < t_next:
        s, v = sample_trapezoid_move(
            sim_t - t,
            params.approach_standoff_m,
            0.0,
            params.approach_max_speed_mps,
            params.approach_accel_mps2,
        )
        rx = x_grasp + s * ux
        ry = y_grasp + s * uy
        return _sp(params.stowed_lift_m, 0.0, params.clamp_open_m, rx, ry, v * ux, v * uy)
    t = t_next

    t_next = t + params.approach_settle_sec
    if sim_t < t_next:
        return _sp(params.stowed_lift_m, 0.0, params.clamp_open_m, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.lower_to_grasp_sec
    if sim_t < t_next:
        z = _lerp(params.stowed_lift_m, params.grasp_lift_m, (sim_t - t) / max(1e-4, params.lower_to_grasp_sec))
        return _sp(z, 0.0, params.clamp_open_m, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.grasp_close_sec
    if sim_t < t_next:
        c = _lerp(params.clamp_open_m, params.clamp_squeeze_m, (sim_t - t) / max(1e-4, params.grasp_close_sec))
        return _sp(params.grasp_lift_m, 0.0, c, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.grasp_settle_sec
    if sim_t < t_next:
        return _sp(params.grasp_lift_m, 0.0, params.clamp_squeeze_m, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.lift_to_rotate_sec
    if sim_t < t_next:
        z = _lerp(params.grasp_lift_m, params.rotate_lift_m, (sim_t - t) / max(1e-4, params.lift_to_rotate_sec))
        return _sp(z, 0.0, params.clamp_squeeze_m, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.lift_hold_sec
    if sim_t < t_next:
        return _sp(params.rotate_lift_m, 0.0, params.clamp_squeeze_m, x_grasp, y_grasp)
    t = t_next

    if max_phase == 1:
        return _sp(params.rotate_lift_m, 0.0, params.clamp_squeeze_m, x_grasp, y_grasp, done=True)

    # --- Phase 2 & 3: Wrist X-Axis Roll -> Soft Place -> Open -> Back Clear -> Lift Retreat ---
    dur_rotate = compute_dice_rotate_duration(plan.target_roll_rad, params)
    t_next = t + dur_rotate
    if sim_t < t_next:
        roll = _smoothstep(0.0, plan.target_roll_rad, (sim_t - t) / max(1e-4, dur_rotate))
        return _sp(params.rotate_lift_m, roll, params.clamp_squeeze_m, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.rotate_settle_sec
    if sim_t < t_next:
        return _sp(params.rotate_lift_m, plan.target_roll_rad, params.clamp_squeeze_m, x_grasp, y_grasp)
    t = t_next

    is_orthogonal_roll = abs(abs(plan.target_roll_deg) - 90.0) < 10.0
    place_lift_m = params.orthogonal_place_lift_m if is_orthogonal_roll else params.grasp_lift_m
    place_roll_rad = (
        math.copysign(math.radians(params.orthogonal_release_roll_deg), plan.target_roll_rad)
        if is_orthogonal_roll
        else plan.target_roll_rad
    )

    t_next = t + params.lower_to_place_sec
    if sim_t < t_next:
        frac = (sim_t - t) / max(1e-4, params.lower_to_place_sec)
        z = _lerp(params.rotate_lift_m, place_lift_m, frac)
        roll = _smoothstep(plan.target_roll_rad, place_roll_rad, frac)
        return _sp(z, roll, params.clamp_squeeze_m, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.place_settle_sec
    if sim_t < t_next:
        return _sp(place_lift_m, place_roll_rad, params.clamp_squeeze_m, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.release_open_sec
    if sim_t < t_next:
        c = _lerp(params.clamp_squeeze_m, params.clamp_open_m, (sim_t - t) / max(1e-4, params.release_open_sec))
        return _sp(place_lift_m, place_roll_rad, c, x_grasp, y_grasp)
    t = t_next

    t_next = t + params.release_settle_sec
    if sim_t < t_next:
        return _sp(place_lift_m, place_roll_rad, params.clamp_open_m, x_grasp, y_grasp)
    t = t_next

    # Back horizontally clear of the dice BEFORE lifting Z so an orthogonal lower paddle never scoops it
    dur_retreat = trapezoid_move_duration(
        params.retreat_distance_m,
        params.approach_max_speed_mps,
        params.approach_accel_mps2,
    )
    t_next = t + dur_retreat
    if sim_t < t_next:
        s, v = sample_trapezoid_move(
            sim_t - t,
            0.0,
            params.retreat_distance_m,
            params.approach_max_speed_mps,
            params.approach_accel_mps2,
        )
        rx = x_grasp + s * ux
        ry = y_grasp + s * uy
        return _sp(place_lift_m, place_roll_rad, params.clamp_open_m, rx, ry, v * ux, v * uy)
    t = t_next

    t_next = t + params.retreat_lift_sec
    if sim_t < t_next:
        z = _lerp(place_lift_m, params.stowed_lift_m, (sim_t - t) / max(1e-4, params.retreat_lift_sec))
        return _sp(z, place_roll_rad, params.clamp_open_m, x_retreat, y_retreat)
    t = t_next

    t_next = t + params.final_observe_sec
    if sim_t < t_next:
        return _sp(params.stowed_lift_m, place_roll_rad, params.clamp_open_m, x_retreat, y_retreat)

    return _sp(params.stowed_lift_m, place_roll_rad, params.clamp_open_m, x_retreat, y_retreat, done=True)


# =============================================================================
# Sponge Dice SDF, Plugin Injection, and Test World Builder
# =============================================================================
def render_sponge_dice_sdf(
    name: str,
    x: float,
    y: float,
    z: float,
    roll: float,
    pitch: float,
    yaw: float,
    params: DiceRotatorParams,
) -> str:
    """Render a realistic 150 mm sponge dice SDF with distinct visual face markers."""
    s = params.dice_side_m
    inertia = box_inertia(params.dice_mass_kg, s, s, s)
    half = 0.5 * s
    # Thin visual-only face plaques for intuitive GUI inspection (face 1=red, face 6=blue-green)
    marker_t = 0.001
    marker_w = 0.045
    return f"""    <model name="{name}">
      <pose>{x:.6f} {y:.6f} {z:.6f} {roll:.6f} {pitch:.6f} {yaw:.6f}</pose>
      <link name="dice_link">
        <inertial>
          <mass>{params.dice_mass_kg:.6f}</mass>
          <inertia>
            <ixx>{inertia.ixx:.8f}</ixx>
            <iyy>{inertia.iyy:.8f}</iyy>
            <izz>{inertia.izz:.8f}</izz>
            <ixy>0</ixy>
            <ixz>0</ixz>
            <iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="dice_collision">
          <geometry>
            <box>
              <size>{s:.6f} {s:.6f} {s:.6f}</size>
            </box>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>{params.dice_mu:.4f}</mu>
                <mu2>{params.dice_mu:.4f}</mu2>
              </ode>
            </friction>
            <bounce>
              <restitution_coefficient>{params.dice_restitution:.4f}</restitution_coefficient>
              <threshold>0.1</threshold>
            </bounce>
          </surface>
        </collision>
        <visual name="dice_body_visual">
          <geometry>
            <box>
              <size>{s:.6f} {s:.6f} {s:.6f}</size>
            </box>
          </geometry>
          <material>
            <ambient>0.96 0.94 0.90 1</ambient>
            <diffuse>0.96 0.94 0.90 1</diffuse>
          </material>
        </visual>
        <visual name="face_1_marker">
          <pose>0 0 {half + 0.5 * marker_t:.6f} 0 0 0</pose>
          <geometry><box><size>{marker_w:.4f} {marker_w:.4f} {marker_t:.4f}</size></box></geometry>
          <material><ambient>0.85 0.15 0.15 1</ambient><diffuse>0.85 0.15 0.15 1</diffuse></material>
        </visual>
        <visual name="face_6_marker">
          <pose>0 0 {-(half + 0.5 * marker_t):.6f} 0 0 0</pose>
          <geometry><box><size>{marker_w * 1.4:.4f} {marker_w * 1.4:.4f} {marker_t:.4f}</size></box></geometry>
          <material><ambient>0.12 0.45 0.85 1</ambient><diffuse>0.12 0.45 0.85 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def inject_dice_control_plugins(
    robot_sdf_xml: str,
    params: DiceRotatorParams,
    *,
    robot_pose_xyz: tuple[float, float, float] = (-0.582, 0.0, 0.002),
    robot_yaw_rad: float = math.pi,
) -> str:
    """Modify an `ign sdf -p` converted `harurobo_cad` SDF `<model>` for dice rotator tests.

    - Locks unused `herbicide_*` and `sakura_*` joints to `fixed`.
    - Applies tunable limits & dynamics to the 4 active rear dice joints.
    - Injects `JointStatePublisher` and 4 `JointPositionController` plugins.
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
    pose_el.text = (
        f"{robot_pose_xyz[0]:.6f} {robot_pose_xyz[1]:.6f} {robot_pose_xyz[2]:.6f} "
        f"0 0 {robot_yaw_rad:.6f}"
    )

    active_set = set(ALL_ACTIVE_JOINTS)
    for joint in model.findall("joint"):
        jname = joint.get("name", "")
        if jname.startswith(("herbicide_", "sakura_")):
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
            elif jname == WRIST_JOINT_NAME:
                effort, vel, damp, fric = (
                    params.wrist_effort_nm,
                    params.wrist_velocity_rps,
                    params.wrist_damping,
                    params.wrist_friction,
                )
            else:
                effort, vel, damp, fric = (
                    params.clamp_effort_n,
                    params.clamp_velocity_mps,
                    params.clamp_damping,
                    params.clamp_friction,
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
        params.stowed_lift_m,
        i_max=params.lift_i_max,
    )
    _add_pos_controller(
        WRIST_JOINT_NAME,
        WRIST_CMD_TOPIC,
        params.wrist_p_gain,
        params.wrist_i_gain,
        params.wrist_d_gain,
        params.wrist_effort_nm,
        0.0,
        i_max=params.wrist_i_max,
    )
    for jn, topic in (
        (CLAMP_LEFT_JOINT_NAME, CLAMP_LEFT_CMD_TOPIC),
        (CLAMP_RIGHT_JOINT_NAME, CLAMP_RIGHT_CMD_TOPIC),
    ):
        _add_pos_controller(
            jn,
            topic,
            params.clamp_p_gain,
            params.clamp_i_gain,
            params.clamp_d_gain,
            params.clamp_effort_n,
            params.clamp_nominal_m,
        )

    return ET.tostring(model, encoding="unicode")


def build_dice_cad_robot_sdf(
    params: DiceRotatorParams,
    *,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    urdf_xacro_path: Path = CAD_URDF_XACRO,
    robot_pose_xyz: tuple[float, float, float] = (-0.582, 0.0, 0.002),
    robot_yaw_rad: float = math.pi,
    base_env: Mapping[str, str] | None = None,
) -> str:
    """Expand `harurobo_cad.urdf.xacro` -> URDF -> Ignition SDF and inject dice plugins."""
    resolved_cad = Path(cad_build_dir).resolve()
    if not (resolved_cad / "inertial_params.xacro").is_file():
        raise FileNotFoundError(
            f"CAD build directory missing inertial_params.xacro: {resolved_cad}. "
            "Run `python3 -m cad.export --output-dir cad/build` first."
        )
    env = dict(os.environ if base_env is None else base_env)

    with tempfile.TemporaryDirectory(prefix="harurobo_dice_sdf_") as tmpdir:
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

    return inject_dice_control_plugins(
        sdf_proc.stdout,
        params,
        robot_pose_xyz=robot_pose_xyz,
        robot_yaw_rad=robot_yaw_rad,
    )


def generate_dice_test_world_sdf(
    robot_model_sdf: str,
    params: DiceRotatorParams,
    *,
    dice_initial_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0),
    real_time_factor: float = 1.0,
) -> str:
    """Generate a self-contained Gazebo Fortress world SDF for Dice Zone tests.

    Origin (0, 0) is the center of the official 700 x 700 mm Dice Zone:
    - Inner Dice Zone: x in [-0.350, +0.350], y in [-0.350, +0.350]
    - East (+X) center-boundary wood frame: 38 x 89 mm at x in [+0.350, +0.388]
    - South (-Y) outer wood frame: 38 x 89 mm at y in [-0.388, -0.350]
    - West (-X, Area 1) and North (+Y, Area 2) sides are open for robot approach.
    """
    dice_xml = render_sponge_dice_sdf(
        DICE_MODEL_NAME,
        0.0,
        0.0,
        DICE_REST_Z_M + 0.001,
        dice_initial_rpy[0],
        dice_initial_rpy[1],
        dice_initial_rpy[2],
        params,
    )

    rail_cz = 0.5 * WOOD_HEIGHT_M
    # South outer wood frame spans West to East corner; East center wood frame spans South to North
    south_x_min = -DICE_ZONE_HALF_M - 0.800
    south_x_max = DICE_ZONE_HALF_M + WOOD_WIDTH_M
    south_cx = 0.5 * (south_x_min + south_x_max)
    south_sx = south_x_max - south_x_min
    south_cy = -DICE_ZONE_HALF_M - 0.5 * WOOD_WIDTH_M

    east_y_min = -DICE_ZONE_HALF_M - WOOD_WIDTH_M
    east_y_max = DICE_ZONE_HALF_M + 0.800
    east_cy = 0.5 * (east_y_min + east_y_max)
    east_sy = east_y_max - east_y_min
    east_cx = DICE_ZONE_HALF_M + 0.5 * WOOD_WIDTH_M

    return f"""<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="{WORLD_NAME}">
    <physics name="dice_dart" type="dart">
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
          <pose>0.0 0.0 -0.025 0 0 0</pose>
          <geometry>
            <box>
              <size>4.0 4.0 0.05</size>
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
          <pose>0.0 0.0 -0.025 0 0 0</pose>
          <geometry>
            <box>
              <size>4.0 4.0 0.05</size>
            </box>
          </geometry>
          <material>
            <ambient>0.14 0.52 0.20 1</ambient>
            <diffuse>0.14 0.52 0.20 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Official 38 x 89 mm outer (South) and center-boundary (East) wood frames -->
    <model name="dice_zone_wood_frames">
      <static>true</static>
      <link name="frames_link">
        <collision name="south_outer_frame_col">
          <pose>{south_cx:.6f} {south_cy:.6f} {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{south_sx:.6f} {WOOD_WIDTH_M:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
        </collision>
        <visual name="south_outer_frame_vis">
          <pose>{south_cx:.6f} {south_cy:.6f} {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{south_sx:.6f} {WOOD_WIDTH_M:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
          <material>
            <ambient>0.62 0.43 0.25 1</ambient>
            <diffuse>0.62 0.43 0.25 1</diffuse>
          </material>
        </visual>
        <collision name="east_center_frame_col">
          <pose>{east_cx:.6f} {east_cy:.6f} {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{WOOD_WIDTH_M:.6f} {east_sy:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
        </collision>
        <visual name="east_center_frame_vis">
          <pose>{east_cx:.6f} {east_cy:.6f} {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{WOOD_WIDTH_M:.6f} {east_sy:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
          <material>
            <ambient>0.62 0.43 0.25 1</ambient>
            <diffuse>0.62 0.43 0.25 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

{robot_model_sdf}

{dice_xml}
  </world>
</sdf>
"""


# =============================================================================
# JointState Stream Parser (`ignition.msgs.Model` from JointStatePublisher)
# =============================================================================
@dataclass(frozen=True)
class DiceJointSample:
    """Single timestamped snapshot of the 4 rear dice mechanism joints."""

    sim_time: float
    lift_m: float
    wrist_roll_rad: float
    clamp_left_m: float
    clamp_right_m: float


_JS_NUM_RE = re.compile(r"^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*([-+0-9.eE]+)\s*$")
_JS_STR_RE = re.compile(r'^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*"([^"]*)"\s*$')


def parse_dice_joint_state_text(text: str) -> DiceJointSample | None:
    """Parse protobuf DebugString output of `ignition.msgs.Model` for dice joints."""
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
    return DiceJointSample(
        sim_time=sec + nsec * 1e-9,
        lift_m=joints.get(LIFT_JOINT_NAME, 0.0),
        wrist_roll_rad=joints.get(WRIST_JOINT_NAME, 0.0),
        clamp_left_m=joints.get(CLAMP_LEFT_JOINT_NAME, 0.0),
        clamp_right_m=joints.get(CLAMP_RIGHT_JOINT_NAME, 0.0),
    )


class DiceJointStreamParser:
    """Streaming parser for `ign topic -e -t <joint_state_topic>` output."""

    def __init__(self) -> None:
        self._buf: list[str] = []
        self._seen_header = False

    def feed_line(self, line: str) -> DiceJointSample | None:
        stripped = line.strip()
        if stripped == "header {" and self._seen_header:
            sample = parse_dice_joint_state_text("\n".join(self._buf))
            self._buf = [line]
            return sample
        if stripped == "header {":
            self._seen_header = True
        if self._seen_header:
            self._buf.append(line)
        return None

    def flush(self) -> DiceJointSample | None:
        if not self._buf:
            return None
        sample = parse_dice_joint_state_text("\n".join(self._buf))
        self._buf.clear()
        self._seen_header = False
        return sample


# =============================================================================
# Telemetry Analysis, Referee Integration & Diagnostic Reports
# =============================================================================
@dataclass(frozen=True)
class DiceTrialReport:
    """Complete quantitative diagnostics for one dice rotator Gazebo trial."""

    trial_index: int
    scenario_name: str
    max_phase: int
    approach_direction: ApproachDirection
    planned_roll_deg: float
    initial_top_face: int
    target_face: int
    camera_in_fov: bool
    approach_max_displacement_mm: float
    phase1_no_knock: bool
    lift_center_z_mm: float
    phase1_lifted: bool
    phase1_passed: bool
    rotate_min_floor_clearance_mm: float
    phase2_no_drop_or_floor_hit: bool
    final_top_face: int
    final_x_m: float
    final_y_m: float
    final_z_m: float
    pos_error_x_mm: float
    pos_error_y_mm: float
    pos_error_xy_mm: float
    final_tilt_deg: float
    final_linear_speed_mps: float
    final_angular_speed_rps: float
    grounded_flat: bool
    inside_dice_zone_no_wood_contact: bool
    robot_no_wood_contact: bool
    referee_dice_score: int
    referee_passed: bool
    phase2_passed: bool
    sim_time_reached_s: float
    timed_out: bool
    fatal_errors: tuple[str, ...]
    failure_reasons: tuple[str, ...]


def _nearest_pose(poses: Sequence[ObjectPose], t_query: float) -> ObjectPose | None:
    if not poses:
        return None
    return min(poses, key=lambda p: abs(p.sim_time - t_query))


def _estimate_final_speeds(poses: Sequence[ObjectPose]) -> tuple[float, float]:
    """Estimate final linear (m/s) and angular (rad/s) speeds from trailing pose samples."""
    if len(poses) < 2:
        return (0.0, 0.0)
    p_end = poses[-1]
    p_prev = poses[-2]
    for cand in reversed(poses[:-1]):
        if p_end.sim_time - cand.sim_time >= 0.05:
            p_prev = cand
            break
    dt = p_end.sim_time - p_prev.sim_time
    if dt <= 1e-4:
        return (0.0, 0.0)
    lin = math.sqrt(
        (p_end.x - p_prev.x) ** 2 + (p_end.y - p_prev.y) ** 2 + (p_end.z - p_prev.z) ** 2
    ) / dt
    ang = math.sqrt(
        _wrap_angle(p_end.roll - p_prev.roll) ** 2
        + _wrap_angle(p_end.pitch - p_prev.pitch) ** 2
        + _wrap_angle(p_end.yaw - p_prev.yaw) ** 2
    ) / dt
    return (lin, ang)


def _check_robot_wood_clearance(robot_poses: Sequence[ObjectPose]) -> bool:
    """Return True if robot lower frame never contacts East (+0.350) or South (-0.350) wood."""
    for p in robot_poses:
        c = abs(math.cos(p.yaw))
        s = abs(math.sin(p.yaw))
        half_x = LOWER_FRAME_HALF_XY_M * (c + s)
        half_y = LOWER_FRAME_HALF_XY_M * (s + c)
        if (p.x + half_x) >= (DICE_ZONE_HALF_M - 0.002):
            return False
        if (p.y - half_y) <= (-DICE_ZONE_HALF_M + 0.002):
            return False
    return True


def _evaluate_referee_dice_scoring(
    initial_pose: ObjectPose,
    final_pose: ObjectPose,
    final_robot: ObjectPose,
    final_lin_speed: float,
    final_ang_speed: float,
) -> tuple[int, bool]:
    """Evaluate official `sim.referee.scorer.evaluate_run` on initial & final snapshots.

    Translates test-world coordinates (origin at Dice Zone center) into official Red court
    coordinates (`RED_DICE_ZONE.center`) so exact Referee geometry and thresholds are verified.
    """
    cx, cy = RED_DICE_ZONE.center
    init_face, init_tilt = dice_top_face_and_tilt_deg(
        initial_pose.roll, initial_pose.pitch, initial_pose.yaw
    )
    final_face, final_tilt = dice_top_face_and_tilt_deg(
        final_pose.roll, final_pose.pitch, final_pose.yaw
    )
    snap0 = WorldSnapshot(
        time_s=0.0,
        robot=RobotState(
            x=cx + final_robot.x,
            y=cy + final_robot.y,
            z=0.0,
            yaw=final_robot.yaw,
            size_x=0.452,
            size_y=0.452,
            size_z=0.650,
        ),
        dice=(
            DiceState(
                court="red",
                x=cx + initial_pose.x,
                y=cy + initial_pose.y,
                z=initial_pose.z,
                top_face=init_face,
                tilt_rad=math.radians(init_tilt),
                linear_speed=0.0,
                angular_speed=0.0,
            ),
        ),
    )
    snap1 = WorldSnapshot(
        time_s=max(1.0, final_pose.sim_time),
        robot=RobotState(
            x=cx + final_robot.x,
            y=cy + final_robot.y,
            z=0.0,
            yaw=final_robot.yaw,
            size_x=0.452,
            size_y=0.452,
            size_z=0.650,
        ),
        dice=(
            DiceState(
                court="red",
                x=cx + final_pose.x,
                y=cy + final_pose.y,
                z=final_pose.z,
                top_face=final_face,
                tilt_rad=math.radians(final_tilt),
                linear_speed=final_lin_speed,
                angular_speed=final_ang_speed,
            ),
        ),
    )
    res = evaluate_run([snap0, snap1], RefereeConfig(team="red"))
    return (res.scores.dice_change, res.passed)


def analyze_dice_trial_telemetry(
    *,
    trial_index: int,
    max_phase: int,
    plan: DiceActionPlan,
    params: DiceRotatorParams,
    dice_poses: Sequence[ObjectPose],
    robot_poses: Sequence[ObjectPose],
    timestamps: DicePhaseTimestamps,
    sim_time_reached: float,
    timed_out: bool,
    fatal_errors: Sequence[str],
) -> DiceTrialReport:
    """Evaluate Phase 1 and Phase 2/3 pass/fail metrics and Referee scoring from telemetry."""
    failures: list[str] = []
    if timed_out:
        failures.append(f"Trial timed out at sim_time={sim_time_reached:.2f}s")
    if fatal_errors:
        failures.append(f"Fatal Gazebo log errors: {len(fatal_errors)}")

    if not dice_poses or not robot_poses:
        failures.append("Missing dice or robot pose telemetry")
        return DiceTrialReport(
            trial_index=trial_index,
            scenario_name=plan.scenario_name,
            max_phase=max_phase,
            approach_direction=plan.approach_direction,
            planned_roll_deg=plan.target_roll_deg,
            initial_top_face=plan.initial_top_face,
            target_face=plan.target_face,
            camera_in_fov=plan.camera_in_fov,
            approach_max_displacement_mm=0.0,
            phase1_no_knock=False,
            lift_center_z_mm=0.0,
            phase1_lifted=False,
            phase1_passed=False,
            rotate_min_floor_clearance_mm=0.0,
            phase2_no_drop_or_floor_hit=False,
            final_top_face=0,
            final_x_m=0.0,
            final_y_m=0.0,
            final_z_m=0.0,
            pos_error_x_mm=0.0,
            pos_error_y_mm=0.0,
            pos_error_xy_mm=0.0,
            final_tilt_deg=90.0,
            final_linear_speed_mps=0.0,
            final_angular_speed_rps=0.0,
            grounded_flat=False,
            inside_dice_zone_no_wood_contact=False,
            robot_no_wood_contact=False,
            referee_dice_score=0,
            referee_passed=False,
            phase2_passed=False,
            sim_time_reached_s=sim_time_reached,
            timed_out=timed_out,
            fatal_errors=tuple(fatal_errors),
            failure_reasons=tuple(failures),
        )

    p_init = dice_poses[0]

    # Phase 1a: Approach does not knock or push the dice away before grasp close
    approach_poses = [
        p for p in dice_poses if timestamps.t_approach_start <= p.sim_time <= timestamps.t_approach_end
    ]
    approach_max_disp_m = max(
        (math.hypot(p.x - p_init.x, p.y - p_init.y) for p in approach_poses),
        default=0.0,
    )
    phase1_no_knock = approach_max_disp_m <= params.approach_max_displacement_m

    # Phase 1b: Lifted dice center height z >= 130 mm at lift hold check
    p_lift = _nearest_pose(dice_poses, timestamps.t_lift_check)
    lift_z_m = p_lift.z if p_lift is not None else 0.0
    phase1_lifted = lift_z_m >= params.lifted_min_center_z_m

    robot_no_wood = _check_robot_wood_clearance(robot_poses)
    phase1_passed = (
        phase1_no_knock
        and phase1_lifted
        and robot_no_wood
        and not timed_out
        and not fatal_errors
    )

    if not phase1_no_knock:
        failures.append(
            f"Phase 1 approach knocked dice (disp={approach_max_disp_m*1000:.1f}mm > "
            f"{params.approach_max_displacement_m*1000:.0f}mm)"
        )
    if not phase1_lifted:
        failures.append(
            f"Phase 1 lift height too low (z={lift_z_m*1000:.1f}mm < "
            f"{params.lifted_min_center_z_m*1000:.0f}mm)"
        )
    if not robot_no_wood:
        failures.append("Robot contacted Dice Zone wood frame")

    # Phase 2a: Minimum floor clearance during rotation (including 45 deg / 135 deg corners)
    rot_poses = [
        p for p in dice_poses if timestamps.t_rotate_start <= p.sim_time <= timestamps.t_rotate_end
    ]
    if max_phase >= 2 and rot_poses:
        min_clearance_m = min(
            dice_min_corner_z_m(p.z, p.roll, p.pitch, p.yaw, params.dice_side_m)
            for p in rot_poses
        )
    else:
        min_clearance_m = (
            dice_min_corner_z_m(p_lift.z, p_lift.roll, p_lift.pitch, p_lift.yaw, params.dice_side_m)
            if p_lift is not None
            else 0.0
        )
    phase2_no_drop = max_phase >= 2 and min_clearance_m >= params.rotate_min_floor_clearance_m

    # Phase 2b: Final resting state after soft landing & retreat
    p_final = dice_poses[-1]
    final_top_face, final_tilt_deg = dice_top_face_and_tilt_deg(
        p_final.roll, p_final.pitch, p_final.yaw
    )
    final_lin_speed, final_ang_speed = _estimate_final_speeds(dice_poses)

    err_x_mm = p_final.x * 1000.0
    err_y_mm = p_final.y * 1000.0
    err_xy_mm = math.hypot(err_x_mm, err_y_mm)

    grounded_flat = (
        max_phase >= 2
        and abs(p_final.z - DICE_REST_Z_M) <= params.final_z_tol_m
        and final_tilt_deg <= params.final_max_tilt_deg
        and final_lin_speed <= params.static_max_linear_speed_mps
        and final_ang_speed <= params.static_max_angular_speed_rps
    )

    min_x, max_x, min_y, max_y = dice_xy_bounds(
        p_final.x, p_final.y, p_final.roll, p_final.pitch, p_final.yaw, params.dice_side_m
    )
    inside_zone = (
        max_phase >= 2
        and min_x >= -DICE_ZONE_HALF_M
        and max_x <= DICE_ZONE_HALF_M
        and min_y >= -DICE_ZONE_HALF_M
        and max_y <= DICE_ZONE_HALF_M
    )

    ref_score, ref_passed = (
        _evaluate_referee_dice_scoring(
            p_init, p_final, robot_poses[-1], final_lin_speed, final_ang_speed
        )
        if max_phase >= 2
        else (0, True)
    )
    expected_ref_score = SCORE_DICE_CHANGED if plan.needs_rotation else 0

    phase2_passed = (
        phase1_passed
        and phase2_no_drop
        and final_top_face == plan.target_face
        and grounded_flat
        and inside_zone
        and ref_passed
        and ref_score == expected_ref_score
    )

    if max_phase >= 2:
        if not phase2_no_drop:
            failures.append(
                f"Phase 2 floor hit/drop during roll (min_clearance={min_clearance_m*1000:.1f}mm < "
                f"{params.rotate_min_floor_clearance_m*1000:.0f}mm)"
            )
        if final_top_face != plan.target_face:
            failures.append(
                f"Final top face mismatch (got {final_top_face}, expected {plan.target_face})"
            )
        if not grounded_flat:
            failures.append(
                f"Final dice not flat/static (z={p_final.z*1000:.1f}mm, tilt={final_tilt_deg:.1f}deg, "
                f"v={final_lin_speed:.3f}m/s, w={final_ang_speed:.3f}rad/s)"
            )
        if not inside_zone:
            failures.append(
                f"Final dice outside 700x700 zone (x=[{min_x:.3f},{max_x:.3f}], y=[{min_y:.3f},{max_y:.3f}])"
            )
        if not ref_passed or ref_score != expected_ref_score:
            failures.append(
                f"Referee mismatch (score={ref_score}, expected={expected_ref_score}, passed={ref_passed})"
            )

    return DiceTrialReport(
        trial_index=trial_index,
        scenario_name=plan.scenario_name,
        max_phase=max_phase,
        approach_direction=plan.approach_direction,
        planned_roll_deg=plan.target_roll_deg,
        initial_top_face=plan.initial_top_face,
        target_face=plan.target_face,
        camera_in_fov=plan.camera_in_fov,
        approach_max_displacement_mm=approach_max_disp_m * 1000.0,
        phase1_no_knock=phase1_no_knock,
        lift_center_z_mm=lift_z_m * 1000.0,
        phase1_lifted=phase1_lifted,
        phase1_passed=phase1_passed,
        rotate_min_floor_clearance_mm=min_clearance_m * 1000.0,
        phase2_no_drop_or_floor_hit=phase2_no_drop,
        final_top_face=final_top_face,
        final_x_m=p_final.x,
        final_y_m=p_final.y,
        final_z_m=p_final.z,
        pos_error_x_mm=err_x_mm,
        pos_error_y_mm=err_y_mm,
        pos_error_xy_mm=err_xy_mm,
        final_tilt_deg=final_tilt_deg,
        final_linear_speed_mps=final_lin_speed,
        final_angular_speed_rps=final_ang_speed,
        grounded_flat=grounded_flat,
        inside_dice_zone_no_wood_contact=inside_zone,
        robot_no_wood_contact=robot_no_wood,
        referee_dice_score=ref_score,
        referee_passed=ref_passed,
        phase2_passed=phase2_passed,
        sim_time_reached_s=sim_time_reached,
        timed_out=timed_out,
        fatal_errors=tuple(fatal_errors),
        failure_reasons=tuple(failures),
    )


def summarize_dice_trials(
    trials: Sequence[DiceTrialReport],
    params: DiceRotatorParams,
) -> dict[str, Any]:
    """Aggregate multi-trial dice rotator results into a JSON-serializable report."""
    n = len(trials)
    p1_ok = sum(1 for t in trials if t.phase1_passed)
    p2_ok = sum(1 for t in trials if t.phase2_passed)
    face6_ok = sum(1 for t in trials if t.final_top_face == t.target_face)
    in_zone_ok = sum(1 for t in trials if t.inside_dice_zone_no_wood_contact)
    ref20_ok = sum(1 for t in trials if t.referee_dice_score == SCORE_DICE_CHANGED and t.referee_passed)

    def _stats(vals: list[float]) -> dict[str, float]:
        if not vals:
            return {"mean": 0.0, "std": 0.0, "min": 0.0, "max": 0.0}
        return {
            "mean": round(statistics.mean(vals), 3),
            "std": round(statistics.stdev(vals), 3) if len(vals) > 1 else 0.0,
            "min": round(min(vals), 3),
            "max": round(max(vals), 3),
        }

    err_xys = [t.pos_error_xy_mm for t in trials]
    tilts = [t.final_tilt_deg for t in trials]
    clearances = [t.rotate_min_floor_clearance_mm for t in trials]

    return {
        "trial_count": n,
        "phase1_pass_count": p1_ok,
        "phase1_pass_rate": round(p1_ok / n, 4) if n > 0 else 0.0,
        "phase2_pass_count": p2_ok,
        "phase2_pass_rate": round(p2_ok / n, 4) if n > 0 else 0.0,
        "target_face_hit_count": face6_ok,
        "in_zone_count": in_zone_ok,
        "referee_20pt_count": ref20_ok,
        "pos_error_xy_mm": _stats(err_xys),
        "final_tilt_deg": _stats(tilts),
        "rotate_min_floor_clearance_mm": _stats(clearances),
        "params": asdict(params),
        "trials": [asdict(t) for t in trials],
    }


def render_dice_report_markdown(summary: Mapping[str, Any]) -> str:
    """Render a concise Markdown diagnostic report for CI Job Summary and artifacts."""
    n = int(summary["trial_count"])
    p1 = int(summary["phase1_pass_count"])
    p2 = int(summary["phase2_pass_count"])
    f6 = int(summary["target_face_hit_count"])
    iz = int(summary["in_zone_count"])
    r20 = int(summary["referee_20pt_count"])
    params = summary["params"]
    squeeze_w = (DICE_CLAMP_NOMINAL_WIDTH_M + 2.0 * float(params["clamp_squeeze_m"])) * 1000.0
    open_w = (DICE_CLAMP_NOMINAL_WIDTH_M + 2.0 * float(params["clamp_open_m"])) * 1000.0

    lines = [
        "## Rear 3-Axis Wrist-Roll Dice Rotator Gazebo Physics Report",
        "",
        f"- **Trials**: {n} | **Phase 1 (Grasp & Lift)**: {p1}/{n} | "
        f"**Full Pass (Face '6' + Flat + Zone + Referee 20 pt)**: {p2}/{n}",
        f"- **Target Face '6'**: {f6}/{n} | **Inside 700×700 mm Zone (No Wood Contact)**: {iz}/{n} | "
        f"**Referee 20 pt Verified**: {r20}/{n}",
        f"- **Control Profile**: clamp open={open_w:.0f} mm / squeeze={squeeze_w:.1f} mm "
        f"(p={params['clamp_p_gain']:.0f}, d={params['clamp_d_gain']:.1f}, max={params['clamp_effort_n']:.1f} N), "
        f"rotate pivot_z={(DICE_STOWED_PIVOT_Z_M + float(params['rotate_lift_m']))*1000:.0f} mm",
        "",
        "### Per-Trial Diagnostics",
        "| Trial | Scenario | Approach | Roll | Init→Final | Lift Z | Min Floor Clr | Pos Err XY | Final Tilt | Referee | Result | Notes |",
        "| :---: | --- | :---: | ---: | :---: | ---: | ---: | ---: | ---: | :---: | :---: | --- |",
    ]
    for t in summary["trials"]:
        notes = "; ".join(t["failure_reasons"]) if t["failure_reasons"] else "OK"
        lines.append(
            f"| #{t['trial_index']} "
            f"| `{t['scenario_name']}` "
            f"| `{t['approach_direction']}` "
            f"| {t['planned_roll_deg']:+.0f}° "
            f"| {t['initial_top_face']}→{t['final_top_face']} "
            f"| {t['lift_center_z_mm']:.1f} mm "
            f"| {t['rotate_min_floor_clearance_mm']:.1f} mm "
            f"| {t['pos_error_xy_mm']:.1f} mm "
            f"| {t['final_tilt_deg']:.2f}° "
            f"| +{t['referee_dice_score']}pt "
            f"| {'PASS' if t['phase2_passed'] else 'FAIL'} "
            f"| {notes} |"
        )

    pe = summary["pos_error_xy_mm"]
    ft = summary["final_tilt_deg"]
    cl = summary["rotate_min_floor_clearance_mm"]
    lines.extend(
        [
            "",
            "### Repeatability Statistics",
            "| Metric | Mean | Std | Min | Max |",
            "| --- | ---: | ---: | ---: | ---: |",
            f"| Final Position Error XY (mm) | {pe['mean']:.1f} | {pe['std']:.1f} | {pe['min']:.1f} | {pe['max']:.1f} |",
            f"| Final Rest Tilt (deg) | {ft['mean']:.2f} | {ft['std']:.2f} | {ft['min']:.2f} | {ft['max']:.2f} |",
            f"| Rotation Min Floor Clearance (mm) | {cl['mean']:.1f} | {cl['std']:.1f} | {cl['min']:.1f} | {cl['max']:.1f} |",
            "",
        ]
    )
    return "\n".join(lines)


def write_dice_diagnostic_reports(
    summary: Mapping[str, Any],
    output_dir: Path,
) -> tuple[Path, Path]:
    """Write `dice_rotator_report.json` and `dice_rotator_report.md` into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / "dice_rotator_report.json"
    md_path = output_dir / "dice_rotator_report.md"
    json_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    md_path.write_text(render_dice_report_markdown(summary) + "\n", encoding="utf-8")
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


def run_dice_rotator_trial(
    params: DiceRotatorParams,
    *,
    dice_initial_rpy: tuple[float, float, float] = (0.0, 0.0, 0.0),
    scenario_name: str = "top1_bottom6_180",
    target_face: int = 6,
    preferred_approach: ApproachDirection = "area1_west",
    override_roll_deg: float | None = None,
    trial_index: int = 1,
    max_phase: int = 3,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    timeout_sec: float = 90.0,
    base_env: Mapping[str, str] | None = None,
    gui: bool = False,
    real_time_factor: float = 1.0,
) -> DiceTrialReport:
    """Execute one Gazebo Fortress trial for the rear 3-axis dice rotation mechanism."""
    if shutil.which("ign") is None:
        raise RuntimeError("Gazebo Fortress (`ign`) is not installed in this environment")

    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64

    plan = plan_dice_rotation(
        dice_initial_rpy[0],
        dice_initial_rpy[1],
        dice_initial_rpy[2],
        target_face=target_face,
        preferred_approach=preferred_approach,
        params=params,
        scenario_name=scenario_name,
    )
    if override_roll_deg is not None:
        plan = DiceActionPlan(
            scenario_name=plan.scenario_name,
            approach_direction=plan.approach_direction,
            robot_yaw_rad=plan.robot_yaw_rad,
            target_roll_rad=math.radians(override_roll_deg),
            target_roll_deg=override_roll_deg,
            initial_top_face=plan.initial_top_face,
            target_face=plan.target_face,
            needs_rotation=abs(override_roll_deg) > 1.0,
            camera_elevation_err_deg=plan.camera_elevation_err_deg,
            camera_in_fov=plan.camera_in_fov,
            standoff_robot_xy=plan.standoff_robot_xy,
            grasp_robot_xy=plan.grasp_robot_xy,
            retreat_robot_xy=plan.retreat_robot_xy,
        )

    robot_sdf = build_dice_cad_robot_sdf(
        params,
        cad_build_dir=cad_build_dir,
        robot_pose_xyz=(plan.standoff_robot_xy[0], plan.standoff_robot_xy[1], 0.002),
        robot_yaw_rad=plan.robot_yaw_rad,
        base_env=base_env,
    )
    world_sdf_text = generate_dice_test_world_sdf(
        robot_sdf,
        params,
        dice_initial_rpy=dice_initial_rpy,
        real_time_factor=real_time_factor,
    )
    timestamps = compute_dice_phase_timestamps(plan, params)

    with tempfile.TemporaryDirectory(prefix="harurobo_dice_trial_") as tmpdir:
        world_path = Path(tmpdir) / "dice_rotator_test.sdf"
        world_path.write_text(world_sdf_text, encoding="utf-8")

        env = build_gazebo_env(world_path, base_env=base_env)
        unique_id = uuid.uuid4().hex[:8]
        env["IGN_PARTITION"] = f"harurobo_dice_{unique_id}"
        domain_id = 30 + (int(unique_id[:4], 16) % 60)
        env["ROS_DOMAIN_ID"] = str(domain_id)
        os.environ["ROS_DOMAIN_ID"] = str(domain_id)

        dice_poses: list[ObjectPose] = []
        robot_poses: list[ObjectPose] = []
        joint_samples: list[DiceJointSample] = []
        sim_time_reached = 0.0
        lock = threading.Lock()
        stop_event = threading.Event()

        bridge_cmd = [
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            f"{LIFT_CMD_TOPIC}@std_msgs/msg/Float64]ignition.msgs.Double",
            f"{WRIST_CMD_TOPIC}@std_msgs/msg/Float64]ignition.msgs.Double",
            f"{CLAMP_LEFT_CMD_TOPIC}@std_msgs/msg/Float64]ignition.msgs.Double",
            f"{CLAMP_RIGHT_CMD_TOPIC}@std_msgs/msg/Float64]ignition.msgs.Double",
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
                        if DICE_MODEL_NAME in frame.poses:
                            dice_poses.append(frame.poses[DICE_MODEL_NAME])
                        if ROBOT_MODEL_NAME in frame.poses:
                            robot_poses.append(frame.poses[ROBOT_MODEL_NAME])

            def _js_reader() -> None:
                nonlocal sim_time_reached
                parser = DiceJointStreamParser()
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
                node = rclpy.create_node(f"dice_rotator_ctrl_{unique_id}")
                pub_lift = node.create_publisher(Float64, LIFT_CMD_TOPIC, 10)
                pub_wrist = node.create_publisher(Float64, WRIST_CMD_TOPIC, 10)
                pub_clamp_l = node.create_publisher(Float64, CLAMP_LEFT_CMD_TOPIC, 10)
                pub_clamp_r = node.create_publisher(Float64, CLAMP_RIGHT_CMD_TOPIC, 10)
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
                            and len(dice_poses) > 0
                        )
                        cur_robot = robot_poses[-1] if robot_poses else None
                    bridge_ready = (
                        pub_lift.get_subscription_count() > 0
                        and pub_wrist.get_subscription_count() > 0
                        and pub_clamp_l.get_subscription_count() > 0
                        and pub_clamp_r.get_subscription_count() > 0
                        and pub_vel.get_subscription_count() > 0
                    )
                    if has_telemetry and bridge_ready and sim_t0 is None:
                        sim_t0 = cur_sim_t
                    if sim_t0 is not None and cur_robot is not None:
                        elapsed_sim = cur_sim_t - sim_t0
                        cmd = compute_dice_command_profile(
                            elapsed_sim, plan, params, max_phase=max_phase
                        )
                        vx_world = cmd.robot_ref_vx_mps + 3.0 * (cmd.robot_ref_x_m - cur_robot.x)
                        vy_world = cmd.robot_ref_vy_mps + 3.0 * (cmd.robot_ref_y_m - cur_robot.y)
                        wz_cmd = 3.0 * _wrap_angle(cmd.robot_ref_yaw_rad - cur_robot.yaw)
                        vx_world = max(-0.60, min(0.60, vx_world))
                        vy_world = max(-0.60, min(0.60, vy_world))
                        wz_cmd = max(-0.50, min(0.50, wz_cmd))

                        if (
                            abs(cmd.robot_ref_vx_mps) < 1e-4
                            and abs(cmd.robot_ref_vy_mps) < 1e-4
                            and abs(cmd.robot_ref_x_m - cur_robot.x) < 0.0015
                            and abs(cmd.robot_ref_y_m - cur_robot.y) < 0.0015
                            and abs(_wrap_angle(cmd.robot_ref_yaw_rad - cur_robot.yaw)) < 0.005
                        ):
                            vx_world = 0.0
                            vy_world = 0.0
                            wz_cmd = 0.0

                        cy = math.cos(cur_robot.yaw)
                        sy = math.sin(cur_robot.yaw)
                        vx_body = cy * vx_world + sy * vy_world
                        vy_body = -sy * vx_world + cy * vy_world

                        pub_lift.publish(Float64(data=cmd.lift_m))
                        pub_wrist.publish(Float64(data=cmd.wrist_roll_rad))
                        pub_clamp_l.publish(Float64(data=cmd.clamp_m))
                        pub_clamp_r.publish(Float64(data=cmd.clamp_m))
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
        rel_dice = [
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
            for p in dice_poses
        ]
        reached = sim_time_reached - t_offset

    return analyze_dice_trial_telemetry(
        trial_index=trial_index,
        max_phase=max_phase,
        plan=plan,
        params=params,
        dice_poses=rel_dice,
        robot_poses=rel_robot,
        timestamps=timestamps,
        sim_time_reached=reached,
        timed_out=timed_out,
        fatal_errors=fatal_errors,
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run Gazebo Fortress physics verification for the rear 3-axis dice rotator."
    )
    parser.add_argument(
        "--scenarios",
        nargs="+",
        default=list(PHASE3_SCENARIO_NAMES),
        choices=list(STANDARD_DICE_SCENARIOS.keys()),
        help="Initial dice orientation scenarios to run",
    )
    parser.add_argument("--max-phase", type=int, choices=(1, 2, 3), default=3)
    parser.add_argument("--gui", action="store_true", help="Launch Gazebo with GUI")
    parser.add_argument("--output-dir", type=Path, default=None, help="Directory for JSON/MD reports")
    args = parser.parse_args(argv)

    params = DiceRotatorParams()
    trials = [
        run_dice_rotator_trial(
            params,
            dice_initial_rpy=STANDARD_DICE_SCENARIOS[name],
            scenario_name=name,
            trial_index=idx,
            max_phase=args.max_phase,
            gui=args.gui,
        )
        for idx, name in enumerate(args.scenarios, start=1)
    ]
    summary = summarize_dice_trials(trials, params)
    print(render_dice_report_markdown(summary))
    if args.output_dir is not None:
        write_dice_diagnostic_reports(summary, args.output_dir)
    return 0 if summary["phase2_pass_count"] == len(trials) else 1


if __name__ == "__main__":
    raise SystemExit(main())
