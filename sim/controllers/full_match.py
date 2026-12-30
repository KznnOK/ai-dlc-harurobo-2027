"""Full-field Phase B autonomous match controller, referee integration, and Gazebo GUI runner.

Executes the complete SAKURA AVENUE Phase B match sequence on the official 7.0 m x 7.0 m
field (`harurobo_cad.urdf.xacro` + official 38 x 89 mm wood frames, dice zone, sakura zone,
herbicide zone, red/blue weed zones, and common zones 1..12) using strictly isolated
sensor-based localization (2 orthogonal measuring wheels + IMU + single front 2D LiDAR IEKF):

1. Exit Red Start Zone & Dice Rotation (+20 pt):
   Uses `plan_dice_rotation` and `compute_dice_command_profile` from `sim/controllers/dice_rotator.py`
   to turn the 150 mm sponge dice to top face "6" inside Red Dice Zone.
2. Dual-Hand 6-Bottle Sakura Pickup & Common Zone Placement (+10 + 180 + 90 + 180 = 460 pt):
   Navigates into Area 2 through the official slalom to Red Sakura Zone, picks up 6 three-tier
   sakura bottles (3 per side), and places them upright in order into Common Zones 1, 2, 3, 4,
   5 (Gobuzaki), and 12 (Mankai). Herbicide arm remains safely `stowed` (+155 deg) throughout.
3. Herbicide Bottle Pickup & Opponent Weed Throw (prior to Mankai Declaration):
   Navigates to Red Herbicide Zone, deploys the front swing-arm and engages the 29 mm neck-hook
   U-groove (-4 deg clamp -> +195 deg windup), drives to the precision shooting point in Red
   court (clear of wood frames and opponent court), and executes the static 55 deg pre-open &
   148 deg sharp-brake throw from `sim/controllers/herbicide_thrower.py` across the Common Zone
   to topple opponent `blue_weed_03`, then restows the arm.
4. Mankai Declaration & Referee Scoring:
   Publishes `std_msgs/msg/Bool(data=True)` on `MANKAI_DECLARATION_TOPIC`
   (`/referee/mankai_declaration`), received by an in-process ROS 2 Referee subscriber,
   evaluates the full trajectory via `sim/referee/scorer.py`, and writes JSON/Markdown reports.

Supports both headless CI and real-time Gazebo GUI playback via `--gui`.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import threading
import time
from typing import Any, Literal, Mapping, Protocol, Sequence
import uuid
import xml.etree.ElementTree as ET

from sim.controllers.dice_rotator import (
    ALL_ACTIVE_JOINTS as DICE_ACTIVE_JOINTS,
    CLAMP_LEFT_CMD_TOPIC as DICE_CLAMP_LEFT_CMD_TOPIC,
    CLAMP_LEFT_JOINT_NAME as DICE_CLAMP_LEFT_JOINT_NAME,
    CLAMP_RIGHT_CMD_TOPIC as DICE_CLAMP_RIGHT_CMD_TOPIC,
    CLAMP_RIGHT_JOINT_NAME as DICE_CLAMP_RIGHT_JOINT_NAME,
    DICE_REST_Z_M,
    LIFT_CMD_TOPIC as DICE_LIFT_CMD_TOPIC,
    LIFT_JOINT_NAME as DICE_LIFT_JOINT_NAME,
    STANDARD_DICE_SCENARIOS,
    WRIST_CMD_TOPIC as DICE_WRIST_CMD_TOPIC,
    WRIST_JOINT_NAME as DICE_WRIST_JOINT_NAME,
    DiceActionPlan,
    DiceRotatorParams,
    _wrap_angle,
    compute_dice_command_profile,
    compute_dice_phase_timestamps,
    dice_top_face_and_tilt_deg,
    plan_dice_rotation,
    render_sponge_dice_sdf,
)
from sim.controllers.herbicide_thrower import (
    CAD_URDF_XACRO,
    CLAMP_LEFT_JOINT_NAME as HERBICIDE_CLAMP_LEFT_JOINT,
    CLAMP_RIGHT_JOINT_NAME as HERBICIDE_CLAMP_RIGHT_JOINT,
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
    ROBOT_CMD_VEL_TOPIC,
    ROBOT_MODEL_NAME,
    SWING_JOINT_NAME as HERBICIDE_SWING_JOINT,
    WEED_BODY_H_M,
    WEED_BODY_R_M,
    WEED_CAP_H_M,
    WEED_CAP_R_M,
    WEED_COM_Z_M,
    WEED_MASS_KG,
    WEED_NECK_H_M,
    WEED_NECK_R_M,
    WEED_TOTAL_H_M,
    HerbicideArmCommand,
    HerbicideThrowParams,
    bottle_tilt_deg,
    cradle_hold_center_robot_frame,
    elevation_deg_to_joint_rad,
    herbicide_pickup_bottle_xy_local,
    herbicide_pickup_windup_duration,
    herbicide_stowed_command,
    herbicide_throw_duration,
    herbicide_windup_carry_command,
    joint_rad_to_elevation_deg,
    render_three_tier_bottle_sdf,
    sample_herbicide_pickup_windup,
    sample_herbicide_throw,
)
from sim.controllers.sakura_hand import (
    SAKURA_BASE_BOTTLE_Y_M,
    SAKURA_BODY_H_M,
    SAKURA_BODY_R_M,
    SAKURA_CAP_H_M,
    SAKURA_CAP_R_M,
    SAKURA_COM_Z_M,
    SAKURA_MASS_KG,
    SAKURA_NECK_H_M,
    SAKURA_NECK_R_M,
    SAKURA_RGBA,
    SAKURA_SLOT_OFFSETS_X_M,
    SAKURA_SLOT_PITCH_X_M,
    SAKURA_TOTAL_H_M,
    SakuraHandParams,
    sample_trapezoid_move,
    trapezoid_move_duration,
)
from sim.eval.objects_runner import ObjectPose, PoseVStreamParser
from sim.eval.world_runner import build_gazebo_env, find_fatal_log_errors
from sim.localization import (
    CircleObstacle2D,
    EkfLocalizerConfig,
    EstimatedPose2D,
    LidarScan2D,
    LocalizationMetrics,
    SensorFusionLocalization,
    SensorNoiseConfig,
    SensorSuiteSimulator,
    compute_localization_metrics,
)
from sim.referee.models import (
    MANKAI_DECLARATION_TOPIC,
    BottleState,
    DiceState,
    RefereeConfig,
    RefereeResult,
    RobotState,
    WorldSnapshot,
)
from sim.referee.report import format_markdown as format_referee_markdown
from sim.referee.scorer import (
    SCORE_AREA2_ENTRY,
    SCORE_DICE_CHANGED,
    SCORE_GOBUZAKI_BONUS,
    SCORE_MANKAI_BONUS,
    SCORE_SAKURA_PLACEMENT,
    evaluate_run,
)
from sim.worlds.field_map import (
    COMMON_ZONE_RAIL_LEFT_MIN_X,
    COMMON_ZONE_RAIL_RIGHT_MAX_X,
    COMMON_ZONES,
    FIELD_SIZE_M,
    FLOOR_THICKNESS_M,
    RED_DICE_SQUARE,
    RED_DICE_ZONE,
    RED_HERBICIDE_ZONE,
    RED_SAKURA_ZONE,
    RED_SPAWN_XY,
    WOOD_HEIGHT_M,
)
from sim.worlds.generate_field_sdf import (
    FLOOR_RGBA,
    BoxSpec,
    _render_box_xml,
    _render_object_model_xml,
    build_marking_boxes,
    build_wood_frame_boxes,
)
from sim.worlds.objects_spec import (
    OBJECT_SPECS,
    RED_WEED_BOTTLE_Y,
    RED_WEED_ZONE_CENTER_X,
    ObjectPlacement,
)

WORLD_NAME = "harurobo_full_match"
DICE_MODEL_NAME = "red_dice"
DYNAMIC_POSE_TOPIC = f"/world/{WORLD_NAME}/dynamic_pose/info"
JOINT_STATE_TOPIC = f"/world/{WORLD_NAME}/model/{ROBOT_MODEL_NAME}/joint_state"

HandSide = Literal["left", "right"]

# =============================================================================
# Active Joint Names & Command Topics (All 3 Mechanisms: 17 Active Joints)
# =============================================================================
SAKURA_LEFT_LIFT_JOINT = "sakura_lift_left_joint"
SAKURA_LEFT_SLIDE_JOINT = "sakura_slide_left_joint"
SAKURA_LEFT_FORK_JOINTS: tuple[str, str, str] = (
    "sakura_fork_left_0_joint",
    "sakura_fork_left_1_joint",
    "sakura_fork_left_2_joint",
)

SAKURA_RIGHT_LIFT_JOINT = "sakura_lift_right_joint"
SAKURA_RIGHT_SLIDE_JOINT = "sakura_slide_right_joint"
SAKURA_RIGHT_FORK_JOINTS: tuple[str, str, str] = (
    "sakura_fork_right_0_joint",
    "sakura_fork_right_1_joint",
    "sakura_fork_right_2_joint",
)

ALL_SAKURA_LEFT_JOINTS: tuple[str, ...] = (
    SAKURA_LEFT_LIFT_JOINT,
    SAKURA_LEFT_SLIDE_JOINT,
    *SAKURA_LEFT_FORK_JOINTS,
)
ALL_SAKURA_RIGHT_JOINTS: tuple[str, ...] = (
    SAKURA_RIGHT_LIFT_JOINT,
    SAKURA_RIGHT_SLIDE_JOINT,
    *SAKURA_RIGHT_FORK_JOINTS,
)
ALL_HERBICIDE_JOINTS: tuple[str, ...] = (
    HERBICIDE_SWING_JOINT,
    HERBICIDE_CLAMP_LEFT_JOINT,
    HERBICIDE_CLAMP_RIGHT_JOINT,
)
ALL_MATCH_ACTIVE_JOINTS: tuple[str, ...] = (
    *DICE_ACTIVE_JOINTS,
    *ALL_SAKURA_LEFT_JOINTS,
    *ALL_SAKURA_RIGHT_JOINTS,
    *ALL_HERBICIDE_JOINTS,
)


def joint_cmd_topic(joint_name: str) -> str:
    """Return Ignition/ROS 2 JointPositionController command topic for `joint_name`."""
    return f"/model/{ROBOT_MODEL_NAME}/joint/{joint_name}/cmd_pos"


ALL_MATCH_JOINT_CMD_TOPICS: dict[str, str] = {
    jn: joint_cmd_topic(jn) for jn in ALL_MATCH_ACTIVE_JOINTS
}

# =============================================================================
# Competition Object Layout for Full-Field Phase B Match
# =============================================================================
# Two 3-bottle 82 mm-pitch racks placed inside RED_SAKURA_ZONE (X in [0.038, 0.538],
# Y in [4.724, 5.824]) during Setting Time for simultaneous 3-bottle neck-hook pickup.
SAKURA_RACK_X_M: float = 0.450
SAKURA_LEFT_GROUP_CENTER_Y_M: float = 5.050
SAKURA_RIGHT_GROUP_CENTER_Y_M: float = 5.500

SAKURA_TARGET_BOTTLE_NAMES: tuple[str, ...] = (
    "red_sakura_01",
    "red_sakura_02",
    "red_sakura_03",
    "red_sakura_04",
    "red_sakura_05",
    "red_sakura_06",
)
WEED_BOTTLE_NAMES: tuple[str, str, str] = (
    "red_weed_01",
    "red_weed_02",
    "red_weed_03",
)
OPPONENT_WEED_BOTTLE_NAMES: tuple[str, str, str] = (
    "blue_weed_01",
    "blue_weed_02",
    "blue_weed_03",
)
BLUE_WEED_ZONE_CENTER_X: float = FIELD_SIZE_M - RED_WEED_ZONE_CENTER_X  # 3.819 m
TARGET_OPPONENT_WEED_NAME: str = "blue_weed_03"
TARGET_OPPONENT_WEED_XY_M: tuple[float, float] = (BLUE_WEED_ZONE_CENTER_X, RED_WEED_BOTTLE_Y[2])  # (3.819, 6.000)

# Target herbicide bottle placed inside RED_HERBICIDE_ZONE (X in [0.038, 0.538], Y in [5.862, 6.962])
HERBICIDE_TARGET_BOTTLE_NAME: str = "red_herbicide_01"
HERBICIDE_PICKUP_XY_M: tuple[float, float] = (0.440, RED_HERBICIDE_ZONE.center[1])  # (0.440, 6.412)

# Common zone placement plan: Zones 1..5 in order (Gobuzaki) + Zone 12 (Mankai)
TARGET_COMMON_ZONE_SEQUENCE: tuple[int, ...] = (1, 2, 3, 4, 5, 12)


@dataclass(frozen=True)
class SakuraDropSlot:
    """One scheduled sakura drop into an official Common Zone slot."""

    zone_index: int
    side: HandSide
    fork_index: int
    robot_y_m: float
    robot_yaw_rad: float
    expected_bottle_y_m: float


def build_sakura_pickup_placements() -> tuple[tuple[str, float, float], ...]:
    """Return (name, x, y) for the 6 target 3-tier sakura bottles inside RED_SAKURA_ZONE."""
    items: list[tuple[str, float, float]] = []
    # Group A (Left hand +Y at yaw=+pi/2): fork 0 (-0.082), 1 (0), 2 (+0.082) -> Y = 4.968, 5.050, 5.132
    for i, dy in enumerate(SAKURA_SLOT_OFFSETS_X_M):
        items.append((SAKURA_TARGET_BOTTLE_NAMES[i], SAKURA_RACK_X_M, SAKURA_LEFT_GROUP_CENTER_Y_M + dy))
    # Group B (Right hand -Y at yaw=-pi/2): Y = 5.418, 5.500, 5.582
    for i, dy in enumerate(SAKURA_SLOT_OFFSETS_X_M):
        items.append((SAKURA_TARGET_BOTTLE_NAMES[3 + i], SAKURA_RACK_X_M, SAKURA_RIGHT_GROUP_CENTER_Y_M + dy))
    return tuple(items)


def build_sakura_drop_plan() -> tuple[SakuraDropSlot, ...]:
    """Build collision-free 6-bottle sequential drop plan for Zones 1, 2, 3, 4, 5, 12.

    Clearance guarantees against `red_weed_01..03` (Y=2.0, 4.0, 6.0), `red_weed_div_south`
    (Y=2.962..3.000), `wall_north` (Y=6.962), and common-zone wood rungs:
    - Left hand (yaw=-pi/2, +Y points +X): world_y = robot_y - fork_offset_x
      * Zone 1 (center 1.231): fork 1 (0.000) -> robot_y = 1.231, bottle_y = 1.231
      * Zone 2 (center 1.731): fork 0 (-0.082) -> robot_y = 1.649, bottle_y = 1.731
      * Zone 3 (center 2.231): fork 2 (+0.082) -> robot_y = 2.313, bottle_y = 2.231
    - Right hand (yaw=+pi/2, -Y points +X): world_y = robot_y + fork_offset_x
      * Zone 4 (Y in [2.500, 2.962]): fork 1 (0.000) -> robot_y = 2.650, bottle_y = 2.650
      * Zone 5 (center 3.231): fork 0 (-0.082) -> robot_y = 3.313, bottle_y = 3.231
      * Zone 12 (Y in [6.500, 6.962]): fork 2 (+0.082) -> robot_y = 6.568, bottle_y = 6.650
    """
    return (
        SakuraDropSlot(1, "left", 1, 1.290, -0.5 * math.pi, 1.290),
        SakuraDropSlot(2, "left", 0, 1.675, -0.5 * math.pi, 1.757),
        SakuraDropSlot(3, "left", 2, 2.313, -0.5 * math.pi, 2.231),
        SakuraDropSlot(4, "right", 1, 2.650, 0.5 * math.pi, 2.650),
        SakuraDropSlot(5, "right", 0, 3.290, 0.5 * math.pi, 3.208),
        SakuraDropSlot(12, "right", 2, 6.568, 0.5 * math.pi, 6.650),
    )


# =============================================================================
# Pluggable Localization Interface (Swappable for LiDAR/AMCL in Future Phase)
# =============================================================================
@dataclass(frozen=True)
class RobotPose2D:
    """2D robot pose estimate in competition field frame (meters, radians)."""

    sim_time: float
    x: float
    y: float
    yaw: float


class LocalizationSource(Protocol):
    """Abstract robot pose provider decoupled from navigation and task control."""

    def get_robot_pose(self) -> RobotPose2D | EstimatedPose2D | None:
        """Return latest estimated robot 2D pose, or None if not yet available."""
        ...


class GroundTruthLocalization:
    """Gazebo ground-truth pose provider backed by `/world/.../dynamic_pose/info`."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._latest: RobotPose2D | None = None

    def update_from_object_pose(self, pose: ObjectPose) -> None:
        with self._lock:
            self._latest = RobotPose2D(
                sim_time=pose.sim_time,
                x=pose.x,
                y=pose.y,
                yaw=pose.yaw,
            )

    def get_robot_pose(self) -> RobotPose2D | None:
        with self._lock:
            return self._latest


# =============================================================================
# Closed-Loop 4-Wheel Omni Pose Controller
# =============================================================================
@dataclass(frozen=True)
class OmniControllerParams:
    """Feedback gains and saturation limits for closed-loop 4-wheel omni tracking."""

    kp_xy: float = 5.5
    kp_yaw: float = 5.5
    max_vx_mps: float = 4.00
    max_vy_mps: float = 4.00
    max_wz_rps: float = 6.60
    pos_deadband_m: float = 0.0015
    yaw_deadband_rad: float = 0.005


def compute_omni_body_cmd(
    current: RobotPose2D,
    ref_x: float,
    ref_y: float,
    ref_yaw: float,
    ref_vx_world: float = 0.0,
    ref_vy_world: float = 0.0,
    ref_wz: float = 0.0,
    params: OmniControllerParams | None = None,
) -> tuple[float, float, float]:
    """Compute body-frame `(vx_body, vy_body, wz)` command for 4-wheel omni drive."""
    cfg = params or OmniControllerParams()
    ex = ref_x - current.x
    ey = ref_y - current.y
    eyaw = _wrap_angle(ref_yaw - current.yaw)

    if (
        abs(ref_vx_world) < 1e-4
        and abs(ref_vy_world) < 1e-4
        and abs(ref_wz) < 1e-4
        and abs(ex) < cfg.pos_deadband_m
        and abs(ey) < cfg.pos_deadband_m
        and abs(eyaw) < cfg.yaw_deadband_rad
    ):
        return (0.0, 0.0, 0.0)

    vx_w = max(-cfg.max_vx_mps, min(cfg.max_vx_mps, ref_vx_world + cfg.kp_xy * ex))
    vy_w = max(-cfg.max_vy_mps, min(cfg.max_vy_mps, ref_vy_world + cfg.kp_xy * ey))
    wz = max(-cfg.max_wz_rps, min(cfg.max_wz_rps, ref_wz + cfg.kp_yaw * eyaw))

    cy = math.cos(current.yaw)
    sy = math.sin(current.yaw)
    vx_body = cy * vx_w + sy * vy_w
    vy_body = -sy * vx_w + cy * vy_w
    return (vx_body, vy_body, wz)


# =============================================================================
# Jerk-Limited S-Curve (7-Segment) & Continuous Corner-Blended Polyline Planner
# =============================================================================
def _scurve_params(
    dist: float,
    v_max: float,
    a_max: float,
    j_max: float,
) -> tuple[float, float, float, float]:
    """Compute `(t_j, t_a, t_v, j_eff)` for a symmetric 7-segment jerk-limited S-curve."""
    d = abs(dist)
    if d <= 1e-9 or v_max <= 1e-9 or a_max <= 1e-9 or j_max <= 1e-9:
        return (0.0, 0.0, 0.0, 0.0)

    v_tri = (a_max * a_max) / j_max
    if v_max <= v_tri:
        t_j = math.sqrt(v_max / j_max)
        if 2.0 * v_max * t_j <= d:
            t_v = (d - 2.0 * v_max * t_j) / v_max
            return (t_j, 0.0, t_v, j_max)
        t_j_short = (d / (2.0 * j_max)) ** (1.0 / 3.0)
        return (t_j_short, 0.0, 0.0, j_max)

    t_j = a_max / j_max
    t_a = (v_max - v_tri) / a_max
    d_acc = 0.5 * v_max * (2.0 * t_j + t_a)
    if 2.0 * d_acc <= d:
        t_v = (d - 2.0 * d_acc) / v_max
        return (t_j, t_a, t_v, j_max)

    # Solve a_max * (t_a^2 + 3*t_j*t_a + 2*t_j^2) = d for t_a >= 0
    disc = t_j * t_j + 4.0 * d / a_max
    t_a_lim = 0.5 * (-3.0 * t_j + math.sqrt(max(0.0, disc)))
    if t_a_lim >= 0.0:
        return (t_j, t_a_lim, 0.0, j_max)
    t_j_short = (d / (2.0 * j_max)) ** (1.0 / 3.0)
    return (t_j_short, 0.0, 0.0, j_max)


def scurve_move_duration(dist: float, v_max: float, a_max: float, j_max: float) -> float:
    """Return total duration (s) of a 7-segment jerk-limited S-curve move."""
    if j_max <= 1e-9:
        return trapezoid_move_duration(dist, v_max, a_max)
    t_j, t_a, t_v, _ = _scurve_params(dist, v_max, a_max, j_max)
    return 4.0 * t_j + 2.0 * t_a + t_v


def sample_scurve_move(
    local_t: float,
    start: float,
    end: float,
    v_max: float,
    a_max: float,
    j_max: float,
) -> tuple[float, float]:
    """Sample `(pos, vel)` along a symmetric 7-segment jerk-limited S-curve."""
    if j_max <= 1e-9:
        return sample_trapezoid_move(local_t, start, end, v_max, a_max)
    delta = end - start
    dist = abs(delta)
    if dist <= 1e-9:
        return (end, 0.0)
    sign = 1.0 if delta >= 0.0 else -1.0
    t_j, t_a, t_v, j_eff = _scurve_params(dist, v_max, a_max, j_max)
    total_t = 4.0 * t_j + 2.0 * t_a + t_v
    if local_t <= 0.0:
        return (start, 0.0)
    if local_t >= total_t:
        return (end, 0.0)

    a_peak = j_eff * t_j
    seg_specs = (
        (t_j, j_eff),
        (t_a, 0.0),
        (t_j, -j_eff),
        (t_v, 0.0),
        (t_j, -j_eff),
        (t_a, 0.0),
        (t_j, j_eff),
    )
    t_rem = local_t
    s = 0.0
    v = 0.0
    a = 0.0
    for dur, jerk in seg_specs:
        if dur <= 1e-12:
            continue
        if t_rem <= dur:
            dt = t_rem
            s += v * dt + 0.5 * a * dt * dt + (1.0 / 6.0) * jerk * dt * dt * dt
            v += a * dt + 0.5 * jerk * dt * dt
            return (start + sign * min(dist, max(0.0, s)), sign * max(0.0, v))
        s += v * dur + 0.5 * a * dur * dur + (1.0 / 6.0) * jerk * dur * dur * dur
        v += a * dur + 0.5 * jerk * dur * dur
        a += jerk * dur
        # Clamp tiny floating drift at flat segments
        if abs(a) < 1e-10:
            a = 0.0
        elif abs(a) > a_peak:
            a = math.copysign(a_peak, a)
        t_rem -= dur
    return (end, 0.0)


@dataclass(frozen=True)
class _PathPrimitive:
    """Line or circular fillet arc primitive parameterized by arc length."""

    kind: Literal["line", "arc"]
    s_start: float
    length: float
    x0: float
    y0: float
    tx: float
    ty: float
    cx: float = 0.0
    cy: float = 0.0
    radius: float = 0.0
    ang0: float = 0.0
    ang_dir: float = 1.0  # +1 CCW, -1 CW

    @property
    def curvature(self) -> float:
        return (1.0 / self.radius) if (self.kind == "arc" and self.radius > 1e-9) else 0.0

    def sample(self, local_s: float) -> tuple[float, float, float, float]:
        """Return `(x, y, ux, uy)` at `local_s in [0, length]`."""
        ls = min(self.length, max(0.0, local_s))
        if self.kind == "line":
            return (self.x0 + ls * self.tx, self.y0 + ls * self.ty, self.tx, self.ty)
        ang = self.ang0 + self.ang_dir * (ls / self.radius)
        ca, sa = math.cos(ang), math.sin(ang)
        x = self.cx + self.radius * ca
        y = self.cy + self.radius * sa
        ux = -self.ang_dir * sa
        uy = self.ang_dir * ca
        return (x, y, ux, uy)


@dataclass(frozen=True)
class BlendedPolylinePath:
    """Continuous corner-blended, jerk-limited 2D holonomic trajectory with simultaneous yaw."""

    waypoints: tuple[tuple[float, float], ...]
    blend_radius_m: float
    total_length_m: float
    duration_s: float
    dt_s: float
    xs: tuple[float, ...]
    ys: tuple[float, ...]
    vxs: tuple[float, ...]
    vys: tuple[float, ...]
    yaws: tuple[float, ...]
    wzs: tuple[float, ...]
    via_point_min_speed_mps: float
    peak_accel_mps2: float
    peak_jerk_mps3: float

    def sample(self, local_t: float) -> tuple[float, float, float, float, float, float]:
        """Return `(x, y, vx, vy, yaw, wz)` at `local_t in [0, duration_s]`."""
        if not self.xs:
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        if local_t <= 0.0:
            return (self.xs[0], self.ys[0], self.vxs[0], self.vys[0], self.yaws[0], self.wzs[0])
        if local_t >= self.duration_s:
            return (self.xs[-1], self.ys[-1], 0.0, 0.0, self.yaws[-1], 0.0)
        fidx = local_t / self.dt_s
        i0 = min(len(self.xs) - 2, max(0, int(fidx)))
        alpha = min(1.0, max(0.0, fidx - i0))
        i1 = i0 + 1
        x = self.xs[i0] + (self.xs[i1] - self.xs[i0]) * alpha
        y = self.ys[i0] + (self.ys[i1] - self.ys[i0]) * alpha
        vx = self.vxs[i0] + (self.vxs[i1] - self.vxs[i0]) * alpha
        vy = self.vys[i0] + (self.vys[i1] - self.vys[i0]) * alpha
        yaw = self.yaws[i0] + (self.yaws[i1] - self.yaws[i0]) * alpha
        wz = self.wzs[i0] + (self.wzs[i1] - self.wzs[i0]) * alpha
        return (x, y, vx, vy, yaw, wz)


def _build_blended_primitives(
    waypoints: Sequence[tuple[float, float]],
    blend_radius_m: float,
) -> tuple[list[_PathPrimitive], float]:
    """Convert polyline waypoints into C1-continuous line + circular fillet arc primitives."""
    pts: list[tuple[float, float]] = [waypoints[0]]
    for pt in waypoints[1:]:
        if math.hypot(pt[0] - pts[-1][0], pt[1] - pts[-1][1]) > 1e-6:
            pts.append(pt)
    if len(pts) < 2:
        return ([], 0.0)

    n = len(pts)
    trims: list[float] = [0.0] * n
    for i in range(1, n - 1):
        ax, ay = pts[i - 1]
        bx, by = pts[i]
        cx, cy = pts[i + 1]
        lin = math.hypot(bx - ax, by - ay)
        lout = math.hypot(cx - bx, cy - by)
        if lin <= 1e-6 or lout <= 1e-6:
            continue
        uix, uiy = (bx - ax) / lin, (by - ay) / lin
        uox, uoy = (cx - bx) / lout, (cy - by) / lout
        dot = max(-1.0, min(1.0, uix * uox + uiy * uoy))
        turn = math.acos(dot)
        if turn <= 1e-3 or turn >= (math.pi - 1e-3):
            continue
        trims[i] = min(blend_radius_m, 0.45 * lin, 0.45 * lout)

    prims: list[_PathPrimitive] = []
    s_acc = 0.0
    for i in range(n - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / seg_len, (by - ay) / seg_len
        t0 = trims[i]
        t1 = trims[i + 1]
        line_len = seg_len - t0 - t1
        if line_len > 1e-6:
            prims.append(
                _PathPrimitive(
                    kind="line",
                    s_start=s_acc,
                    length=line_len,
                    x0=ax + t0 * ux,
                    y0=ay + t0 * uy,
                    tx=ux,
                    ty=uy,
                )
            )
            s_acc += line_len

        if i + 1 < n - 1 and trims[i + 1] > 1e-6:
            px, py = pts[i + 1]
            nx_, ny_ = pts[i + 2]
            lout = math.hypot(nx_ - px, ny_ - py)
            uox, uoy = (nx_ - px) / lout, (ny_ - py) / lout
            dot = max(-1.0, min(1.0, ux * uox + uy * uoy))
            turn = math.acos(dot)
            cross = ux * uoy - uy * uox
            ang_dir = 1.0 if cross >= 0.0 else -1.0
            d = trims[i + 1]
            radius = d / max(1e-6, math.tan(0.5 * turn))
            # Arc start point A = P - d*u_in; normal towards arc center = (-ang_dir*uy, ang_dir*ux)
            sx = px - d * ux
            sy = py - d * uy
            nx_in = -ang_dir * uy
            ny_in = ang_dir * ux
            center_x = sx + radius * nx_in
            center_y = sy + radius * ny_in
            ang0 = math.atan2(sy - center_y, sx - center_x)
            arc_len = radius * turn
            prims.append(
                _PathPrimitive(
                    kind="arc",
                    s_start=s_acc,
                    length=arc_len,
                    x0=sx,
                    y0=sy,
                    tx=ux,
                    ty=uy,
                    cx=center_x,
                    cy=center_y,
                    radius=radius,
                    ang0=ang0,
                    ang_dir=ang_dir,
                )
            )
            s_acc += arc_len
    return (prims, s_acc)


def build_blended_polyline_path(
    waypoints: Sequence[tuple[float, float]],
    *,
    blend_radius_m: float,
    v_max: float,
    a_max: float,
    j_max: float,
    a_lat_max: float | None = None,
    yaw0: float = 0.0,
    yaw1: float | None = None,
    w_max: float = 0.0,
    alpha_max: float = 0.0,
    j_yaw_max: float = 0.0,
    min_dur: float = 0.0,
    dt_s: float = 0.005,
) -> BlendedPolylinePath:
    """Build a continuous corner-blended, curvature- & jerk-limited 2D holonomic trajectory."""
    prims, total_len = _build_blended_primitives(waypoints, blend_radius_m)
    target_yaw = yaw0 if yaw1 is None else yaw0 + _wrap_angle(yaw1 - yaw0)
    if not prims or total_len <= 1e-6:
        x0, y0 = waypoints[0]
        return BlendedPolylinePath(
            waypoints=tuple(waypoints),
            blend_radius_m=blend_radius_m,
            total_length_m=0.0,
            duration_s=0.0,
            dt_s=dt_s,
            xs=(x0,),
            ys=(y0,),
            vxs=(0.0,),
            vys=(0.0,),
            yaws=(target_yaw,),
            wzs=(0.0,),
            via_point_min_speed_mps=0.0,
            peak_accel_mps2=0.0,
            peak_jerk_mps3=0.0,
        )

    def _sample_geom(s_val: float) -> tuple[float, float, float, float, float]:
        sc = min(total_len, max(0.0, s_val))
        for p in prims:
            if sc <= p.s_start + p.length + 1e-9:
                x, y, ux, uy = p.sample(sc - p.s_start)
                return (x, y, ux, uy, p.curvature)
        p = prims[-1]
        x, y, ux, uy = p.sample(p.length)
        return (x, y, ux, uy, p.curvature)

    # 1. Arc-length speed envelope with curvature lateral-acceleration cap
    a_corner = a_lat_max if a_lat_max is not None else a_max
    ds = 0.005
    n_grid = max(4, int(math.ceil(total_len / ds)) + 1)
    ds_eff = total_len / (n_grid - 1)
    v_cap = [v_max] * n_grid
    v_cap[0] = 0.0
    v_cap[-1] = 0.0
    for k in range(1, n_grid - 1):
        _, _, _, _, kappa = _sample_geom(k * ds_eff)
        if kappa > 1e-6:
            v_cap[k] = min(v_cap[k], math.sqrt(a_corner / kappa))

    # Expand corner speed caps slightly by half the FIR smoothing distance so smoothed speed
    # stays strictly <= sqrt(a_corner / kappa) throughout every circular fillet arc.
    j_lim = max(0.5, j_max)
    t_fir = max(dt_s, a_max / j_lim)
    v_lim = list(v_cap)
    for k in range(1, n_grid - 1):
        if v_cap[k] < v_max - 1e-6:
            pad_m = 0.5 * v_cap[k] * t_fir
            pad_k = int(math.ceil(pad_m / ds_eff))
            lo = max(1, k - pad_k)
            hi = min(n_grid - 2, k + pad_k)
            vc = v_cap[k]
            for j_idx in range(lo, hi + 1):
                if vc < v_lim[j_idx]:
                    v_lim[j_idx] = vc

    # Forward-backward feasibility pass (exact time-optimal for a_plan)
    a_plan = 0.92 * a_max
    for k in range(1, n_grid):
        v_lim[k] = min(v_lim[k], math.sqrt(v_lim[k - 1] * v_lim[k - 1] + 2.0 * a_plan * ds_eff))
    for k in range(n_grid - 2, -1, -1):
        v_lim[k] = min(v_lim[k], math.sqrt(v_lim[k + 1] * v_lim[k + 1] + 2.0 * a_plan * ds_eff))

    # 2. Exact analytical time mapping of v_lim[k] over s_k = k * ds_eff:
    # dt_k = 2 * ds_eff / (v_lim[k] + v_lim[k+1]) is exact for piecewise-constant acceleration!
    t_grid: list[float] = [0.0]
    for k in range(n_grid - 1):
        v_sum = max(1e-4, v_lim[k] + v_lim[k + 1])
        t_grid.append(t_grid[-1] + (2.0 * ds_eff) / v_sum)
    t_raw_total = t_grid[-1]
    n_raw = max(2, int(math.ceil(t_raw_total / dt_s)) + 1)
    v_raw: list[float] = []
    g_idx = 0
    for i in range(n_raw):
        tq = min(t_raw_total, i * dt_s)
        while g_idx < n_grid - 2 and t_grid[g_idx + 1] < tq:
            g_idx += 1
        span = max(1e-9, t_grid[g_idx + 1] - t_grid[g_idx])
        frac_t = min(1.0, max(0.0, (tq - t_grid[g_idx]) / span))
        v_raw.append(v_lim[g_idx] + (v_lim[g_idx + 1] - v_lim[g_idx]) * frac_t)
    v_raw[0] = 0.0
    v_raw[-1] = 0.0

    # 3. Exact FIR boxcar convolution of width m = ceil(t_fir / dt_s) -> C2 jerk-limited profile
    # Convolution preserves integral(v dt) == total_len and guarantees |a| <= a_max, |j| <= j_max.
    m = max(1, int(math.ceil(t_fir / dt_s)))
    padded = [0.0] * (m - 1) + v_raw + [0.0] * (m - 1)
    v_hist: list[float] = []
    win_sum = 0.0
    for i, val in enumerate(padded):
        win_sum += val
        if i >= m:
            win_sum -= padded[i - m]
        if i >= m - 1:
            v_hist.append(win_sum / m)
    v_hist[0] = 0.0
    v_hist[-1] = 0.0

    # Integrate smoothed v_hist to exact arc-length s_hist (renormalizing tiny float drift)
    s_hist: list[float] = [0.0]
    for i in range(1, len(v_hist)):
        s_hist.append(s_hist[-1] + 0.5 * (v_hist[i - 1] + v_hist[i]) * dt_s)
    if s_hist[-1] > 1e-9:
        scale = total_len / s_hist[-1]
        s_hist = [min(total_len, sv * scale) for sv in s_hist]
        v_hist = [vv * scale for vv in v_hist]
    s_hist[-1] = total_len
    v_hist[-1] = 0.0
    a_hist: list[float] = [0.0] + [
        (v_hist[i] - v_hist[i - 1]) / dt_s for i in range(1, len(v_hist))
    ]

    # Check simultaneous yaw rotation duration & min_dur
    dyaw = target_yaw - yaw0
    dur_rot = (
        scurve_move_duration(abs(dyaw), w_max, alpha_max, j_yaw_max if j_yaw_max > 0.0 else alpha_max * 5.0)
        if (abs(dyaw) > 1e-6 and w_max > 0.0 and alpha_max > 0.0)
        else 0.0
    )
    trans_dur = (len(s_hist) - 1) * dt_s
    total_dur = max(trans_dur, dur_rot, min_dur)
    while (len(s_hist) - 1) * dt_s < total_dur - 1e-9:
        s_hist.append(total_len)
        v_hist.append(0.0)
        a_hist.append(0.0)
    total_dur = (len(s_hist) - 1) * dt_s

    xs: list[float] = []
    ys: list[float] = []
    vxs: list[float] = []
    vys: list[float] = []
    yaws: list[float] = []
    wzs: list[float] = []
    peak_acc = 0.0
    peak_jerk = 0.0
    j_yaw_eff = j_yaw_max if j_yaw_max > 0.0 else max(1.0, alpha_max * 5.0)

    for idx, (sk, vk, ak) in enumerate(zip(s_hist, v_hist, a_hist)):
        t_k = idx * dt_s
        x, y, ux, uy, kappa = _sample_geom(sk)
        xs.append(x)
        ys.append(y)
        vxs.append(vk * ux)
        vys.append(vk * uy)
        a_cent = vk * vk * kappa
        peak_acc = max(peak_acc, math.hypot(ak, a_cent))
        if idx > 0:
            peak_jerk = max(peak_jerk, abs(ak - a_hist[idx - 1]) / dt_s)
        if abs(dyaw) > 1e-6 and w_max > 0.0 and alpha_max > 0.0:
            yp, wz = sample_scurve_move(t_k, yaw0, target_yaw, w_max, alpha_max, j_yaw_eff)
        else:
            yp, wz = target_yaw, 0.0
        yaws.append(yp)
        wzs.append(wz)

    # Measure minimum speed when passing closest to interior via-points
    via_min_v = v_max
    if len(waypoints) > 2:
        for vp in waypoints[1:-1]:
            best_i = min(range(len(xs)), key=lambda i: math.hypot(xs[i] - vp[0], ys[i] - vp[1]))
            via_min_v = min(via_min_v, math.hypot(vxs[best_i], vys[best_i]))
    else:
        via_min_v = max(v_hist) if v_hist else 0.0

    return BlendedPolylinePath(
        waypoints=tuple(waypoints),
        blend_radius_m=blend_radius_m,
        total_length_m=total_len,
        duration_s=total_dur,
        dt_s=dt_s,
        xs=tuple(xs),
        ys=tuple(ys),
        vxs=tuple(vxs),
        vys=tuple(vys),
        yaws=tuple(yaws),
        wzs=tuple(wzs),
        via_point_min_speed_mps=via_min_v,
        peak_accel_mps2=peak_acc,
        peak_jerk_mps3=peak_jerk,
    )


# =============================================================================
# Full-Field Match Parameters & Deterministic Trajectory Planner
# =============================================================================
def _default_match_dice_params() -> DiceRotatorParams:
    """Proven dice rotator timings matching 5/5 CI repeatability (lift<=0.40 m/s, full clamp squeeze)."""
    return DiceRotatorParams(
        approach_max_speed_mps=0.65,
        approach_accel_mps2=1.60,
        settle_sec=0.04,
        open_clamp_sec=0.14,
        approach_settle_sec=0.06,
        lower_to_grasp_sec=0.35,
        grasp_close_sec=0.32,
        grasp_settle_sec=0.18,
        lift_to_rotate_sec=0.38,
        lift_hold_sec=0.08,
        wrist_rotate_speed_rps=2.30,
        wrist_rotate_min_sec=0.26,
        rotate_settle_sec=0.12,
        lower_to_place_sec=0.38,
        place_settle_sec=0.10,
        release_open_sec=0.16,
        release_settle_sec=0.06,
        retreat_lift_sec=0.26,
        final_observe_sec=0.25,
    )


def _default_match_sakura_params() -> SakuraHandParams:
    """Proven sakura hand timings with full slide/lift settle margin before lowering and fork pull."""
    return SakuraHandParams(
        pickup_lower_sec=0.31,
        pickup_slide_engage_sec=0.22,
        pickup_engage_settle_sec=0.06,
        pickup_lift_sec=0.32,
        pickup_slide_retract_sec=0.22,
        pickup_hold_sec=0.04,
        drop_slide_deploy_sec=0.34,
        drop_lower_sec=0.33,
        drop_pre_release_settle_sec=0.06,
        drop_fork_retract_sec=0.16,
        drop_post_release_settle_sec=0.12,
        drop_lift_after_sec=0.30,
        drop_slide_retract_sec=0.30,
    )


def _default_match_herbicide_params() -> HerbicideThrowParams:
    """Upward parabolic herbicide throw parameters for diagonal on-route shooting across Common Zone.

    With PR #32 lower support rib at windup=+198 deg (within 200 deg URDF limit), releasing at
    +160 deg gives U-groove exit direction +38 deg upward, producing a positive upward parabolic
    launch (~+35..+39 deg) from (2.435, 6.412) aimed diagonally at blue_weed_03 (3.819, 6.000),
    clearing red_weed_03 horizontally by 190 mm and Common Zone wood frames vertically.
    """
    return HerbicideThrowParams(
        windup_angle_deg=198.0,
        release_angle_deg=160.0,
        approach_speed_mps=0.25,
        approach_settle_sec=0.04,
        clamp_close_sec=0.15,
        windup_omega_radps=5.00,
        windup_hold_sec=0.05,
        preopen_hold_sec=0.12,
        throw_omega_radps=15.0,
        post_release_observe_sec=0.45,
    )


@dataclass(frozen=True)
class FullMatchParams:
    """Parameters governing the full-field Phase B autonomous match sequence."""

    dice_scenario: str = "face6_minus_y_plus90"
    localization_mode: Literal["sensor", "ground_truth"] = "sensor"
    sensor_noise: SensorNoiseConfig = SensorNoiseConfig()
    ekf_config: EkfLocalizerConfig = EkfLocalizerConfig()
    lidar_scan_period_s: float = 0.08
    max_pos_rmse_mm: float = 15.0
    max_yaw_rmse_deg: float = 1.5
    max_match_duration_s: float = 60.0
    min_throw_launch_angle_deg: float = 10.0
    min_throw_rail_clearance_x_m: float = 0.65
    dice_params: DiceRotatorParams = field(default_factory=_default_match_dice_params)
    sakura_params: SakuraHandParams = field(default_factory=_default_match_sakura_params)
    herbicide_params: HerbicideThrowParams = field(default_factory=_default_match_herbicide_params)
    omni_params: OmniControllerParams = OmniControllerParams()

    # Phase-specific 4-wheel omni navigation speed, accel, jerk, and corner-blending profiles:
    # - Unloaded: fast continuous corner-blended traversal strictly within OmniControllerParams
    #   velocity caps (max_vx/vy=3.00 m/s, max_wz=4.80 rad/s -> zero saturation lag)
    # - Loaded 6-bottle sakura transport: continuous corner-blended slalom with gentle lateral
    #   acceleration (<= 0.92 m/s^2, <= 0.094 G) and smooth jerk limit to keep all 6 bottles seated
    nav_unloaded_speed_mps: float = 3.85
    nav_unloaded_accel_mps2: float = 8.40
    nav_unloaded_jerk_mps3: float = 48.0
    nav_unloaded_blend_radius_m: float = 0.30
    nav_loaded_speed_mps: float = 2.75
    nav_loaded_accel_mps2: float = 2.05
    nav_loaded_jerk_mps3: float = 9.00
    nav_loaded_blend_radius_m: float = 0.28
    nav_loaded_slalom_speed_mps: float = 2.20
    nav_loaded_slalom_accel_mps2: float = 1.38
    nav_loaded_slalom_lat_accel_mps2: float = 0.98
    nav_loaded_slalom_jerk_mps3: float = 6.00
    nav_step_speed_mps: float = 1.35
    nav_step_accel_mps2: float = 1.25
    nav_step_jerk_mps3: float = 5.80
    turn_unloaded_speed_rps: float = 6.30
    turn_unloaded_accel_rps2: float = 15.00
    turn_unloaded_jerk_rps3: float = 65.0
    turn_loaded_speed_rps: float = 1.42
    turn_loaded_accel_rps2: float = 2.40
    turn_loaded_jerk_rps3: float = 9.80

    # Key field coordinates (meters)
    common_corridor_x_m: float = 2.760
    common_drop_robot_x_m: float = 3.070
    sakura_pickup_robot_x_m: float = SAKURA_RACK_X_M + SAKURA_BASE_BOTTLE_Y_M + 0.080  # 0.827 m
    # Diagonal on-route shooting pose along Red Herbicide Zone exit corridor (Y=6.412 m):
    # clears red_weed_03 (3.181, 6.000) horizontally by 190 mm while hitting blue_weed_03 (3.819, 6.000).
    herbicide_shoot_x_m: float = 2.435
    herbicide_shoot_y_m: float = HERBICIDE_PICKUP_XY_M[1]

    # Herbicide deploy / restow / settle durations (seconds)
    herbicide_deploy_sec: float = 0.36
    herbicide_deploy_settle_sec: float = 0.02
    herbicide_shoot_settle_sec: float = 0.16
    herbicide_restow_sec: float = 0.10

    # Settle / declaration durations (seconds)
    startup_settle_sec: float = 0.06
    waypoint_settle_sec: float = 0.01
    dice_restow_sec: float = 0.15
    mankai_declare_hold_sec: float = 0.12

    # Position convergence gate before precision mechanism operations (sim_time synced, sensor-only)
    converge_pos_tol_m: float = 0.008
    converge_yaw_tol_rad: float = math.radians(1.0)
    converge_max_wait_s: float = 1.00

    # Physics (1.0 ms matches proven real-time factor in headless CI & WSL2 GUI)
    physics_step_sec: float = 0.001

    @property
    def common_drop_slide_m(self) -> float:
        """Slide stroke placing bottle center at Common Zone X=3.500 m."""
        return 3.500 - self.common_drop_robot_x_m - SAKURA_BASE_BOTTLE_Y_M

    @property
    def herbicide_pickup_robot_xy_m(self) -> tuple[float, float]:
        """Robot (x, y) when facing west (yaw=pi) with bottle engaged in 29 mm U-groove."""
        x_local, _ = herbicide_pickup_bottle_xy_local()
        return (HERBICIDE_PICKUP_XY_M[0] + x_local, HERBICIDE_PICKUP_XY_M[1])

    @property
    def herbicide_approach_robot_xy_m(self) -> tuple[float, float]:
        """Robot (x, y) facing west (yaw=pi), 60 mm forward (west) before backing into bottle."""
        px, py = self.herbicide_pickup_robot_xy_m
        return (px - self.herbicide_params.approach_offset_x_m, py)

    @property
    def herbicide_shoot_robot_xy_m(self) -> tuple[float, float]:
        """On-route diagonal shooting pose at (2.435, 6.412) avoiding red_weed_03 line of fire."""
        return (self.herbicide_shoot_x_m, self.herbicide_shoot_y_m)

    @property
    def herbicide_shoot_yaw_rad(self) -> float:
        """Diagonal aim yaw pointing from shoot position to opponent `blue_weed_03`."""
        return math.atan2(
            TARGET_OPPONENT_WEED_XY_M[1] - self.herbicide_shoot_y_m,
            TARGET_OPPONENT_WEED_XY_M[0] - self.herbicide_shoot_x_m,
        )


@dataclass(frozen=True)
class HandCommand:
    """Command setpoints for one 3-bottle sakura hand (left or right)."""

    lift_m: float = 0.0
    slide_m: float = 0.0
    forks_m: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class DiceCommand:
    """Command setpoints for the 4 rear dice mechanism joints."""

    lift_m: float = 0.0
    wrist_roll_rad: float = 0.0
    clamp_m: float = 0.0


@dataclass(frozen=True)
class FullMatchSetpoint:
    """Complete instantaneous command setpoint for base + 17 active joints + Mankai flag."""

    phase: str
    robot_ref_x_m: float
    robot_ref_y_m: float
    robot_ref_yaw_rad: float
    robot_ref_vx_mps: float
    robot_ref_vy_mps: float
    robot_ref_wz_rps: float
    dice: DiceCommand
    sakura_left: HandCommand
    sakura_right: HandCommand
    herbicide: HerbicideArmCommand = HerbicideArmCommand()
    declare_mankai: bool = False
    done: bool = False


HerbicideHoldMode = Literal["stowed", "pickup_open", "windup_carry"]


@dataclass(frozen=True)
class TimelineSegment:
    """One atomic time-bounded segment in the deterministic Phase B match plan."""

    phase: str
    kind: Literal[
        "hold",
        "move",
        "polyline",
        "turn",
        "dice_sequence",
        "dice_restow",
        "sakura_pickup",
        "sakura_drop",
        "herbicide_deploy",
        "herbicide_pickup_windup",
        "herbicide_throw",
        "herbicide_restow",
        "declare_mankai",
    ]
    t_start: float
    t_end: float
    x0: float
    y0: float
    yaw0: float
    x1: float
    y1: float
    yaw1: float
    v_max: float = 0.0
    a_max: float = 0.0
    j_max: float = 0.0
    w_max: float = 0.0
    alpha_max: float = 0.0
    j_yaw_max: float = 0.0
    polyline: BlendedPolylinePath | None = None
    side: HandSide | None = None
    fork_index: int = -1
    left_forks_before: tuple[float, float, float] = (0.0, 0.0, 0.0)
    right_forks_before: tuple[float, float, float] = (0.0, 0.0, 0.0)
    slide_target: float = 0.0
    dice_roll_from: float = 0.0
    dice_clamp_from: float = 0.0
    herbicide_mode: HerbicideHoldMode = "stowed"
    herbicide_mode_start: HerbicideHoldMode | None = None
    dice_restow_parallel: bool = False
    converge_before: bool = False


@dataclass(frozen=True)
class FullMatchPlan:
    """Complete precomputed Phase B match schedule with phase boundaries."""

    dice_plan: DiceActionPlan
    drop_slots: tuple[SakuraDropSlot, ...]
    segments: tuple[TimelineSegment, ...]
    phase_bounds: dict[str, tuple[float, float]]
    total_duration_s: float


def _lerp(a: float, b: float, frac: float) -> float:
    f = min(1.0, max(0.0, frac))
    return a + (b - a) * f


def _sakura_pickup_duration(sp: SakuraHandParams) -> float:
    return (
        sp.pickup_lower_sec
        + sp.pickup_slide_engage_sec
        + sp.pickup_engage_settle_sec
        + sp.pickup_lift_sec
        + sp.pickup_slide_retract_sec
        + sp.pickup_hold_sec
    )


def _sakura_drop_duration(sp: SakuraHandParams) -> float:
    return (
        sp.drop_slide_deploy_sec
        + sp.drop_lower_sec
        + sp.drop_pre_release_settle_sec
        + sp.drop_fork_retract_sec
        + sp.drop_post_release_settle_sec
        + sp.drop_lift_after_sec
        + sp.drop_slide_retract_sec
    )


def build_full_match_plan(
    params: FullMatchParams,
    *,
    dice_initial_rpy: tuple[float, float, float] | None = None,
) -> FullMatchPlan:
    """Compile the complete collision-free Phase B match timeline in strict task order:

    1. Exit Start Zone -> Dice rotation to face '6' (+20 pt)
    2. Herbicide bottle pickup -> On-route upward parabolic throw (topple blue_weed_03)
    3. Dual-hand 6-bottle sakura pickup -> Common Zones 1, 2, 3, 4, 5, 12 placement (+460 pt)
    4. Mankai declaration (`/referee/mankai_declaration`) -> scoring complete (<= 60 s)
    """
    rpy = (
        dice_initial_rpy
        if dice_initial_rpy is not None
        else STANDARD_DICE_SCENARIOS[params.dice_scenario]
    )
    dice_xy = RED_DICE_SQUARE.center
    dice_plan = plan_dice_rotation(
        rpy[0],
        rpy[1],
        rpy[2],
        target_face=6,
        preferred_approach="area1_west",
        dice_xy=dice_xy,
        params=params.dice_params,
        scenario_name=params.dice_scenario,
    )
    drop_slots = build_sakura_drop_plan()

    sp = params.sakura_params
    dp = params.dice_params
    hp = params.herbicide_params
    f_hold = sp.fork_hold_m
    f_ret = sp.fork_retract_m

    segments: list[TimelineSegment] = []
    t = 0.0
    cur_x, cur_y = RED_SPAWN_XY
    cur_yaw = 0.0
    left_forks: tuple[float, float, float] = (f_hold, f_hold, f_hold)
    right_forks: tuple[float, float, float] = (f_hold, f_hold, f_hold)

    def add_hold(
        phase: str,
        dur: float,
        *,
        herb_mode: HerbicideHoldMode = "stowed",
    ) -> None:
        nonlocal t
        if dur <= 1e-9:
            return
        segments.append(
            TimelineSegment(
                phase=phase,
                kind="hold",
                t_start=t,
                t_end=t + dur,
                x0=cur_x,
                y0=cur_y,
                yaw0=cur_yaw,
                x1=cur_x,
                y1=cur_y,
                yaw1=cur_yaw,
                left_forks_before=left_forks,
                right_forks_before=right_forks,
                herbicide_mode=herb_mode,
            )
        )
        t += dur

    def add_move(
        phase: str,
        tx: float,
        ty: float,
        v_max: float,
        a_max: float,
        settle: float = 0.0,
        *,
        j_max: float = 0.0,
        tyaw: float | None = None,
        w_max: float = 0.0,
        alpha_max: float = 0.0,
        j_yaw_max: float = 0.0,
        herb_mode: HerbicideHoldMode = "stowed",
        herb_mode_start: HerbicideHoldMode | None = None,
        dice_restow_from: tuple[float, float] | None = None,
        min_dur: float = 0.0,
    ) -> None:
        nonlocal t, cur_x, cur_y, cur_yaw
        dist = math.hypot(tx - cur_x, ty - cur_y)
        dur_trans = scurve_move_duration(dist, v_max, a_max, j_max)
        dyaw = 0.0 if tyaw is None else _wrap_angle(tyaw - cur_yaw)
        dur_rot = (
            scurve_move_duration(abs(dyaw), w_max, alpha_max, j_yaw_max)
            if (abs(dyaw) > 1e-6 and w_max > 0.0 and alpha_max > 0.0)
            else 0.0
        )
        dur = max(dur_trans, dur_rot, min_dur)
        if dur > 1e-9:
            segments.append(
                TimelineSegment(
                    phase=phase,
                    kind="move",
                    t_start=t,
                    t_end=t + dur,
                    x0=cur_x,
                    y0=cur_y,
                    yaw0=cur_yaw,
                    x1=tx,
                    y1=ty,
                    yaw1=cur_yaw + dyaw,
                    v_max=v_max,
                    a_max=a_max,
                    j_max=j_max,
                    w_max=w_max,
                    alpha_max=alpha_max,
                    j_yaw_max=j_yaw_max,
                    left_forks_before=left_forks,
                    right_forks_before=right_forks,
                    herbicide_mode=herb_mode,
                    herbicide_mode_start=herb_mode_start,
                    dice_restow_parallel=dice_restow_from is not None,
                    dice_roll_from=dice_restow_from[0] if dice_restow_from is not None else 0.0,
                    dice_clamp_from=dice_restow_from[1] if dice_restow_from is not None else 0.0,
                )
            )
            t += dur
            cur_x, cur_y = tx, ty
            if tyaw is not None:
                cur_yaw = _wrap_angle(tyaw)
        if settle > 1e-9:
            add_hold(phase, settle, herb_mode=herb_mode)

    def add_polyline(
        phase: str,
        via_and_end_xy: Sequence[tuple[float, float]],
        *,
        blend_radius_m: float,
        v_max: float,
        a_max: float,
        j_max: float,
        a_lat_max: float | None = None,
        settle: float = 0.0,
        tyaw: float | None = None,
        w_max: float = 0.0,
        alpha_max: float = 0.0,
        j_yaw_max: float = 0.0,
        herb_mode: HerbicideHoldMode = "stowed",
        herb_mode_start: HerbicideHoldMode | None = None,
        dice_restow_from: tuple[float, float] | None = None,
        min_dur: float = 0.0,
    ) -> None:
        nonlocal t, cur_x, cur_y, cur_yaw
        waypoints = [(cur_x, cur_y), *via_and_end_xy]
        poly = build_blended_polyline_path(
            waypoints,
            blend_radius_m=blend_radius_m,
            v_max=v_max,
            a_max=a_max,
            j_max=j_max,
            a_lat_max=a_lat_max,
            yaw0=cur_yaw,
            yaw1=tyaw,
            w_max=w_max,
            alpha_max=alpha_max,
            j_yaw_max=j_yaw_max,
            min_dur=min_dur,
        )
        if poly.duration_s > 1e-9:
            tx, ty = waypoints[-1]
            dyaw = 0.0 if tyaw is None else _wrap_angle(tyaw - cur_yaw)
            segments.append(
                TimelineSegment(
                    phase=phase,
                    kind="polyline",
                    t_start=t,
                    t_end=t + poly.duration_s,
                    x0=cur_x,
                    y0=cur_y,
                    yaw0=cur_yaw,
                    x1=tx,
                    y1=ty,
                    yaw1=cur_yaw + dyaw,
                    v_max=v_max,
                    a_max=a_max,
                    j_max=j_max,
                    w_max=w_max,
                    alpha_max=alpha_max,
                    j_yaw_max=j_yaw_max,
                    polyline=poly,
                    left_forks_before=left_forks,
                    right_forks_before=right_forks,
                    herbicide_mode=herb_mode,
                    herbicide_mode_start=herb_mode_start,
                    dice_restow_parallel=dice_restow_from is not None,
                    dice_roll_from=dice_restow_from[0] if dice_restow_from is not None else 0.0,
                    dice_clamp_from=dice_restow_from[1] if dice_restow_from is not None else 0.0,
                )
            )
            t += poly.duration_s
            cur_x, cur_y = tx, ty
            if tyaw is not None:
                cur_yaw = _wrap_angle(tyaw)
        if settle > 1e-9:
            add_hold(phase, settle, herb_mode=herb_mode)

    def add_turn(
        phase: str,
        tyaw: float,
        w_max: float,
        alpha_max: float,
        settle: float = 0.03,
        *,
        j_yaw_max: float = 0.0,
        herb_mode: HerbicideHoldMode = "stowed",
    ) -> None:
        nonlocal t, cur_yaw
        dyaw = _wrap_angle(tyaw - cur_yaw)
        dur = scurve_move_duration(abs(dyaw), w_max, alpha_max, j_yaw_max)
        if dur > 1e-9:
            segments.append(
                TimelineSegment(
                    phase=phase,
                    kind="turn",
                    t_start=t,
                    t_end=t + dur,
                    x0=cur_x,
                    y0=cur_y,
                    yaw0=cur_yaw,
                    x1=cur_x,
                    y1=cur_y,
                    yaw1=cur_yaw + dyaw,
                    v_max=w_max,
                    a_max=alpha_max,
                    j_max=j_yaw_max,
                    left_forks_before=left_forks,
                    right_forks_before=right_forks,
                    herbicide_mode=herb_mode,
                )
            )
            t += dur
            cur_yaw = _wrap_angle(tyaw)
        if settle > 1e-9:
            add_hold(phase, settle, herb_mode=herb_mode)

    vu, au, ju = (
        params.nav_unloaded_speed_mps,
        params.nav_unloaded_accel_mps2,
        params.nav_unloaded_jerk_mps3,
    )
    vl, al, jl = (
        params.nav_loaded_speed_mps,
        params.nav_loaded_accel_mps2,
        params.nav_loaded_jerk_mps3,
    )
    vs, as_, js = (
        params.nav_step_speed_mps,
        params.nav_step_accel_mps2,
        params.nav_step_jerk_mps3,
    )
    wu, alphau, jwu = (
        params.turn_unloaded_speed_rps,
        params.turn_unloaded_accel_rps2,
        params.turn_unloaded_jerk_rps3,
    )
    wl, alphal, jwl = (
        params.turn_loaded_speed_rps,
        params.turn_loaded_accel_rps2,
        params.turn_loaded_jerk_rps3,
    )
    ru = params.nav_unloaded_blend_radius_m
    rl = params.nav_loaded_blend_radius_m

    # =========================================================================
    # Phase 0: Startup settle in Red Start Zone
    # =========================================================================
    add_hold("startup_settle", params.startup_settle_sec)

    # =========================================================================
    # Task 1: Exit Start Zone -> Dice Rotation to Face "6" (+20 pt)
    # =========================================================================
    # Exit Area 1 straight east (yaw=0) past red_area1_divider (X=1.638), then sweep north
    # to Y=0.620 while rotating 180 deg into dice standoff (guarantees zero wall_south contact)
    add_move("exit_start_to_dice", 1.850, 0.388, vu, au, j_max=ju)
    add_move(
        "exit_start_to_dice",
        2.150,
        0.600,
        vu,
        au,
        j_max=ju,
        tyaw=dice_plan.robot_yaw_rad,
        w_max=wu,
        alpha_max=alphau,
        j_yaw_max=jwu,
    )
    add_move(
        "exit_start_to_dice",
        dice_plan.standoff_robot_xy[0],
        dice_plan.standoff_robot_xy[1],
        vu,
        au,
        settle=0.04,
        j_max=ju,
    )

    dice_ts = compute_dice_phase_timestamps(dice_plan, dp)
    dice_dur = dice_ts.t_end_phase2
    segments.append(
        TimelineSegment(
            phase="dice_rotation",
            kind="dice_sequence",
            t_start=t,
            t_end=t + dice_dur,
            x0=cur_x,
            y0=cur_y,
            yaw0=cur_yaw,
            x1=dice_plan.retreat_robot_xy[0],
            y1=dice_plan.retreat_robot_xy[1],
            yaw1=dice_plan.robot_yaw_rad,
            left_forks_before=left_forks,
            right_forks_before=right_forks,
            converge_before=True,
        )
    )
    t += dice_dur
    cur_x, cur_y = dice_plan.retreat_robot_xy
    cur_yaw = dice_plan.robot_yaw_rad
    end_dice_cmd = compute_dice_command_profile(dice_dur + 0.1, dice_plan, dp, max_phase=3)

    # =========================================================================
    # Task 2: Herbicide Pickup -> Diagonal On-Route Upward Parabolic Throw
    # =========================================================================
    hx_app, hy_app = params.herbicide_approach_robot_xy_m
    hx_pick, hy_pick = params.herbicide_pickup_robot_xy_m
    sx_shoot, sy_shoot = params.herbicide_shoot_robot_xy_m
    shoot_yaw = params.herbicide_shoot_yaw_rad

    # Continuous corner-blended east-corridor sprint north while restowing dice wrist in parallel
    add_polyline(
        "navigate_to_herbicide_zone",
        [
            (2.350, 0.382),
            (2.350, hy_app),
        ],
        blend_radius_m=ru,
        v_max=vu,
        a_max=au,
        j_max=ju,
        a_lat_max=au * 0.85,
        tyaw=math.pi,
        w_max=wu,
        alpha_max=alphau,
        j_yaw_max=jwu,
        dice_restow_from=(end_dice_cmd.wrist_roll_rad, end_dice_cmd.clamp_m),
        min_dur=params.dice_restow_sec,
    )
    # Drive straight west to herbicide approach point while deploying swing arm in parallel
    add_move(
        "pickup_herbicide",
        hx_app,
        hy_app,
        vu,
        au,
        settle=params.herbicide_deploy_settle_sec,
        j_max=ju,
        herb_mode="pickup_open",
        herb_mode_start="stowed",
        min_dur=params.herbicide_deploy_sec,
    )

    # Back 60 mm into herbicide bottle neck to engage 29 mm U-groove
    add_move(
        "pickup_herbicide",
        hx_pick,
        hy_pick,
        hp.approach_speed_mps,
        0.80,
        settle=0.0,
        j_max=4.0,
        herb_mode="pickup_open",
    )

    # Clamp close (-4 deg) & windup to +198 deg
    herb_pick_dur = herbicide_pickup_windup_duration(hp)
    segments.append(
        TimelineSegment(
            phase="pickup_herbicide",
            kind="herbicide_pickup_windup",
            t_start=t,
            t_end=t + herb_pick_dur,
            x0=cur_x,
            y0=cur_y,
            yaw0=cur_yaw,
            x1=cur_x,
            y1=cur_y,
            yaw1=cur_yaw,
            left_forks_before=left_forks,
            right_forks_before=right_forks,
            herbicide_mode="windup_carry",
            converge_before=True,
        )
    )
    t += herb_pick_dur

    # Exit Herbicide Zone straight east along Y=6.412 m (zero detour!) to diagonal shoot pose
    # (2.435, 6.412, yaw=-16.58 deg), clearing red_weed_03 horizontally by 190 mm:
    # 1) Smooth carry + rotation to shoot_yaw by X=2.120 (w<=1.80 rad/s keeps bottle centered)
    # 2) Straight final step along +X at fixed shoot_yaw to settle bottle cleanly before pre-open
    add_move(
        "navigate_to_throw_point",
        2.285,
        sy_shoot,
        1.75,
        2.00,
        j_max=7.0,
        tyaw=shoot_yaw,
        w_max=1.85,
        alpha_max=3.10,
        j_yaw_max=12.0,
        herb_mode="windup_carry",
    )
    add_move(
        "navigate_to_throw_point",
        sx_shoot,
        sy_shoot,
        1.30,
        2.00,
        settle=params.herbicide_shoot_settle_sec,
        j_max=9.0,
        herb_mode="windup_carry",
    )

    # Execute upward parabolic throw (+198 deg -> +160 deg) across Common Zone & restow arm
    herb_throw_dur = herbicide_throw_duration(hp)
    segments.append(
        TimelineSegment(
            phase="throw_herbicide",
            kind="herbicide_throw",
            t_start=t,
            t_end=t + herb_throw_dur,
            x0=cur_x,
            y0=cur_y,
            yaw0=cur_yaw,
            x1=cur_x,
            y1=cur_y,
            yaw1=cur_yaw,
            left_forks_before=left_forks,
            right_forks_before=right_forks,
            herbicide_mode="stowed",
            converge_before=True,
        )
    )
    t += herb_throw_dur

    segments.append(
        TimelineSegment(
            phase="throw_herbicide",
            kind="herbicide_restow",
            t_start=t,
            t_end=t + params.herbicide_restow_sec,
            x0=cur_x,
            y0=cur_y,
            yaw0=cur_yaw,
            x1=cur_x,
            y1=cur_y,
            yaw1=cur_yaw,
            left_forks_before=left_forks,
            right_forks_before=right_forks,
            herbicide_mode="stowed",
        )
    )
    t += params.herbicide_restow_sec

    # =========================================================================
    # Task 3: Dual-Hand 6-Bottle Sakura Pickup -> Common Zone 1..5, 12 Placement
    # =========================================================================
    # Unloaded high-speed continuous corner-blended slalom (NO stop-and-go at via-points!)
    add_polyline(
        "navigate_to_sakura_zone",
        [
            (2.050, 1.350),
            (1.100, 1.350),
            (1.070, 2.630),
            (0.570, 3.667),
            (1.070, 4.705),
            (params.sakura_pickup_robot_x_m, SAKURA_LEFT_GROUP_CENTER_Y_M),
        ],
        blend_radius_m=0.36,
        v_max=vu,
        a_max=au,
        j_max=ju,
        a_lat_max=au * 0.90,
        settle=0.04,
        tyaw=0.5 * math.pi,
        w_max=wu,
        alpha_max=alphau,
        j_yaw_max=jwu,
    )

    pickup_dur = _sakura_pickup_duration(sp)
    segments.append(
        TimelineSegment(
            phase="pickup_sakura_left",
            kind="sakura_pickup",
            t_start=t,
            t_end=t + pickup_dur,
            x0=cur_x,
            y0=cur_y,
            yaw0=cur_yaw,
            x1=cur_x,
            y1=cur_y,
            yaw1=cur_yaw,
            side="left",
            left_forks_before=left_forks,
            right_forks_before=right_forks,
            slide_target=sp.pickup_slide_m,
            converge_before=True,
        )
    )
    t += pickup_dur

    # Smooth continuous corner-blended U-shift from left rack to right rack with safe 180 deg turn
    add_polyline(
        "pickup_sakura_right",
        [
            (0.960, SAKURA_LEFT_GROUP_CENTER_Y_M),
            (0.960, SAKURA_RIGHT_GROUP_CENTER_Y_M),
            (params.sakura_pickup_robot_x_m, SAKURA_RIGHT_GROUP_CENTER_Y_M),
        ],
        blend_radius_m=0.06,
        v_max=vs,
        a_max=as_,
        j_max=js,
        a_lat_max=0.72,
        settle=0.04,
        tyaw=-0.5 * math.pi,
        w_max=wl,
        alpha_max=alphal,
        j_yaw_max=jwl,
    )
    segments.append(
        TimelineSegment(
            phase="pickup_sakura_right",
            kind="sakura_pickup",
            t_start=t,
            t_end=t + pickup_dur,
            x0=cur_x,
            y0=cur_y,
            yaw0=cur_yaw,
            x1=cur_x,
            y1=cur_y,
            yaw1=cur_yaw,
            side="right",
            left_forks_before=left_forks,
            right_forks_before=right_forks,
            slide_target=sp.pickup_slide_m,
            converge_before=True,
        )
    )
    t += pickup_dur

    # Continuous corner-blended, jerk-limited 6-bottle slalom transport straight to Zone 1 drop pose:
    # Passes smoothly through all slalom via-points + gentle south exit arc without stopping,
    # strictly limiting lateral acceleration (<= 0.78 m/s^2) and jerk to prevent pendulum slip.
    add_polyline(
        "transport_to_common_zones",
        [
            (1.070, 4.705),
            (0.570, 3.667),
            (1.070, 2.630),
            (1.120, 1.500),
            (1.650, drop_slots[0].robot_y_m),
            (params.common_drop_robot_x_m, drop_slots[0].robot_y_m),
        ],
        blend_radius_m=rl,
        v_max=params.nav_loaded_slalom_speed_mps,
        a_max=params.nav_loaded_slalom_accel_mps2,
        j_max=params.nav_loaded_slalom_jerk_mps3,
        a_lat_max=params.nav_loaded_slalom_lat_accel_mps2,
        settle=0.04,
    )

    # Place 6 sakura bottles into Common Zones 1, 2, 3, 4, 5, 12 using continuous corner-blended
    # corridor transitions (no stop-and-go at corridor corners!).
    drop_dur = _sakura_drop_duration(sp)
    drop_slide = params.common_drop_slide_m
    for idx, slot in enumerate(drop_slots):
        phase_name = f"place_common_zone_{slot.zone_index}"
        need_turn = abs(_wrap_angle(slot.robot_yaw_rad - cur_yaw)) > 0.05
        already_at_slot = (
            abs(cur_x - params.common_drop_robot_x_m) < 0.01
            and abs(cur_y - slot.robot_y_m) < 0.01
            and not need_turn
        )
        # Direct pure-Y shift at drop X=3.070 is obstacle-free between Zone 1 and Zone 2
        direct_at_drop_x = (
            abs(cur_x - params.common_drop_robot_x_m) < 0.01
            and not need_turn
            and slot.zone_index == 2
        )
        if already_at_slot:
            pass
        elif direct_at_drop_x:
            add_move(
                phase_name,
                params.common_drop_robot_x_m,
                slot.robot_y_m,
                vl,
                al,
                settle=0.04,
                j_max=jl,
            )
        else:
            # Continuous U-bypass clearing red_weed_01..03 and weed dividers
            dy_slot = abs(slot.robot_y_m - cur_y)
            bypass_x = (
                2.820 if slot.zone_index == 3 else (2.890 if slot.zone_index == 4 else params.common_corridor_x_m)
            )
            if dy_slot > 1.50:
                via_pts = [
                    (params.common_corridor_x_m, cur_y + 0.30),
                    (params.common_corridor_x_m, slot.robot_y_m - 0.30),
                    (params.common_drop_robot_x_m, slot.robot_y_m),
                ]
                b_rad = 0.24
            else:
                via_pts = [
                    (bypass_x, cur_y),
                    (bypass_x, slot.robot_y_m),
                    (params.common_drop_robot_x_m, slot.robot_y_m),
                ]
                b_rad = 0.15 if slot.zone_index == 5 else 0.14
            add_polyline(
                phase_name,
                via_pts,
                blend_radius_m=b_rad,
                v_max=vl,
                a_max=al if dy_slot > 1.50 else 1.25,
                j_max=jl if dy_slot > 1.50 else 5.8,
                a_lat_max=1.08,
                settle=0.02,
                tyaw=slot.robot_yaw_rad if need_turn else None,
                w_max=wl,
                alpha_max=alphal,
                j_yaw_max=jwl,
            )

        segments.append(
            TimelineSegment(
                phase=phase_name,
                kind="sakura_drop",
                t_start=t,
                t_end=t + drop_dur,
                x0=cur_x,
                y0=cur_y,
                yaw0=cur_yaw,
                x1=cur_x,
                y1=cur_y,
                yaw1=cur_yaw,
                side=slot.side,
                fork_index=slot.fork_index,
                left_forks_before=left_forks,
                right_forks_before=right_forks,
                slide_target=drop_slide,
                converge_before=True,
            )
        )
        t += drop_dur

        if slot.side == "left":
            lf = list(left_forks)
            lf[slot.fork_index] = f_ret
            left_forks = (lf[0], lf[1], lf[2])
        else:
            rf = list(right_forks)
            rf[slot.fork_index] = f_ret
            right_forks = (rf[0], rf[1], rf[2])

    # =========================================================================
    # Task 4: Mankai Declaration via ROS 2 Topic & Final Scoring
    # =========================================================================
    segments.append(
        TimelineSegment(
            phase="mankai_declaration",
            kind="declare_mankai",
            t_start=t,
            t_end=t + params.mankai_declare_hold_sec,
            x0=cur_x,
            y0=cur_y,
            yaw0=cur_yaw,
            x1=cur_x,
            y1=cur_y,
            yaw1=cur_yaw,
            left_forks_before=left_forks,
            right_forks_before=right_forks,
        )
    )
    t += params.mankai_declare_hold_sec

    # Aggregate phase bounds in order of appearance
    phase_bounds: dict[str, tuple[float, float]] = {}
    for seg in segments:
        if seg.phase not in phase_bounds:
            phase_bounds[seg.phase] = (seg.t_start, seg.t_end)
        else:
            prev_start, _prev_end = phase_bounds[seg.phase]
            phase_bounds[seg.phase] = (prev_start, seg.t_end)

    return FullMatchPlan(
        dice_plan=dice_plan,
        drop_slots=drop_slots,
        segments=tuple(segments),
        phase_bounds=phase_bounds,
        total_duration_s=t,
    )


def _sample_sakura_pickup_hand(
    local_t: float,
    forks: tuple[float, float, float],
    slide_target: float,
    sp: SakuraHandParams,
) -> HandCommand:
    """Compute time-indexed lift/slide/fork setpoints for 3-bottle simultaneous pickup."""
    t = 0.0
    t_next = t + sp.pickup_lower_sec
    if local_t < t_next:
        lift = _lerp(sp.carry_lift_m, sp.pickup_lift_m, (local_t - t) / max(1e-4, sp.pickup_lower_sec))
        return HandCommand(lift, sp.carry_slide_m, forks)
    t = t_next

    t_next = t + sp.pickup_slide_engage_sec
    if local_t < t_next:
        slide = _lerp(sp.carry_slide_m, slide_target, (local_t - t) / max(1e-4, sp.pickup_slide_engage_sec))
        return HandCommand(sp.pickup_lift_m, slide, forks)
    t = t_next

    t_next = t + sp.pickup_engage_settle_sec
    if local_t < t_next:
        return HandCommand(sp.pickup_lift_m, slide_target, forks)
    t = t_next

    t_next = t + sp.pickup_lift_sec
    if local_t < t_next:
        lift = _lerp(sp.pickup_lift_m, sp.carry_lift_m, (local_t - t) / max(1e-4, sp.pickup_lift_sec))
        return HandCommand(lift, slide_target, forks)
    t = t_next

    t_next = t + sp.pickup_slide_retract_sec
    if local_t < t_next:
        slide = _lerp(slide_target, sp.carry_slide_m, (local_t - t) / max(1e-4, sp.pickup_slide_retract_sec))
        return HandCommand(sp.carry_lift_m, slide, forks)

    return HandCommand(sp.carry_lift_m, sp.carry_slide_m, forks)


def _sample_sakura_drop_hand(
    local_t: float,
    fork_index: int,
    forks_before: tuple[float, float, float],
    slide_target: float,
    sp: SakuraHandParams,
) -> HandCommand:
    """Compute time-indexed soft-landing drop setpoints (reuses PR #34 strategy)."""
    forks_after_list = list(forks_before)
    forks_after_list[fork_index] = sp.fork_retract_m
    forks_after = (forks_after_list[0], forks_after_list[1], forks_after_list[2])

    t = 0.0
    t_next = t + sp.drop_slide_deploy_sec
    if local_t < t_next:
        slide = _lerp(sp.carry_slide_m, slide_target, (local_t - t) / max(1e-4, sp.drop_slide_deploy_sec))
        return HandCommand(sp.carry_lift_m, slide, forks_before)
    t = t_next

    t_next = t + sp.drop_lower_sec
    if local_t < t_next:
        lift = _lerp(sp.carry_lift_m, sp.drop_lift_m, (local_t - t) / max(1e-4, sp.drop_lower_sec))
        return HandCommand(lift, slide_target, forks_before)
    t = t_next

    t_next = t + sp.drop_pre_release_settle_sec
    if local_t < t_next:
        return HandCommand(sp.drop_lift_m, slide_target, forks_before)
    t = t_next

    t_next = t + sp.drop_fork_retract_sec
    if local_t < t_next:
        f_val = _lerp(sp.fork_hold_m, sp.fork_retract_m, (local_t - t) / max(1e-4, sp.drop_fork_retract_sec))
        f_mid = list(forks_before)
        f_mid[fork_index] = f_val
        return HandCommand(sp.drop_lift_m, slide_target, (f_mid[0], f_mid[1], f_mid[2]))
    t = t_next

    t_next = t + sp.drop_post_release_settle_sec
    if local_t < t_next:
        return HandCommand(sp.drop_lift_m, slide_target, forks_after)
    t = t_next

    t_next = t + sp.drop_lift_after_sec
    if local_t < t_next:
        lift = _lerp(sp.drop_lift_m, sp.carry_lift_m, (local_t - t) / max(1e-4, sp.drop_lift_after_sec))
        return HandCommand(lift, slide_target, forks_after)
    t = t_next

    t_next = t + sp.drop_slide_retract_sec
    if local_t < t_next:
        slide = _lerp(slide_target, sp.carry_slide_m, (local_t - t) / max(1e-4, sp.drop_slide_retract_sec))
        return HandCommand(sp.carry_lift_m, slide, forks_after)

    return HandCommand(sp.carry_lift_m, sp.carry_slide_m, forks_after)


def _herbicide_hold_command(mode: HerbicideHoldMode, hp: HerbicideThrowParams) -> HerbicideArmCommand:
    """Return steady-state herbicide arm command for hold/move/turn segments."""
    if mode == "pickup_open":
        return HerbicideArmCommand(
            swing_rad=elevation_deg_to_joint_rad(hp.pickup_angle_deg),
            clamp_rad=math.radians(hp.clamp_open_deg),
        )
    if mode == "windup_carry":
        return herbicide_windup_carry_command(hp)
    return herbicide_stowed_command()


def sample_full_match_setpoint(
    sim_t: float,
    plan: FullMatchPlan,
    params: FullMatchParams,
) -> FullMatchSetpoint:
    """Sample instantaneous base + 17-joint + Mankai command setpoints at `sim_t` (s)."""
    sp = params.sakura_params
    dp = params.dice_params
    hp = params.herbicide_params
    stowed_herb = herbicide_stowed_command()

    if not plan.segments:
        return FullMatchSetpoint(
            phase="done",
            robot_ref_x_m=RED_SPAWN_XY[0],
            robot_ref_y_m=RED_SPAWN_XY[1],
            robot_ref_yaw_rad=0.0,
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=DiceCommand(),
            sakura_left=HandCommand(),
            sakura_right=HandCommand(),
            herbicide=stowed_herb,
            declare_mankai=False,
            done=True,
        )

    if sim_t >= plan.total_duration_s:
        last = plan.segments[-1]
        return FullMatchSetpoint(
            phase=last.phase,
            robot_ref_x_m=last.x1,
            robot_ref_y_m=last.y1,
            robot_ref_yaw_rad=_wrap_angle(last.yaw1),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=DiceCommand(dp.stowed_lift_m, 0.0, dp.clamp_nominal_m),
            sakura_left=HandCommand(sp.carry_lift_m, sp.carry_slide_m, last.left_forks_before),
            sakura_right=HandCommand(sp.carry_lift_m, sp.carry_slide_m, last.right_forks_before),
            herbicide=stowed_herb,
            declare_mankai=True,
            done=True,
        )

    t_clamped = max(0.0, sim_t)
    seg = plan.segments[-1]
    for cand in plan.segments:
        if t_clamped < cand.t_end:
            seg = cand
            break

    local_t = max(0.0, t_clamped - seg.t_start)
    dice_cmd = DiceCommand(dp.stowed_lift_m, 0.0, dp.clamp_nominal_m)
    left_cmd = HandCommand(sp.carry_lift_m, sp.carry_slide_m, seg.left_forks_before)
    right_cmd = HandCommand(sp.carry_lift_m, sp.carry_slide_m, seg.right_forks_before)
    herb_cmd = _herbicide_hold_command(seg.herbicide_mode, hp)

    if seg.kind == "hold":
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=herb_cmd,
        )

    if seg.kind == "move":
        seg_dur = max(1e-4, seg.t_end - seg.t_start)
        frac = min(1.0, max(0.0, local_t / seg_dur))
        dx = seg.x1 - seg.x0
        dy = seg.y1 - seg.y0
        dist = math.hypot(dx, dy)
        if dist <= 1e-9:
            rx, ry, vx, vy = seg.x1, seg.y1, 0.0, 0.0
        else:
            s, v = sample_scurve_move(local_t, 0.0, dist, seg.v_max, seg.a_max, seg.j_max)
            ux, uy = dx / dist, dy / dist
            rx = seg.x0 + s * ux
            ry = seg.y0 + s * uy
            vx = v * ux
            vy = v * uy
        if abs(seg.yaw1 - seg.yaw0) > 1e-6 and seg.w_max > 0.0 and seg.alpha_max > 0.0:
            yaw_pos, wz = sample_scurve_move(
                local_t, seg.yaw0, seg.yaw1, seg.w_max, seg.alpha_max, seg.j_yaw_max
            )
        else:
            yaw_pos, wz = seg.yaw0, 0.0
        if seg.herbicide_mode_start is not None:
            h0 = _herbicide_hold_command(seg.herbicide_mode_start, hp)
            h1 = _herbicide_hold_command(seg.herbicide_mode, hp)
            herb_cmd = HerbicideArmCommand(
                swing_rad=_lerp(h0.swing_rad, h1.swing_rad, frac),
                clamp_rad=_lerp(h0.clamp_rad, h1.clamp_rad, min(1.0, frac * 2.0)),
            )
        if seg.dice_restow_parallel:
            dice_cmd = DiceCommand(
                dp.stowed_lift_m,
                _lerp(seg.dice_roll_from, 0.0, frac),
                _lerp(seg.dice_clamp_from, dp.clamp_nominal_m, frac),
            )
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=rx,
            robot_ref_y_m=ry,
            robot_ref_yaw_rad=_wrap_angle(yaw_pos),
            robot_ref_vx_mps=vx,
            robot_ref_vy_mps=vy,
            robot_ref_wz_rps=wz,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=herb_cmd,
        )

    if seg.kind == "polyline" and seg.polyline is not None:
        seg_dur = max(1e-4, seg.t_end - seg.t_start)
        frac = min(1.0, max(0.0, local_t / seg_dur))
        rx, ry, vx, vy, yaw_pos, wz = seg.polyline.sample(local_t)
        if seg.herbicide_mode_start is not None:
            h0 = _herbicide_hold_command(seg.herbicide_mode_start, hp)
            h1 = _herbicide_hold_command(seg.herbicide_mode, hp)
            herb_cmd = HerbicideArmCommand(
                swing_rad=_lerp(h0.swing_rad, h1.swing_rad, frac),
                clamp_rad=_lerp(h0.clamp_rad, h1.clamp_rad, min(1.0, frac * 2.0)),
            )
        if seg.dice_restow_parallel:
            dice_cmd = DiceCommand(
                dp.stowed_lift_m,
                _lerp(seg.dice_roll_from, 0.0, frac),
                _lerp(seg.dice_clamp_from, dp.clamp_nominal_m, frac),
            )
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=rx,
            robot_ref_y_m=ry,
            robot_ref_yaw_rad=_wrap_angle(yaw_pos),
            robot_ref_vx_mps=vx,
            robot_ref_vy_mps=vy,
            robot_ref_wz_rps=wz,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=herb_cmd,
        )

    if seg.kind == "turn":
        yaw_pos, wz = sample_scurve_move(local_t, seg.yaw0, seg.yaw1, seg.v_max, seg.a_max, seg.j_max)
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(yaw_pos),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=wz,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=herb_cmd,
        )

    if seg.kind == "dice_sequence":
        d_sp = compute_dice_command_profile(local_t, plan.dice_plan, dp, max_phase=3)
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=d_sp.robot_ref_x_m,
            robot_ref_y_m=d_sp.robot_ref_y_m,
            robot_ref_yaw_rad=_wrap_angle(d_sp.robot_ref_yaw_rad),
            robot_ref_vx_mps=d_sp.robot_ref_vx_mps,
            robot_ref_vy_mps=d_sp.robot_ref_vy_mps,
            robot_ref_wz_rps=0.0,
            dice=DiceCommand(d_sp.lift_m, d_sp.wrist_roll_rad, d_sp.clamp_m),
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=stowed_herb,
        )

    if seg.kind == "dice_restow":
        frac = local_t / max(1e-4, seg.t_end - seg.t_start)
        roll = _lerp(seg.dice_roll_from, 0.0, frac)
        clamp = _lerp(seg.dice_clamp_from, dp.clamp_nominal_m, frac)
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=DiceCommand(dp.stowed_lift_m, roll, clamp),
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=stowed_herb,
        )

    if seg.kind == "sakura_pickup":
        if seg.side == "left":
            left_cmd = _sample_sakura_pickup_hand(local_t, seg.left_forks_before, seg.slide_target, sp)
        else:
            right_cmd = _sample_sakura_pickup_hand(local_t, seg.right_forks_before, seg.slide_target, sp)
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=stowed_herb,
        )

    if seg.kind == "sakura_drop":
        if seg.side == "left":
            left_cmd = _sample_sakura_drop_hand(
                local_t, seg.fork_index, seg.left_forks_before, seg.slide_target, sp
            )
        else:
            right_cmd = _sample_sakura_drop_hand(
                local_t, seg.fork_index, seg.right_forks_before, seg.slide_target, sp
            )
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=stowed_herb,
        )

    if seg.kind == "herbicide_deploy":
        q_pick = elevation_deg_to_joint_rad(hp.pickup_angle_deg)
        c_open = math.radians(hp.clamp_open_deg)
        frac = min(1.0, max(0.0, local_t / max(1e-4, params.herbicide_deploy_sec)))
        herb_cmd = HerbicideArmCommand(
            swing_rad=_lerp(stowed_herb.swing_rad, q_pick, frac),
            clamp_rad=_lerp(stowed_herb.clamp_rad, c_open, min(1.0, frac * 2.0)),
        )
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=herb_cmd,
        )

    if seg.kind == "herbicide_pickup_windup":
        herb_cmd = sample_herbicide_pickup_windup(local_t, hp)
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=herb_cmd,
        )

    if seg.kind == "herbicide_throw":
        herb_cmd = sample_herbicide_throw(local_t, hp)
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=herb_cmd,
        )

    if seg.kind == "herbicide_restow":
        q_rel = elevation_deg_to_joint_rad(hp.release_angle_deg)
        c_open = math.radians(hp.clamp_open_deg)
        frac = min(1.0, max(0.0, local_t / max(1e-4, seg.t_end - seg.t_start)))
        herb_cmd = HerbicideArmCommand(
            swing_rad=_lerp(q_rel, stowed_herb.swing_rad, frac),
            clamp_rad=_lerp(c_open, stowed_herb.clamp_rad, frac),
        )
        return FullMatchSetpoint(
            phase=seg.phase,
            robot_ref_x_m=seg.x0,
            robot_ref_y_m=seg.y0,
            robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
            robot_ref_vx_mps=0.0,
            robot_ref_vy_mps=0.0,
            robot_ref_wz_rps=0.0,
            dice=dice_cmd,
            sakura_left=left_cmd,
            sakura_right=right_cmd,
            herbicide=herb_cmd,
        )

    # declare_mankai
    return FullMatchSetpoint(
        phase=seg.phase,
        robot_ref_x_m=seg.x0,
        robot_ref_y_m=seg.y0,
        robot_ref_yaw_rad=_wrap_angle(seg.yaw0),
        robot_ref_vx_mps=0.0,
        robot_ref_vy_mps=0.0,
        robot_ref_wz_rps=0.0,
        dice=dice_cmd,
        sakura_left=left_cmd,
        sakura_right=right_cmd,
        herbicide=stowed_herb,
        declare_mankai=True,
    )


# =============================================================================
# Full-Field SDF Robot Plugin Injection & World Builder
# =============================================================================
def inject_full_match_control_plugins(
    robot_sdf_xml: str,
    params: FullMatchParams,
    *,
    robot_pose_xyz: tuple[float, float, float] = (RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.002),
    robot_yaw_rad: float = 0.0,
) -> str:
    """Configure `harurobo_cad` SDF for full-field Phase B match (all 3 mechanisms active).

    - Activates all 4 rear dice joints + 10 left/right sakura hand joints + 3 front herbicide
      thrower joints with proven PID gains and dynamics from `DiceRotatorParams`,
      `SakuraHandParams`, and `HerbicideThrowParams`.
    - Initializes herbicide joints in safe `stowed` pose (+155 deg, clamps 0 deg).
    - Injects `JointStatePublisher` and 17 `JointPositionController` plugins.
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

    dp = params.dice_params
    sp = params.sakura_params
    hp = params.herbicide_params
    active_set = set(ALL_MATCH_ACTIVE_JOINTS)

    for joint in model.findall("joint"):
        jname = joint.get("name", "")
        if jname not in active_set:
            continue

        if jname in (HERBICIDE_CLAMP_LEFT_JOINT, HERBICIDE_CLAMP_RIGHT_JOINT):
            # Keep CAD/URDF clamp limits & dynamics unchanged (matching herbicide_thrower.py)
            continue

        if jname == HERBICIDE_SWING_JOINT:
            effort, vel, damp, fric = (
                hp.swing_effort_nm,
                hp.swing_velocity_limit_radps,
                hp.swing_damping,
                hp.swing_friction,
            )
        elif jname == DICE_LIFT_JOINT_NAME:
            effort, vel, damp, fric = dp.lift_effort_n, dp.lift_velocity_mps, dp.lift_damping, dp.lift_friction
        elif jname == DICE_WRIST_JOINT_NAME:
            effort, vel, damp, fric = dp.wrist_effort_nm, dp.wrist_velocity_rps, dp.wrist_damping, dp.wrist_friction
        elif jname in (DICE_CLAMP_LEFT_JOINT_NAME, DICE_CLAMP_RIGHT_JOINT_NAME):
            effort, vel, damp, fric = dp.clamp_effort_n, dp.clamp_velocity_mps, dp.clamp_damping, dp.clamp_friction
        elif jname in (SAKURA_LEFT_LIFT_JOINT, SAKURA_RIGHT_LIFT_JOINT):
            effort, vel, damp, fric = sp.lift_effort_n, sp.lift_velocity_mps, sp.lift_damping, sp.lift_friction
        elif jname in (SAKURA_LEFT_SLIDE_JOINT, SAKURA_RIGHT_SLIDE_JOINT):
            effort, vel, damp, fric = sp.slide_effort_n, sp.slide_velocity_mps, sp.slide_damping, sp.slide_friction
        else:
            effort, vel, damp, fric = sp.fork_effort_n, sp.fork_velocity_mps, sp.fork_damping, sp.fork_friction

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
    for jn in ALL_MATCH_ACTIVE_JOINTS:
        ET.SubElement(jsp, "joint_name").text = jn
    ET.SubElement(jsp, "topic").text = JOINT_STATE_TOPIC

    def _add_pos_controller(
        joint_name: str,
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
        ET.SubElement(pl, "topic").text = joint_cmd_topic(joint_name)
        ET.SubElement(pl, "p_gain").text = f"{p_gain:.6f}"
        ET.SubElement(pl, "i_gain").text = f"{i_gain:.6f}"
        ET.SubElement(pl, "d_gain").text = f"{d_gain:.6f}"
        ET.SubElement(pl, "i_max").text = f"{i_max:.6f}"
        ET.SubElement(pl, "i_min").text = f"{-i_max:.6f}"
        ET.SubElement(pl, "cmd_max").text = f"{effort:.6f}"
        ET.SubElement(pl, "cmd_min").text = f"{-effort:.6f}"
        ET.SubElement(pl, "initial_position").text = f"{init_pos:.6f}"

    # 4 Rear Dice Joints
    _add_pos_controller(
        DICE_LIFT_JOINT_NAME, dp.lift_p_gain, dp.lift_i_gain, dp.lift_d_gain,
        dp.lift_effort_n, dp.stowed_lift_m, i_max=dp.lift_i_max,
    )
    _add_pos_controller(
        DICE_WRIST_JOINT_NAME, dp.wrist_p_gain, dp.wrist_i_gain, dp.wrist_d_gain,
        dp.wrist_effort_nm, 0.0, i_max=dp.wrist_i_max,
    )
    for jn in (DICE_CLAMP_LEFT_JOINT_NAME, DICE_CLAMP_RIGHT_JOINT_NAME):
        _add_pos_controller(
            jn, dp.clamp_p_gain, dp.clamp_i_gain, dp.clamp_d_gain,
            dp.clamp_effort_n, dp.clamp_nominal_m,
        )

    # 10 Dual-Side Sakura Joints (Left +Y & Right -Y)
    for lift_j, slide_j, fork_js in (
        (SAKURA_LEFT_LIFT_JOINT, SAKURA_LEFT_SLIDE_JOINT, SAKURA_LEFT_FORK_JOINTS),
        (SAKURA_RIGHT_LIFT_JOINT, SAKURA_RIGHT_SLIDE_JOINT, SAKURA_RIGHT_FORK_JOINTS),
    ):
        _add_pos_controller(
            lift_j, sp.lift_p_gain, sp.lift_i_gain, sp.lift_d_gain,
            sp.lift_effort_n, sp.carry_lift_m, i_max=sp.lift_i_max,
        )
        _add_pos_controller(
            slide_j, sp.slide_p_gain, sp.slide_i_gain, sp.slide_d_gain,
            sp.slide_effort_n, sp.carry_slide_m,
        )
        for fj in fork_js:
            _add_pos_controller(
                fj, sp.fork_p_gain, sp.fork_i_gain, sp.fork_d_gain,
                sp.fork_effort_n, sp.fork_hold_m,
            )

    # 3 Front Herbicide Thrower Joints (initialized in safe stowed pose)
    stowed_herb = herbicide_stowed_command()
    _add_pos_controller(
        HERBICIDE_SWING_JOINT,
        hp.swing_p_gain,
        hp.swing_i_gain,
        hp.swing_d_gain,
        hp.swing_effort_nm,
        stowed_herb.swing_rad,
    )
    for jn in (HERBICIDE_CLAMP_LEFT_JOINT, HERBICIDE_CLAMP_RIGHT_JOINT):
        _add_pos_controller(
            jn,
            hp.clamp_p_gain,
            hp.clamp_i_gain,
            hp.clamp_d_gain,
            hp.clamp_effort_nm,
            stowed_herb.clamp_rad,
        )

    return ET.tostring(model, encoding="unicode")


def build_full_match_cad_robot_sdf(
    params: FullMatchParams,
    *,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    urdf_xacro_path: Path = CAD_URDF_XACRO,
    base_env: Mapping[str, str] | None = None,
) -> str:
    """Expand `harurobo_cad.urdf.xacro` -> URDF -> Ignition SDF and inject match plugins."""
    resolved_cad = Path(cad_build_dir).resolve()
    if not (resolved_cad / "inertial_params.xacro").is_file():
        raise FileNotFoundError(
            f"CAD build directory missing inertial_params.xacro: {resolved_cad}. "
            "Run `python3 -m cad.export --output-dir cad/build` first."
        )
    env = dict(os.environ if base_env is None else base_env)

    with tempfile.TemporaryDirectory(prefix="harurobo_full_match_sdf_") as tmpdir:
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
            raise RuntimeError(f"ign sdf -p failed (rc={sdf_proc.returncode}):\n{sdf_proc.stderr}")

    return inject_full_match_control_plugins(sdf_proc.stdout, params)


def generate_full_match_world_sdf(
    robot_model_sdf: str,
    params: FullMatchParams,
    *,
    dice_initial_rpy: tuple[float, float, float] | None = None,
    real_time_factor: float = 1.0,
) -> str:
    """Generate official 7.0 m x 7.0 m SAKURA AVENUE full-field SDF for Phase B match."""
    rpy = (
        dice_initial_rpy
        if dice_initial_rpy is not None
        else STANDARD_DICE_SCENARIOS[params.dice_scenario]
    )

    floor_box = BoxSpec(
        "floor",
        0.0,
        FIELD_SIZE_M,
        0.0,
        FIELD_SIZE_M,
        -FLOOR_THICKNESS_M,
        0.0,
        FLOOR_RGBA,
        collidable=True,
    )
    all_boxes = [floor_box, *build_wood_frame_boxes(), *build_marking_boxes()]
    field_elements_xml = "\n".join(_render_box_xml(b) for b in all_boxes)

    # 1. Red Sponge Dice (150 mm cube with visual face markers)
    dx, dy = RED_DICE_SQUARE.center
    dice_xml = render_sponge_dice_sdf(
        DICE_MODEL_NAME,
        dx,
        dy,
        DICE_REST_Z_M + 0.001,
        rpy[0],
        rpy[1],
        rpy[2],
        params.dice_params,
    )

    # 2. Six 3-tier Sakura Bottles inside RED_SAKURA_ZONE (2 x 3-bottle 82 mm-pitch racks)
    sp = params.sakura_params
    sakura_models_xml = "\n".join(
        render_three_tier_bottle_sdf(
            name,
            bx,
            by,
            0.0005,
            body_radius_m=SAKURA_BODY_R_M,
            body_height_m=SAKURA_BODY_H_M,
            neck_radius_m=SAKURA_NECK_R_M,
            neck_height_m=SAKURA_NECK_H_M,
            cap_radius_m=SAKURA_CAP_R_M,
            cap_height_m=SAKURA_CAP_H_M,
            mass_kg=SAKURA_MASS_KG,
            com_z_m=SAKURA_COM_Z_M,
            rgba=SAKURA_RGBA,
            mu=sp.bottle_mu,
            restitution=sp.bottle_restitution,
        )
        for name, bx, by in build_sakura_pickup_placements()
    )

    # 3. Three official Red Weed Bottles in Red Weed Zone (verified upright & undisturbed)
    weed_spec = OBJECT_SPECS["weed_bottle"]
    weed_models_xml = "\n".join(
        _render_object_model_xml(
            ObjectPlacement(
                name=wname,
                court="red",
                kind="weed_bottle",
                x=RED_WEED_ZONE_CENTER_X,
                y=wy,
                z=weed_spec.spawn_z,
            )
        )
        for wname, wy in zip(WEED_BOTTLE_NAMES, RED_WEED_BOTTLE_Y)
    )

    # 4. Target 3-tier Herbicide Bottle inside RED_HERBICIDE_ZONE
    hp = params.herbicide_params
    herbicide_xml = render_three_tier_bottle_sdf(
        HERBICIDE_TARGET_BOTTLE_NAME,
        HERBICIDE_PICKUP_XY_M[0],
        HERBICIDE_PICKUP_XY_M[1],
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
        mu=hp.bottle_mu,
        restitution=hp.bottle_restitution,
    )

    # 5. Three 3-tier Opponent (Blue) Weed Bottles in Blue Weed Zone (blue_weed_03 is throw target)
    opponent_weed_xml = "\n".join(
        render_three_tier_bottle_sdf(
            wname,
            BLUE_WEED_ZONE_CENTER_X,
            wy,
            0.001,
            body_radius_m=WEED_BODY_R_M,
            body_height_m=WEED_BODY_H_M,
            neck_radius_m=WEED_NECK_R_M,
            neck_height_m=WEED_NECK_H_M,
            cap_radius_m=WEED_CAP_R_M,
            cap_height_m=WEED_CAP_H_M,
            mass_kg=WEED_MASS_KG,
            com_z_m=WEED_COM_Z_M,
            rgba="0.55 0.92 0.15 1",
            mu=hp.bottle_mu,
            restitution=hp.bottle_restitution,
        )
        for wname, wy in zip(OPPONENT_WEED_BOTTLE_NAMES, RED_WEED_BOTTLE_Y)
    )

    update_rate = (
        int(round(real_time_factor / params.physics_step_sec))
        if real_time_factor > 0.0
        else 0
    )

    return f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{WORLD_NAME}">
    <physics name="full_match_dart" type="dart">
      <max_step_size>{params.physics_step_sec:.6f}</max_step_size>
      <real_time_factor>{real_time_factor:.4f}</real_time_factor>
      <real_time_update_rate>{update_rate}</real_time_update_rate>
    </physics>

    <plugin
      filename="ignition-gazebo-physics-system"
      name="ignition::gazebo::systems::Physics">
    </plugin>
    <plugin
      filename="ignition-gazebo-user-commands-system"
      name="ignition::gazebo::systems::UserCommands">
    </plugin>
    <plugin
      filename="ignition-gazebo-scene-broadcaster-system"
      name="ignition::gazebo::systems::SceneBroadcaster">
    </plugin>
    <plugin
      filename="ignition-gazebo-imu-system"
      name="ignition::gazebo::systems::Imu">
    </plugin>

    <gui fullscreen="0">
      <plugin filename="GzScene3D" name="3D View">
        <ignition-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </ignition-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.45 0.45 0.45</ambient_light>
        <background_color>0.78 0.85 0.92</background_color>
        <camera_pose>-1.8 3.2 5.6 0 0.88 0.05</camera_pose>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <ignition-gui>
          <title>World control</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">72</property>
          <property type="double" key="width">121</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View">
            <line own="left" target="left"/>
            <line own="bottom" target="bottom"/>
          </anchors>
        </ignition-gui>
        <play_pause>true</play_pause>
        <step>true</step>
        <start_paused>false</start_paused>
      </plugin>
      <plugin filename="WorldStats" name="World stats">
        <ignition-gui>
          <title>World stats</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="bool" key="resizable">false</property>
          <property type="double" key="height">110</property>
          <property type="double" key="width">290</property>
          <property type="double" key="z">1</property>
          <property type="string" key="state">floating</property>
          <anchors target="3D View">
            <line own="right" target="right"/>
            <line own="bottom" target="bottom"/>
          </anchors>
        </ignition-gui>
        <sim_time>true</sim_time>
        <real_time>true</real_time>
        <real_time_factor>true</real_time_factor>
        <iterations>true</iterations>
      </plugin>
    </gui>

    <gravity>0 0 -9.81</gravity>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>3.5 3.5 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.1 -0.95</direction>
    </light>

    <model name="field">
      <static>true</static>
      <pose>0 0 0 0 0 0</pose>
      <link name="field_link">
{field_elements_xml}
      </link>
    </model>

{robot_model_sdf}

{dice_xml}

{sakura_models_xml}

{weed_models_xml}

{herbicide_xml}

{opponent_weed_xml}
  </world>
</sdf>
"""


# =============================================================================
# WorldSnapshot Conversion, Referee Evaluation & Reporting
# =============================================================================
@dataclass(frozen=True)
class RecordedFrame:
    """Single telemetry frame sampled from Gazebo for Referee evaluation."""

    sim_time: float
    phase: str
    robot: ObjectPose
    dice: ObjectPose | None
    sakura_poses: dict[str, ObjectPose]
    weed_poses: dict[str, ObjectPose]
    slide_left_m: float
    slide_right_m: float
    mankai_declared: bool
    herbicide_pose: ObjectPose | None = None
    opponent_weed_poses: dict[str, ObjectPose] = field(default_factory=dict)
    herbicide_swing_rad: float = 0.0


@dataclass(frozen=True)
class PhaseTimingEntry:
    """Observed start/end/duration for one match phase."""

    phase: str
    start_s: float
    end_s: float
    duration_s: float


@dataclass(frozen=True)
class SakuraBottleSummary:
    """Final physical placement diagnostics for one sakura bottle."""

    name: str
    final_x_m: float
    final_y_m: float
    final_bottom_z_m: float
    final_tilt_deg: float
    common_zone: int | None
    upright_grounded: bool


@dataclass(frozen=True)
class HerbicideThrowSummary:
    """Quantitative diagnostics for the integrated herbicide pickup & opponent weed throw."""

    pickup_succeeded: bool
    target_weed_name: str
    target_weed_toppled: bool
    target_weed_max_tilt_deg: float
    target_weed_final_tilt_deg: float
    cleared_wood_frames: bool
    apex_z_m: float
    wood_clearance_z_m: float | None
    landing_x_m: float
    landing_y_m: float
    throw_range_m: float
    lateral_error_mm: float
    final_bottle_x_m: float
    final_bottle_y_m: float
    final_bottle_z_m: float
    shoot_robot_x_m: float = 0.0
    rail_clearance_x_m: float = 0.0
    launch_angle_deg: float = 0.0
    launch_speed_mps: float = 0.0
    upward_parabola: bool = False


@dataclass(frozen=True)
class CheckpointLocError:
    """Instantaneous sensor-localization error captured at a key match checkpoint."""

    checkpoint: str
    sim_time_s: float
    pos_err_mm: float
    dx_mm: float
    dy_mm: float
    yaw_err_deg: float


@dataclass(frozen=True)
class FullMatchReport:
    """End-to-end Phase B autonomous match report (Referee + physical diagnostics)."""

    dice_scenario: str
    passed: bool
    referee_passed: bool
    total_score: int
    expected_score: int
    scores: dict[str, int]
    violation_count: int
    violation_codes: tuple[str, ...]
    area2_entered: bool
    initial_dice_face: int | None
    final_dice_face: int | None
    dice_changed: bool
    dice_final_tilt_deg: float
    sakura_placed_count: int
    sakura_placed_zones: tuple[int, ...]
    gobuzaki_achieved: bool
    mankai_achieved: bool
    mankai_topic_published: bool
    mankai_topic_received: bool
    mankai_declared: bool
    mankai_declared_time_s: float | None
    own_weeds_grounded_count: int
    match_duration_s: float
    timed_out: bool
    fatal_errors: tuple[str, ...]
    failure_reasons: tuple[str, ...]
    phase_timeline: tuple[PhaseTimingEntry, ...]
    sakura_bottles: tuple[SakuraBottleSummary, ...]
    referee_dict: dict[str, Any]
    localization_mode: str = "sensor"
    localization_metrics: dict[str, Any] = ()  # type: ignore[assignment]
    opponent_weeds_knocked_down_count: int = 0
    opponent_weeds_knocked_down_names: tuple[str, ...] = ()
    herbicide_throw: HerbicideThrowSummary | None = None
    checkpoint_localization_errors: tuple[CheckpointLocError, ...] = ()
    task_order_valid: bool = False
    task_timestamps: dict[str, float | None] = field(default_factory=dict)


def _robot_world_aabb(
    robot: ObjectPose,
    slide_left_m: float,
    slide_right_m: float,
    herbicide_swing_rad: float = 0.0,
) -> tuple[float, float, float, float, float, float]:
    """Compute conservative world-frame AABB (min_x, max_x, min_y, max_y, min_z, max_z)."""
    # Account for forward herbicide arm extension when deployed near pickup/horizontal angles
    elev_deg = joint_rad_to_elevation_deg(herbicide_swing_rad)
    cx_r, _cy_r, _cz_r = cradle_hold_center_robot_frame(elev_deg)
    x_pos = max(0.240, cx_r + 0.050) if elev_deg < 100.0 else 0.240
    x_neg = -0.340  # includes stowed rear dice mechanism
    y_pos = max(0.280, SAKURA_BASE_BOTTLE_Y_M + slide_left_m + 0.045) if slide_left_m > 0.005 else 0.280
    y_neg = -(max(0.280, SAKURA_BASE_BOTTLE_Y_M + slide_right_m + 0.045) if slide_right_m > 0.005 else 0.280)

    cy, sy = math.cos(robot.yaw), math.sin(robot.yaw)
    corners_w = [
        (robot.x + lx * cy - ly * sy, robot.y + lx * sy + ly * cy)
        for lx in (x_neg, x_pos)
        for ly in (y_neg, y_pos)
    ]
    xs = [c[0] for c in corners_w]
    ys = [c[1] for c in corners_w]
    return (min(xs), max(xs), min(ys), max(ys), 0.0, 0.700)


def build_referee_snapshots(frames: Sequence[RecordedFrame]) -> list[WorldSnapshot]:
    """Convert recorded Gazebo frames into `sim.referee.models.WorldSnapshot` sequence."""
    snapshots: list[WorldSnapshot] = []
    prev_dice: ObjectPose | None = None

    for fr in frames:
        min_x, max_x, min_y, max_y, min_z, max_z = _robot_world_aabb(
            fr.robot, fr.slide_left_m, fr.slide_right_m, fr.herbicide_swing_rad
        )
        robot_state = RobotState(
            x=fr.robot.x,
            y=fr.robot.y,
            z=fr.robot.z,
            yaw=fr.robot.yaw,
            size_x=max_x - min_x,
            size_y=max_y - min_y,
            size_z=max_z - min_z,
            bbox_min_x=min_x,
            bbox_max_x=max_x,
            bbox_min_y=min_y,
            bbox_max_y=max_y,
            bbox_min_z=min_z,
            bbox_max_z=max_z,
            mankai_declared=fr.mankai_declared,
        )

        bottles: list[BottleState] = []
        for bname, bp in sorted(fr.sakura_poses.items()):
            tilt_rad = math.radians(bottle_tilt_deg(bp.roll, bp.pitch))
            # 3-tier sakura bottle origin is at base -> convert to geometric center Z
            center_z = bp.z + 0.5 * SAKURA_TOTAL_H_M * math.cos(tilt_rad)
            grasped = bp.z > 0.025
            bottles.append(
                BottleState(
                    name=bname,
                    court="red",
                    kind="sakura_bottle",
                    x=bp.x,
                    y=bp.y,
                    z=center_z,
                    tilt_rad=tilt_rad,
                    grasped=grasped,
                    grasped_by="red" if grasped else None,
                )
            )
        for wname, wp in sorted(fr.weed_poses.items()):
            tilt_rad = math.radians(bottle_tilt_deg(wp.roll, wp.pitch))
            bottles.append(
                BottleState(
                    name=wname,
                    court="red",
                    kind="weed_bottle",
                    x=wp.x,
                    y=wp.y,
                    z=wp.z,
                    tilt_rad=tilt_rad,
                    grasped=False,
                )
            )
        for owname, owp in sorted(fr.opponent_weed_poses.items()):
            tilt_rad = math.radians(bottle_tilt_deg(owp.roll, owp.pitch))
            # Opponent 3-tier weed bottles have origin at base -> convert to geometric center Z
            center_z = owp.z + 0.5 * WEED_TOTAL_H_M * math.cos(tilt_rad)
            bottles.append(
                BottleState(
                    name=owname,
                    court="blue",
                    kind="weed_bottle",
                    x=owp.x,
                    y=owp.y,
                    z=center_z,
                    tilt_rad=tilt_rad,
                    grasped=False,
                )
            )
        if fr.herbicide_pose is not None:
            hp_p = fr.herbicide_pose
            tilt_rad = math.radians(bottle_tilt_deg(hp_p.roll, hp_p.pitch))
            center_z = hp_p.z + 0.5 * HERBICIDE_TOTAL_H_M * math.cos(tilt_rad)
            herb_grasped = hp_p.z > 0.025 and fr.phase in ("pickup_herbicide", "navigate_to_throw_point")
            bottles.append(
                BottleState(
                    name=HERBICIDE_TARGET_BOTTLE_NAME,
                    court="red",
                    kind="herbicide_bottle",
                    x=hp_p.x,
                    y=hp_p.y,
                    z=center_z,
                    tilt_rad=tilt_rad,
                    grasped=herb_grasped,
                    grasped_by="red" if herb_grasped else None,
                )
            )

        dice_tuple: tuple[DiceState, ...] = ()
        if fr.dice is not None:
            face, tilt_deg = dice_top_face_and_tilt_deg(
                fr.dice.roll, fr.dice.pitch, fr.dice.yaw
            )
            lin_v = 0.0
            ang_v = 0.0
            if prev_dice is not None and (fr.dice.sim_time - prev_dice.sim_time) > 1e-3:
                dt = fr.dice.sim_time - prev_dice.sim_time
                lin_v = math.sqrt(
                    (fr.dice.x - prev_dice.x) ** 2
                    + (fr.dice.y - prev_dice.y) ** 2
                    + (fr.dice.z - prev_dice.z) ** 2
                ) / dt
                ang_v = math.sqrt(
                    _wrap_angle(fr.dice.roll - prev_dice.roll) ** 2
                    + _wrap_angle(fr.dice.pitch - prev_dice.pitch) ** 2
                    + _wrap_angle(fr.dice.yaw - prev_dice.yaw) ** 2
                ) / dt
            prev_dice = fr.dice
            dice_tuple = (
                DiceState(
                    court="red",
                    x=fr.dice.x,
                    y=fr.dice.y,
                    z=fr.dice.z,
                    top_face=face,
                    tilt_rad=math.radians(tilt_deg),
                    linear_speed=lin_v,
                    angular_speed=ang_v,
                ),
            )

        snapshots.append(
            WorldSnapshot(
                time_s=fr.sim_time,
                robot=robot_state,
                bottles=tuple(bottles),
                dice=dice_tuple,
            )
        )

    return snapshots


def _bottle_com_xz(p: ObjectPose, com_z_m: float = HERBICIDE_COM_Z_M) -> tuple[float, float]:
    """Compute world (x, z) of bottle CoM from base pose (x, z, roll, pitch, yaw)."""
    cr = math.cos(p.roll)
    sr = math.sin(p.roll)
    cp = math.cos(p.pitch)
    sp = math.sin(p.pitch)
    cy = math.cos(p.yaw)
    sy = math.sin(p.yaw)
    ux = cy * sp * cr + sy * sr
    uz = cp * cr
    return (p.x + com_z_m * ux, p.z + com_z_m * uz)


def _estimate_ballistic_launch_kinematics(
    flight_trace: Sequence[ObjectPose],
    shoot_x: float,
) -> tuple[float, float, float]:
    """Fit free-flight CoM parabola (removing gravity) to get (launch_deg, speed_mps, release_z)."""
    if len(flight_trace) < 2:
        return (0.0, 0.0, 0.0)

    # Extract clean free-flight window after leaving cradle (> shoot_x + 0.12 m) and before impact
    free: list[tuple[float, float, float]] = []
    for p in flight_trace:
        cx, cz = _bottle_com_xz(p)
        if cx < (shoot_x + 0.12):
            continue
        if cx >= (TARGET_OPPONENT_WEED_XY_M[0] - 0.08) or cz <= 0.12:
            if len(free) >= 2:
                break
            continue
        free.append((p.sim_time, cx, cz))

    if len(free) >= 3:
        t0 = free[0][0]
        ts = [item[0] - t0 for item in free]
        xs = [item[1] for item in free]
        zs_corr = [item[2] + 0.5 * 9.81 * (dt * dt) for item, dt in zip(free, ts)]
        n = len(ts)
        mt = sum(ts) / n
        var_t = sum((dt - mt) ** 2 for dt in ts)
        if var_t > 1e-8:
            mx = sum(xs) / n
            mz = sum(zs_corr) / n
            vx = sum((dt - mt) * (x - mx) for dt, x in zip(ts, xs)) / var_t
            vz = sum((dt - mt) * (z - mz) for dt, z in zip(ts, zs_corr)) / var_t
            z0 = mz - vz * mt
            speed = math.hypot(vx, vz)
            launch_deg = math.degrees(math.atan2(vz, max(1e-6, vx)))
            return (launch_deg, speed, z0)

    # Fallback for sparse synthetic traces (2-point gravity-compensated launch estimate)
    p0, p1 = flight_trace[0], flight_trace[1]
    dt = max(1e-4, p1.sim_time - p0.sim_time)
    x0, z0 = _bottle_com_xz(p0)
    x1, z1 = _bottle_com_xz(p1)
    vx = (x1 - x0) / dt
    vz = (z1 - z0 + 0.5 * 9.81 * dt * dt) / dt
    return (math.degrees(math.atan2(vz, max(1e-6, vx))), math.hypot(vx, vz), z0)


def _analyze_herbicide_throw_in_match(
    frames: Sequence[RecordedFrame],
    herbicide_throw_trace: Sequence[ObjectPose],
    target_weed_trace: Sequence[ObjectPose],
    *,
    min_launch_angle_deg: float = 10.0,
) -> HerbicideThrowSummary | None:
    """Compute pickup, upward-parabola launch, wood clearance, landing, and weed topple metrics."""
    has_herb_data = bool(herbicide_throw_trace) or any(fr.herbicide_pose is not None for fr in frames)
    if not has_herb_data:
        return None

    # Pickup check: herbicide bottle lifted well above floor during carry/throw
    carry_zs = [
        fr.herbicide_pose.z
        for fr in frames
        if fr.herbicide_pose is not None and fr.phase in ("pickup_herbicide", "navigate_to_throw_point")
    ]
    pickup_succeeded = max(carry_zs, default=0.0) >= 0.15

    # Shoot robot X reference
    throw_frames = [fr for fr in frames if fr.phase == "throw_herbicide"]
    shoot_x = throw_frames[0].robot.x if throw_frames else (TARGET_OPPONENT_WEED_XY_M[0] - 1.419)
    rail_clearance_x = COMMON_ZONE_RAIL_LEFT_MIN_X - shoot_x

    # Use high-rate 50 Hz trace if captured, otherwise fall back to RecordedFrame sequence
    flight_trace: Sequence[ObjectPose] = (
        herbicide_throw_trace
        if herbicide_throw_trace
        else [
            fr.herbicide_pose
            for fr in frames
            if fr.herbicide_pose is not None and fr.phase in ("throw_herbicide", "navigate_to_sakura_zone")
        ]
    )
    launch_deg, launch_speed, release_z = _estimate_ballistic_launch_kinematics(flight_trace, shoot_x)
    apex_z = max((p.z for p in flight_trace), default=0.0)
    over_rails = [
        p.z
        for p in flight_trace
        if COMMON_ZONE_RAIL_LEFT_MIN_X <= p.x <= COMMON_ZONE_RAIL_RIGHT_MAX_X
    ]
    wood_clearance_z = min(over_rails) if over_rails else None

    # First landing point after reaching flight height (z drops <= 0.08 m < wood rail height 0.089 m)
    landing_pose = flight_trace[-1] if flight_trace else frames[-1].herbicide_pose
    seen_high = False
    for fp in flight_trace:
        if fp.z >= 0.25:
            seen_high = True
        if seen_high and fp.x >= (shoot_x + 0.45) and fp.z <= 0.08:
            landing_pose = fp
            break

    final_b = flight_trace[-1] if flight_trace else frames[-1].herbicide_pose
    land_x = landing_pose.x if landing_pose is not None else 0.0
    land_y = landing_pose.y if landing_pose is not None else 0.0
    cleared_wood = (
        wood_clearance_z is not None
        and wood_clearance_z > WOOD_HEIGHT_M
        and land_x > COMMON_ZONE_RAIL_RIGHT_MAX_X
    )
    upward_parabola = launch_deg >= min_launch_angle_deg and apex_z > max(WOOD_HEIGHT_M + 0.15, release_z * 0.9)

    weed_samples: Sequence[ObjectPose] = (
        target_weed_trace
        if target_weed_trace
        else [
            fr.opponent_weed_poses[TARGET_OPPONENT_WEED_NAME]
            for fr in frames
            if TARGET_OPPONENT_WEED_NAME in fr.opponent_weed_poses
        ]
    )
    if weed_samples:
        max_tilt = max(bottle_tilt_deg(w.roll, w.pitch) for w in weed_samples)
        final_tilt = bottle_tilt_deg(weed_samples[-1].roll, weed_samples[-1].pitch)
        weed_toppled = max_tilt >= 35.0 or final_tilt >= 30.0
    else:
        max_tilt = 0.0
        final_tilt = 0.0
        weed_toppled = False

    return HerbicideThrowSummary(
        pickup_succeeded=pickup_succeeded,
        target_weed_name=TARGET_OPPONENT_WEED_NAME,
        target_weed_toppled=weed_toppled,
        target_weed_max_tilt_deg=round(max_tilt, 2),
        target_weed_final_tilt_deg=round(final_tilt, 2),
        cleared_wood_frames=cleared_wood,
        apex_z_m=round(apex_z, 4),
        wood_clearance_z_m=round(wood_clearance_z, 4) if wood_clearance_z is not None else None,
        landing_x_m=round(land_x, 4),
        landing_y_m=round(land_y, 4),
        throw_range_m=round(land_x - shoot_x, 4),
        lateral_error_mm=round((land_y - TARGET_OPPONENT_WEED_XY_M[1]) * 1000.0, 1),
        final_bottle_x_m=round(final_b.x, 4) if final_b is not None else 0.0,
        final_bottle_y_m=round(final_b.y, 4) if final_b is not None else 0.0,
        final_bottle_z_m=round(final_b.z, 4) if final_b is not None else 0.0,
        shoot_robot_x_m=round(shoot_x, 4),
        rail_clearance_x_m=round(rail_clearance_x, 4),
        launch_angle_deg=round(launch_deg, 2),
        launch_speed_mps=round(launch_speed, 3),
        upward_parabola=upward_parabola,
    )


def evaluate_full_match_telemetry(
    *,
    dice_scenario: str,
    frames: Sequence[RecordedFrame],
    mankai_topic_published: bool,
    mankai_topic_received: bool,
    mankai_declared_time_s: float | None,
    timed_out: bool,
    fatal_errors: Sequence[str],
    referee_config: RefereeConfig | None = None,
    localization_mode: str = "sensor",
    localization_metrics: LocalizationMetrics | None = None,
    max_pos_rmse_mm: float = 15.0,
    max_yaw_rmse_deg: float = 1.5,
    max_match_duration_s: float = 60.0,
    min_throw_launch_angle_deg: float = 10.0,
    min_throw_rail_clearance_x_m: float = 0.65,
    herbicide_throw_trace: Sequence[ObjectPose] = (),
    target_weed_trace: Sequence[ObjectPose] = (),
    checkpoint_loc_errors: Sequence[CheckpointLocError] = (),
    require_herbicide_topple: bool = True,
    require_strict_task_order: bool = True,
) -> tuple[FullMatchReport, RefereeResult | None]:
    """Evaluate recorded full-match telemetry via `sim/referee/` and build structured report."""
    expected_score = (
        SCORE_AREA2_ENTRY
        + SCORE_DICE_CHANGED
        + 6 * SCORE_SAKURA_PLACEMENT
        + SCORE_GOBUZAKI_BONUS
        + SCORE_MANKAI_BONUS
    )  # 480 pts
    loc_metrics_dict = (
        asdict(localization_metrics)
        if localization_metrics is not None
        else asdict(LocalizationMetrics(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0))
    )

    failures: list[str] = []
    if timed_out:
        failures.append("Match simulation timed out before completion")
    if fatal_errors:
        failures.append(f"Fatal Gazebo log errors: {len(fatal_errors)}")

    if not frames:
        failures.append("No telemetry frames recorded")
        empty_report = FullMatchReport(
            dice_scenario=dice_scenario,
            passed=False,
            referee_passed=False,
            total_score=0,
            expected_score=expected_score,
            scores={},
            violation_count=0,
            violation_codes=(),
            area2_entered=False,
            initial_dice_face=None,
            final_dice_face=None,
            dice_changed=False,
            dice_final_tilt_deg=90.0,
            sakura_placed_count=0,
            sakura_placed_zones=(),
            gobuzaki_achieved=False,
            mankai_achieved=False,
            mankai_topic_published=mankai_topic_published,
            mankai_topic_received=mankai_topic_received,
            mankai_declared=False,
            mankai_declared_time_s=mankai_declared_time_s,
            own_weeds_grounded_count=0,
            match_duration_s=0.0,
            timed_out=timed_out,
            fatal_errors=tuple(fatal_errors),
            failure_reasons=tuple(failures),
            phase_timeline=(),
            sakura_bottles=(),
            referee_dict={},
            localization_mode=localization_mode,
            localization_metrics=loc_metrics_dict,
            checkpoint_localization_errors=tuple(checkpoint_loc_errors),
        )
        return (empty_report, None)

    cfg = referee_config or RefereeConfig(team="red")
    snapshots = build_referee_snapshots(frames)
    ref_result = evaluate_run(snapshots, cfg)

    # Phase timeline observed from frames
    phase_order: list[str] = []
    phase_starts: dict[str, float] = {}
    phase_ends: dict[str, float] = {}
    for fr in frames:
        if fr.phase not in phase_starts:
            phase_order.append(fr.phase)
            phase_starts[fr.phase] = fr.sim_time
        phase_ends[fr.phase] = fr.sim_time
    timeline = tuple(
        PhaseTimingEntry(
            phase=ph,
            start_s=round(phase_starts[ph], 3),
            end_s=round(phase_ends[ph], 3),
            duration_s=round(max(0.0, phase_ends[ph] - phase_starts[ph]), 3),
        )
        for ph in phase_order
    )

    final_frame = frames[-1]
    dice_final_tilt = (
        dice_top_face_and_tilt_deg(final_frame.dice.roll, final_frame.dice.pitch, final_frame.dice.yaw)[1]
        if final_frame.dice is not None
        else 90.0
    )

    sakura_summaries: list[SakuraBottleSummary] = []
    for bname in SAKURA_TARGET_BOTTLE_NAMES:
        bp = final_frame.sakura_poses.get(bname)
        if bp is None:
            sakura_summaries.append(SakuraBottleSummary(bname, 0.0, 0.0, 0.0, 90.0, None, False))
            continue
        tilt_deg = bottle_tilt_deg(bp.roll, bp.pitch)
        upright_grounded = (abs(bp.z) <= cfg.bottle_ground_z_tolerance_m) and (
            math.radians(tilt_deg) <= cfg.bottle_upright_max_tilt_rad
        )
        cz: int | None = None
        if upright_grounded:
            for zidx, zone in COMMON_ZONES.items():
                if zone.contains(bp.x, bp.y, margin=-SAKURA_BODY_R_M):
                    cz = zidx
                    break
        sakura_summaries.append(
            SakuraBottleSummary(
                name=bname,
                final_x_m=round(bp.x, 4),
                final_y_m=round(bp.y, 4),
                final_bottom_z_m=round(bp.z, 4),
                final_tilt_deg=round(tilt_deg, 2),
                common_zone=cz,
                upright_grounded=upright_grounded,
            )
        )

    herb_summary = _analyze_herbicide_throw_in_match(
        frames,
        herbicide_throw_trace,
        target_weed_trace,
        min_launch_angle_deg=min_throw_launch_angle_deg,
    )

    task_timestamps: dict[str, float | None] = {
        "dice_done": (
            round(ref_result.dice_change_time_s, 3)
            if ref_result.dice_change_time_s is not None
            else None
        ),
        "herbicide_hit": (
            round(ref_result.opponent_weed_knockdown_time_s, 3)
            if ref_result.opponent_weed_knockdown_time_s is not None
            else None
        ),
        "sakura_done": (
            round(ref_result.sakura_completed_time_s, 3)
            if ref_result.sakura_completed_time_s is not None
            else None
        ),
        "mankai_declared": (
            round(ref_result.mankai_declared_time_s, 3)
            if ref_result.mankai_declared_time_s is not None
            else None
        ),
    }

    if not ref_result.passed:
        failures.append(
            f"Referee violations detected ({len(ref_result.violations)}): "
            f"{[c.value for c in ref_result.violation_codes]}"
        )
    if ref_result.duration_s > max_match_duration_s:
        failures.append(
            f"Match duration {ref_result.duration_s:.2f} s exceeded {max_match_duration_s:.1f} s hard limit"
        )
    if require_strict_task_order and not ref_result.task_order_valid:
        failures.append(
            f"Strict task order (dice_done < herbicide_hit < sakura_done < mankai_declared) "
            f"violated: {task_timestamps}"
        )
    if ref_result.final_dice_face != 6 or not ref_result.dice_changed:
        failures.append(
            f"Dice change to face 6 failed (init={ref_result.initial_dice_face}, "
            f"final={ref_result.final_dice_face}, changed={ref_result.dice_changed})"
        )
    if ref_result.sakura_placed_count != 6:
        failures.append(f"Expected 6 sakura bottles placed, got {ref_result.sakura_placed_count}")
    # Hard assert: all 6 sakura bottles upright & grounded in 6 DISTINCT target Common Zone slots (no duplicates)
    placed_slot_list = [b.common_zone for b in sakura_summaries if b.upright_grounded and b.common_zone is not None]
    if len(placed_slot_list) != 6 or len(set(placed_slot_list)) != 6:
        failures.append(
            f"Sakura bottles must occupy 6 unique Common Zone slots with zero duplicates/dropouts: "
            f"slots={placed_slot_list}"
        )
    elif tuple(sorted(placed_slot_list)) != TARGET_COMMON_ZONE_SEQUENCE:
        failures.append(
            f"Sakura occupied slots {tuple(sorted(placed_slot_list))} != expected {TARGET_COMMON_ZONE_SEQUENCE}"
        )
    # Hard assert: all 3 own weed bottles remain upright & undisplaced (<= 50 mm) after throw and at match end
    weed_rest_z = OBJECT_SPECS["weed_bottle"].rest_z
    own_weed_max_disp_m = 0.050
    check_frames: list[tuple[str, RecordedFrame]] = [("final", final_frame)]
    post_throw_frames = [fr for fr in frames if fr.phase == "throw_herbicide"]
    if post_throw_frames:
        check_frames.insert(0, ("post_throw", post_throw_frames[-1]))
    for label, cfr in check_frames:
        if len(cfr.weed_poses) < len(WEED_BOTTLE_NAMES):
            failures.append(f"Missing own weed telemetry at {label}: {len(cfr.weed_poses)}/3")
            continue
        for wname, wy0 in zip(WEED_BOTTLE_NAMES, RED_WEED_BOTTLE_Y):
            wp = cfr.weed_poses.get(wname)
            if wp is None:
                failures.append(f"Own weed {wname} missing at {label}")
                continue
            wtilt = bottle_tilt_deg(wp.roll, wp.pitch)
            wdisp = math.hypot(wp.x - RED_WEED_ZONE_CENTER_X, wp.y - wy0)
            wz_err = abs(wp.z - weed_rest_z)
            if (
                math.radians(wtilt) > cfg.bottle_upright_max_tilt_rad
                or wz_err > cfg.bottle_ground_z_tolerance_m
                or wdisp > own_weed_max_disp_m
            ):
                failures.append(
                    f"Own weed {wname} disturbed at {label}: tilt={wtilt:.1f} deg, "
                    f"disp={wdisp * 1000.0:.1f} mm, dz={wz_err * 1000.0:.1f} mm"
                )
    if ref_result.own_weeds_grounded_count != 3:
        failures.append(
            f"Expected all 3/3 own weeds grounded intact, got {ref_result.own_weeds_grounded_count}/3"
        )
    if not ref_result.gobuzaki_achieved:
        failures.append("Gobuzaki (5+ zones) not achieved")
    if not ref_result.mankai_achieved:
        failures.append("Mankai (Zone 12 after Gobuzaki) not achieved")
    if not mankai_topic_received or not ref_result.mankai_declared:
        failures.append(
            f"Mankai declaration not accepted (published={mankai_topic_published}, "
            f"received={mankai_topic_received}, referee_declared={ref_result.mankai_declared})"
        )
    if ref_result.total_score != expected_score:
        failures.append(f"Expected score {expected_score} pts, got {ref_result.total_score} pts")
    if require_herbicide_topple:
        if herb_summary is None:
            failures.append("Herbicide throw telemetry missing")
        else:
            if not herb_summary.pickup_succeeded:
                failures.append("Herbicide bottle pickup failed")
            if herb_summary.rail_clearance_x_m < min_throw_rail_clearance_x_m:
                failures.append(
                    f"Herbicide shoot position too close to Common Zone rail "
                    f"(clearance={herb_summary.rail_clearance_x_m:.3f}m < {min_throw_rail_clearance_x_m:.3f}m)"
                )
            if herb_summary.launch_angle_deg < min_throw_launch_angle_deg:
                failures.append(
                    f"Herbicide launch angle {herb_summary.launch_angle_deg:+.1f} deg < "
                    f"+{min_throw_launch_angle_deg:.1f} deg upward parabola requirement"
                )
            if not herb_summary.cleared_wood_frames:
                failures.append(
                    f"Herbicide throw did not clear Common Zone wood frames "
                    f"(wood_z={herb_summary.wood_clearance_z_m}, land_x={herb_summary.landing_x_m:.3f}m)"
                )
            if not herb_summary.target_weed_toppled or ref_result.opponent_weeds_knocked_down_count < 1:
                failures.append(
                    f"Opponent weed bottle ({TARGET_OPPONENT_WEED_NAME}) not toppled "
                    f"(max_tilt={herb_summary.target_weed_max_tilt_deg:.1f} deg, "
                    f"referee_knocked={ref_result.opponent_weeds_knocked_down_count})"
                )
    if localization_mode == "sensor" and localization_metrics is not None and localization_metrics.sample_count > 0:
        if localization_metrics.pos_rmse_mm > max_pos_rmse_mm:
            failures.append(
                f"Localization position RMSE {localization_metrics.pos_rmse_mm:.2f} mm > "
                f"{max_pos_rmse_mm:.1f} mm limit"
            )
        if localization_metrics.yaw_rmse_deg > max_yaw_rmse_deg:
            failures.append(
                f"Localization yaw RMSE {localization_metrics.yaw_rmse_deg:.3f} deg > "
                f"{max_yaw_rmse_deg:.2f} deg limit"
            )

    passed = len(failures) == 0

    report = FullMatchReport(
        dice_scenario=dice_scenario,
        passed=passed,
        referee_passed=ref_result.passed,
        total_score=ref_result.total_score,
        expected_score=expected_score,
        scores=ref_result.scores.to_dict(),
        violation_count=len(ref_result.violations),
        violation_codes=tuple(c.value for c in ref_result.violation_codes),
        area2_entered=ref_result.area2_entered,
        initial_dice_face=ref_result.initial_dice_face,
        final_dice_face=ref_result.final_dice_face,
        dice_changed=ref_result.dice_changed,
        dice_final_tilt_deg=round(dice_final_tilt, 2),
        sakura_placed_count=ref_result.sakura_placed_count,
        sakura_placed_zones=ref_result.sakura_placed_zones,
        gobuzaki_achieved=ref_result.gobuzaki_achieved,
        mankai_achieved=ref_result.mankai_achieved,
        mankai_topic_published=mankai_topic_published,
        mankai_topic_received=mankai_topic_received,
        mankai_declared=ref_result.mankai_declared,
        mankai_declared_time_s=(
            round(mankai_declared_time_s, 3) if mankai_declared_time_s is not None else None
        ),
        own_weeds_grounded_count=ref_result.own_weeds_grounded_count,
        match_duration_s=round(ref_result.duration_s, 3),
        timed_out=timed_out,
        fatal_errors=tuple(fatal_errors),
        failure_reasons=tuple(failures),
        phase_timeline=timeline,
        sakura_bottles=tuple(sakura_summaries),
        referee_dict=ref_result.to_dict(),
        localization_mode=localization_mode,
        localization_metrics=loc_metrics_dict,
        opponent_weeds_knocked_down_count=ref_result.opponent_weeds_knocked_down_count,
        opponent_weeds_knocked_down_names=ref_result.opponent_weeds_knocked_down_names,
        herbicide_throw=herb_summary,
        checkpoint_localization_errors=tuple(checkpoint_loc_errors),
        task_order_valid=ref_result.task_order_valid,
        task_timestamps=task_timestamps,
    )
    return (report, ref_result)


def format_console_summary(
    report: FullMatchReport,
    ref_result: RefereeResult | None = None,
) -> str:
    """Format a boxed, human-readable final match summary for terminal / `--gui` stdout."""
    del ref_result
    status = "PASS" if report.passed else "FAIL"
    w = 74
    bar = "=" * w
    sep = "-" * w
    lines = [
        "",
        f"+{bar}+",
        f"|{'SAKURA AVENUE Phase B 最終サマリー':^{w - 10}}|",
        f"+{bar}+",
        f"| 総合判定     : {status}   | 合計所要時間 : {report.match_duration_s:6.2f} s (上限 60.0 s)",
        f"| 最終スコア   : {report.total_score} / {report.expected_score} pts",
        f"|   - エリア2進入 : +{report.scores.get('area2_entry', 0)} pt  | サイコロ6変更 : +{report.scores.get('dice_change', 0)} pt",
        f"|   - 桜6本配置   : +{report.scores.get('sakura_placement', 0)} pt ({report.sakura_placed_count}/6) | 五分咲き : +{report.scores.get('gobuzaki_bonus', 0)} pt | 満開 : +{report.scores.get('mankai_bonus', 0)} pt",
        f"|   - 相手雑草転倒: {report.opponent_weeds_knocked_down_count} 本 ({', '.join(report.opponent_weeds_knocked_down_names) or 'なし'}) | 自陣雑草残存: {report.own_weeds_grounded_count}/3",
        f"| 違反件数     : {report.violation_count} 件 ({', '.join(report.violation_codes) or 'なし'})",
        f"| タスク順序   : {'OK' if report.task_order_valid else 'NG'} "
        f"(dice={report.task_timestamps.get('dice_done')}s < "
        f"herb={report.task_timestamps.get('herbicide_hit')}s < "
        f"sakura={report.task_timestamps.get('sakura_done')}s < "
        f"mankai={report.task_timestamps.get('mankai_declared')}s)",
        f"+{sep}+",
    ]
    ht = report.herbicide_throw
    if ht is not None:
        wz = f"{ht.wood_clearance_z_m:.3f}m" if ht.wood_clearance_z_m is not None else "N/A"
        lines.extend(
            [
                f"| [除草剤投擲] 射撃X={ht.shoot_robot_x_m:.3f}m (木枠余裕 {ht.rail_clearance_x_m:.3f}m) / 飛距離={ht.throw_range_m:.3f}m",
                f"|   射出仰角={ht.launch_angle_deg:+.1f}° (初速 {ht.launch_speed_mps:.2f} m/s) / 頂点Z={ht.apex_z_m:.3f}m / 木枠Z={wz}",
                f"|   着弾=({ht.landing_x_m:.3f}m, {ht.landing_y_m:.3f}m) / 横誤差={ht.lateral_error_mm:+.1f}mm / 標的={ht.target_weed_name}: {'転倒' if ht.target_weed_toppled else '残存'} ({ht.target_weed_max_tilt_deg:.1f}°)",
                f"+{sep}+",
            ]
        )
    lines.append("| [桜ボトル 6 本最終配置]")
    for b in report.sakura_bottles:
        zlbl = f"Zone {b.common_zone:2d}" if b.common_zone is not None else "枠外/NG"
        lines.append(
            f"|   {b.name:14s}: {zlbl}  ({b.final_x_m:.3f}, {b.final_y_m:.3f})  傾斜={b.final_tilt_deg:5.2f}°  直立={'OK' if b.upright_grounded else 'NG'}"
        )
    lm = report.localization_metrics or {}
    if lm.get("sample_count", 0) > 0:
        lines.extend(
            [
                f"+{sep}+",
                f"| [自己位置推定 ({report.localization_mode})] "
                f"位置 RMSE={lm.get('pos_rmse_mm', 0.0):.2f}mm (Max {lm.get('pos_max_mm', 0.0):.2f}mm) | "
                f"姿勢 RMSE={lm.get('yaw_rmse_deg', 0.0):.3f}° (Max {lm.get('yaw_max_deg', 0.0):.3f}°)",
            ]
        )
    lines.append(f"+{sep}+")
    lines.append("| [フェーズ別所要時間]")
    for entry in report.phase_timeline:
        lines.append(
            f"|   {entry.phase:28s}: {entry.start_s:6.2f}s -> {entry.end_s:6.2f}s  ({entry.duration_s:5.2f}s)"
        )
    if report.failure_reasons:
        lines.append(f"+{sep}+")
        lines.append("| [不合格理由]")
        for reason in report.failure_reasons:
            lines.append(f"|   - {reason}")
    lines.append(f"+{bar}+")
    return "\n".join(lines)


def render_full_match_report_markdown(
    report: FullMatchReport,
    ref_result: RefereeResult | None = None,
) -> str:
    """Render concise Markdown summary with score, localization accuracy, throw result, and timeline."""
    status = "PASS" if report.passed else "FAIL"
    zones_str = ", ".join(str(z) for z in report.sakura_placed_zones) or "none"
    mankai_time = (
        f"{report.mankai_declared_time_s:.2f} s"
        if report.mankai_declared_time_s is not None
        else "N/A"
    )
    lm = report.localization_metrics or {}
    ht = report.herbicide_throw
    ts = report.task_timestamps or {}
    lines = [
        "## Full-Field Autonomous Match Report (Phase B: All 3 Mechanisms + Sensor-Based Localization)",
        "",
        f"- **Result**: `{status}` | **Total Score**: **{report.total_score} / {report.expected_score} pts** | "
        f"**Match Duration**: `{report.match_duration_s:.2f} s` (limit `<= 60.0 s`)",
        f"- **Strict Task Order**: `{'PASS' if report.task_order_valid else 'FAIL'}` "
        f"(`dice={ts.get('dice_done')}s < herbicide={ts.get('herbicide_hit')}s < "
        f"sakura={ts.get('sakura_done')}s < mankai={ts.get('mankai_declared')}s`)",
        f"- **Localization Mode**: `{report.localization_mode}` (ground truth strictly isolated from controller)",
        f"- **Dice**: `{report.dice_scenario}` ({report.initial_dice_face} -> {report.final_dice_face}, "
        f"tilt `{report.dice_final_tilt_deg:.2f}°`, score `+{report.scores.get('dice_change', 0)} pt`)",
        f"- **Sakura Placement**: `{report.sakura_placed_count}/6` (zones: `{zones_str}`, "
        f"Gobuzaki: `{'Yes' if report.gobuzaki_achieved else 'No'}`, "
        f"Mankai: `{'Yes' if report.mankai_achieved else 'No'}`)",
        f"- **Opponent Weed Knockdown**: `{report.opponent_weeds_knocked_down_count}` "
        f"(`{', '.join(report.opponent_weeds_knocked_down_names) or 'none'}`)",
        f"- **Mankai ROS Topic (`{MANKAI_DECLARATION_TOPIC}`)**: "
        f"published=`{report.mankai_topic_published}`, received=`{report.mankai_topic_received}`, "
        f"accepted=`{report.mankai_declared}` at `{mankai_time}`",
        f"- **Violations**: `{report.violation_count}` (`{', '.join(report.violation_codes) or 'none'}`) | "
        f"**Own Weeds Grounded**: `{report.own_weeds_grounded_count}/3`",
    ]
    if ht is not None:
        wood_z_str = f"{ht.wood_clearance_z_m:.3f} m" if ht.wood_clearance_z_m is not None else "N/A"
        lines.extend(
            [
                "",
                "### Herbicide Pickup & Opponent Weed Throw Result",
                "| Metric | Value |",
                "| --- | --- |",
                f"| Pickup & Windup | `{'PASS' if ht.pickup_succeeded else 'FAIL'}` |",
                f"| On-Route Shoot Position | `X = {ht.shoot_robot_x_m:.3f} m` (`{ht.rail_clearance_x_m:.3f} m` west of Common Zone rail) |",
                f"| Upward Parabolic Launch | `{'PASS' if ht.upward_parabola else 'FAIL'}` (angle `{ht.launch_angle_deg:+.1f}°`, speed `{ht.launch_speed_mps:.2f} m/s`) |",
                f"| Target Weed (`{ht.target_weed_name}`) | **{'TOPPLED' if ht.target_weed_toppled else 'STANDING'}** (max tilt `{ht.target_weed_max_tilt_deg:.1f}°`, final `{ht.target_weed_final_tilt_deg:.1f}°`) |",
                f"| Common Zone Wood Clearance | `{'PASS' if ht.cleared_wood_frames else 'FAIL'}` (min Z `{wood_z_str}` > `0.089 m`, apex `{ht.apex_z_m:.3f} m`) |",
                f"| Landing Position (World) | `X = {ht.landing_x_m:.3f} m`, `Y = {ht.landing_y_m:.3f} m` (range `{ht.throw_range_m:.3f} m`) |",
                f"| Lateral Deviation vs Target Y | `{ht.lateral_error_mm:+.1f} mm` |",
            ]
        )
    if lm.get("sample_count", 0) > 0:
        lines.extend(
            [
                "",
                "### Localization Accuracy (Measuring Wheels + IMU + Single 2D LiDAR EKF)",
                "| Metric | Mean | RMSE | Max | Target |",
                "| --- | ---: | ---: | ---: | ---: |",
                f"| Position Error (mm) | {lm.get('pos_mean_mm', 0.0):.2f} | {lm.get('pos_rmse_mm', 0.0):.2f} | {lm.get('pos_max_mm', 0.0):.2f} | ≤ 15.0 mm RMSE |",
                f"| Yaw Error (deg) | {lm.get('yaw_mean_deg', 0.0):.3f} | {lm.get('yaw_rmse_deg', 0.0):.3f} | {lm.get('yaw_max_deg', 0.0):.3f} | ≤ 1.50° RMSE |",
                f"- **LiDAR Scan-to-Map Updates**: `{lm.get('lidar_update_count', 0)}` scans across `{lm.get('sample_count', 0)}` evaluated frames",
            ]
        )
    if report.checkpoint_localization_errors:
        lines.extend(
            [
                "",
                "### Checkpoint Localization Errors",
                "| Checkpoint | Time (s) | Pos Error (mm) | dX (mm) | dY (mm) | Yaw Error (deg) |",
                "| --- | ---: | ---: | ---: | ---: | ---: |",
            ]
        )
        for ck in report.checkpoint_localization_errors:
            lines.append(
                f"| `{ck.checkpoint}` | {ck.sim_time_s:.2f} | {ck.pos_err_mm:.2f} | "
                f"{ck.dx_mm:+.2f} | {ck.dy_mm:+.2f} | {ck.yaw_err_deg:+.3f}° |"
            )
    lines.extend(
        [
            "",
            "### Phase Timeline",
            "| Phase | Start (s) | End (s) | Duration (s) |",
            "| --- | ---: | ---: | ---: |",
        ]
    )
    for entry in report.phase_timeline:
        lines.append(
            f"| `{entry.phase}` | {entry.start_s:.2f} | {entry.end_s:.2f} | {entry.duration_s:.2f} |"
        )

    lines.extend(
        [
            "",
            "### Sakura Bottle Final Placements",
            "| Bottle | X (m) | Y (m) | Bottom Z (m) | Tilt (deg) | Common Zone | Upright |",
            "| --- | ---: | ---: | ---: | ---: | :---: | :---: |",
        ]
    )
    for b in report.sakura_bottles:
        zone_lbl = f"Zone {b.common_zone}" if b.common_zone is not None else "-"
        lines.append(
            f"| `{b.name}` | {b.final_x_m:.3f} | {b.final_y_m:.3f} | "
            f"{b.final_bottom_z_m:.4f} | {b.final_tilt_deg:.2f}° | {zone_lbl} | "
            f"{'YES' if b.upright_grounded else 'NO'} |"
        )

    if report.failure_reasons:
        lines.extend(["", "### Failure Reasons"])
        for reason in report.failure_reasons:
            lines.append(f"- {reason}")

    if ref_result is not None:
        lines.extend(["", format_referee_markdown(ref_result, title="Referee Automated Score Breakdown")])

    return "\n".join(lines) + "\n"


def write_full_match_reports(
    report: FullMatchReport,
    ref_result: RefereeResult | None,
    output_dir: Path,
) -> tuple[Path, Path]:
    """Write `full_match_report.json` and `full_match_report.md` into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / "full_match_report.json"
    md_path = output_dir / "full_match_report.md"
    json_path.write_text(
        json.dumps(asdict(report), indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    md_path.write_text(render_full_match_report_markdown(report, ref_result), encoding="utf-8")
    return (json_path, md_path)


# =============================================================================
# Gazebo Fortress Full-Field Match Runner (Headless CI & Real-Time `--gui`)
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


def _publish_zero_velocity(pub_vel: Any, *, count: int = 15, dt: float = 0.02) -> None:
    """Publish repeated zero Twist commands so Gazebo VelocityControl halts reliably."""
    from geometry_msgs.msg import Twist

    zero = Twist()
    for _ in range(count):
        pub_vel.publish(zero)
        time.sleep(dt)


def _lidar_scan_to_ros_msg(scan: LidarScan2D, frame_id: str) -> Any:
    """Convert `LidarScan2D` to a ROS 2 `sensor_msgs/msg/LaserScan` message."""
    from sensor_msgs.msg import LaserScan

    msg = LaserScan()
    msg.header.frame_id = frame_id
    msg.angle_min = float(scan.angle_min_rad)
    msg.angle_max = float(
        scan.angle_min_rad + max(0, len(scan.ranges_m) - 1) * scan.angle_increment_rad
    )
    msg.angle_increment = float(scan.angle_increment_rad)
    msg.range_min = float(scan.min_range_m)
    msg.range_max = float(scan.max_range_m)
    msg.ranges = [float(r) for r in scan.ranges_m]
    return msg


def advance_plan_time_with_convergence_gate(
    plan_t: float,
    dt_sim: float,
    plan: FullMatchPlan,
    est_pose: RobotPose2D | EstimatedPose2D,
    *,
    converged_seg_indices: set[int],
    gate_wait_s: float,
    pos_tol_m: float = 0.008,
    yaw_tol_rad: float = math.radians(1.0),
    max_wait_s: float = 1.00,
) -> tuple[float, float, bool]:
    """Advance `plan_t` by `dt_sim` (sim_time), holding at `converge_before` boundaries
    until the sensor-estimated pose converges within `(pos_tol_m, yaw_tol_rad)`."""
    dt = max(0.0, dt_sim)
    next_t = plan_t + dt
    for idx, seg in enumerate(plan.segments):
        if not seg.converge_before or idx in converged_seg_indices:
            continue
        # Trigger gate when crossing or holding at seg.t_start
        if plan_t <= seg.t_start + 1e-6 and next_t >= seg.t_start - 1e-6:
            pos_err = math.hypot(est_pose.x - seg.x0, est_pose.y - seg.y0)
            yaw_err = abs(_wrap_angle(est_pose.yaw - seg.yaw0))
            if (pos_err <= pos_tol_m and yaw_err <= yaw_tol_rad) or gate_wait_s >= max_wait_s:
                converged_seg_indices.add(idx)
                return (next_t, 0.0, False)
            return (seg.t_start, gate_wait_s + dt, True)
    return (next_t, 0.0, False)


def run_full_match(
    params: FullMatchParams | None = None,
    *,
    dice_initial_rpy: tuple[float, float, float] | None = None,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    timeout_sec: float | None = None,
    base_env: Mapping[str, str] | None = None,
    gui: bool = False,
    hold_gui: bool = True,
    real_time_factor: float = 1.0,
    output_dir: Path | None = None,
) -> tuple[FullMatchReport, RefereeResult | None]:
    """Run the full-field autonomous match in Gazebo Fortress (sensor-based by default)."""
    if shutil.which("ign") is None:
        raise RuntimeError("Gazebo Fortress (`ign`) is not installed in this environment")

    import rclpy
    from geometry_msgs.msg import Twist
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, Float64

    cfg = params or FullMatchParams()
    effective_timeout = (
        timeout_sec
        if timeout_sec is not None
        else (1800.0 if gui else 420.0)
    )
    plan = build_full_match_plan(cfg, dice_initial_rpy=dice_initial_rpy)
    robot_sdf = build_full_match_cad_robot_sdf(
        cfg,
        cad_build_dir=cad_build_dir,
        base_env=base_env,
    )
    world_sdf_text = generate_full_match_world_sdf(
        robot_sdf,
        cfg,
        dice_initial_rpy=dice_initial_rpy,
        real_time_factor=real_time_factor,
    )

    with tempfile.TemporaryDirectory(prefix="harurobo_full_match_") as tmpdir:
        world_path = Path(tmpdir) / f"{WORLD_NAME}.sdf"
        world_path.write_text(world_sdf_text, encoding="utf-8")

        env = build_gazebo_env(world_path, base_env=base_env)
        unique_id = uuid.uuid4().hex[:8]
        env["IGN_PARTITION"] = f"harurobo_match_{unique_id}"
        domain_id = 30 + (int(unique_id[:4], 16) % 60)
        env["ROS_DOMAIN_ID"] = str(domain_id)
        os.environ["ROS_DOMAIN_ID"] = str(domain_id)

        # Strict localization separation:
        # In "sensor" mode, the controller ONLY receives SensorFusionLocalization output
        # (measuring wheels + IMU + single front 2D LiDAR EKF). Ground truth is strictly
        # confined to the plant sensor simulator, Referee scoring, and post-hoc evaluation.
        sensor_loc: SensorFusionLocalization | None = None
        gt_loc: GroundTruthLocalization | None = None
        sensor_sim: SensorSuiteSimulator | None = None
        if cfg.localization_mode == "sensor":
            sensor_loc = SensorFusionLocalization(
                RED_SPAWN_XY[0],
                RED_SPAWN_XY[1],
                0.0,
                config=cfg.ekf_config,
            )
            sensor_sim = SensorSuiteSimulator(cfg.sensor_noise)
            localization: LocalizationSource = sensor_loc
        else:
            gt_loc = GroundTruthLocalization()
            localization = gt_loc

        lock = threading.Lock()
        pose_cond = threading.Condition(lock)
        stop_event = threading.Event()
        sim_time_reached = 0.0
        clock_sim_time = 0.0
        active_phase = "startup_settle"
        latest_robot: ObjectPose | None = None
        latest_dice: ObjectPose | None = None
        latest_sakura: dict[str, ObjectPose] = {}
        latest_weeds: dict[str, ObjectPose] = {}
        latest_herbicide: ObjectPose | None = None
        latest_opp_weeds: dict[str, ObjectPose] = {}
        latest_scans: tuple[LidarScan2D, ...] = ()
        last_lidar_t = -1.0

        herbicide_throw_trace: list[ObjectPose] = []
        target_weed_trace: list[ObjectPose] = []
        throw_trace_end_sim_t: float | None = None

        sakura_set = set(SAKURA_TARGET_BOTTLE_NAMES)
        weed_set = set(WEED_BOTTLE_NAMES)
        opp_weed_set = set(OPPONENT_WEED_BOTTLE_NAMES)

        bridge_cmd = [
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
            f"{ROBOT_CMD_VEL_TOPIC}@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            *[
                f"{topic}@std_msgs/msg/Float64]ignition.msgs.Double"
                for topic in ALL_MATCH_JOINT_CMD_TOPICS.values()
            ],
        ]

        gz_cmd = ["ign", "gazebo", "-r", "-v", "2", str(world_path)]
        if not gui:
            gz_cmd.insert(2, "-s")

        recorded_frames: list[RecordedFrame] = []
        est_eval_poses: list[tuple[float, float, float]] = []
        gt_eval_poses: list[tuple[float, float, float]] = []
        checkpoint_loc_errors: list[CheckpointLocError] = []
        recorded_checkpoints: set[str] = set()
        mankai_topic_published = False
        mankai_topic_received = False
        mankai_declared_time_s: float | None = None
        timed_out = False
        report: FullMatchReport | None = None
        ref_result: RefereeResult | None = None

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

            def _pose_reader() -> None:
                nonlocal sim_time_reached, latest_robot, latest_dice
                nonlocal latest_herbicide, latest_scans, last_lidar_t, throw_trace_end_sim_t
                parser = PoseVStreamParser()
                assert pose_proc.stdout is not None
                for raw_line in pose_proc.stdout:
                    if stop_event.is_set():
                        break
                    frame = parser.feed_line(raw_line)
                    if frame is None:
                        continue
                    with pose_cond:
                        if frame.sim_time > sim_time_reached:
                            sim_time_reached = frame.sim_time
                        if DICE_MODEL_NAME in frame.poses:
                            latest_dice = frame.poses[DICE_MODEL_NAME]
                        for sname in sakura_set:
                            if sname in frame.poses:
                                latest_sakura[sname] = frame.poses[sname]
                        for wname in weed_set:
                            if wname in frame.poses:
                                latest_weeds[wname] = frame.poses[wname]
                        if active_phase == "throw_herbicide":
                            throw_trace_end_sim_t = frame.sim_time + 1.0
                        in_throw_window = active_phase == "throw_herbicide" or (
                            throw_trace_end_sim_t is not None and frame.sim_time <= throw_trace_end_sim_t
                        )
                        if HERBICIDE_TARGET_BOTTLE_NAME in frame.poses:
                            latest_herbicide = frame.poses[HERBICIDE_TARGET_BOTTLE_NAME]
                            if in_throw_window:
                                herbicide_throw_trace.append(latest_herbicide)
                        for owname in opp_weed_set:
                            if owname in frame.poses:
                                latest_opp_weeds[owname] = frame.poses[owname]
                                if owname == TARGET_OPPONENT_WEED_NAME and in_throw_window:
                                    target_weed_trace.append(frame.poses[owname])
                        if ROBOT_MODEL_NAME in frame.poses:
                            latest_robot = frame.poses[ROBOT_MODEL_NAME]
                            if gt_loc is not None:
                                gt_loc.update_from_object_pose(latest_robot)
                            elif sensor_sim is not None and sensor_loc is not None:
                                odom_imu = sensor_sim.sample_odom_and_imu(
                                    latest_robot.sim_time,
                                    latest_robot.x,
                                    latest_robot.y,
                                    latest_robot.yaw,
                                )
                                if odom_imu is not None:
                                    sensor_loc.ingest_odom_and_imu(odom_imu[0], odom_imu[1])
                                if (latest_robot.sim_time - last_lidar_t) >= cfg.lidar_scan_period_s:
                                    last_lidar_t = latest_robot.sim_time
                                    dyn_obs: list[CircleObstacle2D] = []
                                    if latest_dice is not None and latest_dice.z < 0.14:
                                        dyn_obs.append(CircleObstacle2D(latest_dice.x, latest_dice.y, 0.085))
                                    for bp in latest_sakura.values():
                                        if bp.z < 0.06:
                                            dyn_obs.append(CircleObstacle2D(bp.x, bp.y, SAKURA_BODY_R_M))
                                    for wp in latest_weeds.values():
                                        dyn_obs.append(CircleObstacle2D(wp.x, wp.y, WEED_BODY_R_M))
                                    if latest_herbicide is not None and latest_herbicide.z < 0.06:
                                        dyn_obs.append(
                                            CircleObstacle2D(
                                                latest_herbicide.x, latest_herbicide.y, HERBICIDE_BODY_R_M
                                            )
                                        )
                                    for owp in latest_opp_weeds.values():
                                        dyn_obs.append(CircleObstacle2D(owp.x, owp.y, WEED_BODY_R_M))
                                    scans = sensor_sim.sample_lidar_scans(
                                        latest_robot.sim_time,
                                        latest_robot.x,
                                        latest_robot.y,
                                        latest_robot.yaw,
                                        dynamic_obstacles=dyn_obs,
                                    )
                                    latest_scans = scans
                                    sensor_loc.ingest_lidar_scans(scans)
                        pose_cond.notify_all()

            pose_thread = threading.Thread(target=_pose_reader, daemon=True)
            pose_thread.start()

            rclpy_inited = False
            ctrl_node = None
            referee_node = None
            pub_vel = None
            sim_t0: float | None = None
            last_ctrl_sim_t: float | None = None
            plan_t = 0.0
            gate_wait_s = 0.0
            converged_seg_indices: set[int] = set()
            last_announced_phase: str | None = None
            last_record_t = -1.0
            last_scan_pub_t = -1.0

            try:
                if not rclpy.ok():
                    rclpy.init()
                    rclpy_inited = True
                ctrl_node = rclpy.create_node(f"full_match_ctrl_{unique_id}")
                referee_node = rclpy.create_node(f"full_match_referee_{unique_id}")

                pub_vel = ctrl_node.create_publisher(Twist, ROBOT_CMD_VEL_TOPIC, 10)
                pub_joints = {
                    jn: ctrl_node.create_publisher(Float64, topic, 10)
                    for jn, topic in ALL_MATCH_JOINT_CMD_TOPICS.items()
                }
                pub_mankai = ctrl_node.create_publisher(Bool, MANKAI_DECLARATION_TOPIC, 10)
                pub_lidar_front = ctrl_node.create_publisher(LaserScan, "/sensors/lidar_front/scan", 10)

                def _on_clock_msg(msg: Clock) -> None:
                    nonlocal clock_sim_time, sim_time_reached
                    t_clk = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
                    with pose_cond:
                        if t_clk > clock_sim_time:
                            clock_sim_time = t_clk
                        if t_clk > sim_time_reached:
                            sim_time_reached = t_clk

                ctrl_node.create_subscription(Clock, "/clock", _on_clock_msg, 10)

                def _on_mankai_msg(msg: Bool) -> None:
                    nonlocal mankai_topic_received, mankai_declared_time_s
                    if msg.data and not mankai_topic_received:
                        mankai_topic_received = True
                        with lock:
                            cur_t = max(sim_time_reached, clock_sim_time)
                        if sim_t0 is not None:
                            mankai_declared_time_s = max(0.0, cur_t - sim_t0)

                referee_node.create_subscription(
                    Bool, MANKAI_DECLARATION_TOPIC, _on_mankai_msg, 10
                )

                deadline = time.monotonic() + effective_timeout
                while True:
                    if gz_proc.poll() is not None:
                        break
                    if time.monotonic() >= deadline:
                        timed_out = True
                        _publish_zero_velocity(pub_vel)
                        break

                    rclpy.spin_once(referee_node, timeout_sec=0.0)
                    rclpy.spin_once(ctrl_node, timeout_sec=0.0)

                    # Wait strictly for new Gazebo sim_time updates (no wall-clock drift under low RTF)
                    with pose_cond:
                        if (
                            sim_t0 is not None
                            and last_ctrl_sim_t is not None
                            and sim_time_reached <= last_ctrl_sim_t + 1e-6
                        ):
                            pose_cond.wait(timeout=0.005)
                        cur_sim_t = sim_time_reached
                        cur_robot_obj = latest_robot
                        cur_dice_obj = latest_dice
                        cur_sakura_copy = dict(latest_sakura)
                        cur_weeds_copy = dict(latest_weeds)
                        cur_herbicide_obj = latest_herbicide
                        cur_opp_weeds_copy = dict(latest_opp_weeds)
                        cur_scans = latest_scans

                    # Robot controller ONLY queries `localization.get_robot_pose()` (no ground truth)
                    robot_pose_2d = localization.get_robot_pose()

                    has_telemetry = (
                        robot_pose_2d is not None
                        and cur_robot_obj is not None
                        and cur_dice_obj is not None
                        and len(cur_sakura_copy) == len(SAKURA_TARGET_BOTTLE_NAMES)
                        and len(cur_weeds_copy) == len(WEED_BOTTLE_NAMES)
                        and cur_herbicide_obj is not None
                        and len(cur_opp_weeds_copy) == len(OPPONENT_WEED_BOTTLE_NAMES)
                    )
                    bridge_ready = (
                        pub_vel.get_subscription_count() > 0
                        and all(p.get_subscription_count() > 0 for p in pub_joints.values())
                        and pub_mankai.get_subscription_count() > 0
                    )

                    if has_telemetry and bridge_ready and sim_t0 is None:
                        sim_t0 = cur_sim_t
                        last_ctrl_sim_t = cur_sim_t
                        plan_t = 0.0
                        gate_wait_s = 0.0

                    if sim_t0 is None or robot_pose_2d is None or cur_robot_obj is None:
                        time.sleep(0.005)
                        continue

                    # Skip duplicate wall-clock ticks if Gazebo sim_time has not advanced yet
                    if last_ctrl_sim_t is not None and cur_sim_t <= last_ctrl_sim_t + 1e-6 and recorded_frames:
                        continue

                    dt_sim = max(0.0, cur_sim_t - (last_ctrl_sim_t if last_ctrl_sim_t is not None else cur_sim_t))
                    last_ctrl_sim_t = cur_sim_t
                    elapsed_sim = max(0.0, cur_sim_t - sim_t0)

                    plan_t, gate_wait_s, _holding_gate = advance_plan_time_with_convergence_gate(
                        plan_t,
                        dt_sim,
                        plan,
                        robot_pose_2d,
                        converged_seg_indices=converged_seg_indices,
                        gate_wait_s=gate_wait_s,
                        pos_tol_m=cfg.converge_pos_tol_m,
                        yaw_tol_rad=cfg.converge_yaw_tol_rad,
                        max_wait_s=cfg.converge_max_wait_s,
                    )

                    cmd = sample_full_match_setpoint(plan_t, plan, cfg)
                    with lock:
                        active_phase = cmd.phase

                    # Real-time phase progress output (flushed immediately for `--gui` monitoring)
                    if cmd.phase != last_announced_phase:
                        if last_announced_phase is not None:
                            print(f"[t={elapsed_sim:6.2f}s] {last_announced_phase} 完了", flush=True)
                        print(f"[t={elapsed_sim:6.2f}s] {cmd.phase} 開始", flush=True)
                        last_announced_phase = cmd.phase

                    # Capture instantaneous localization error at herbicide pickup & throw start
                    if cmd.phase in ("pickup_herbicide", "throw_herbicide") and cmd.phase not in recorded_checkpoints:
                        recorded_checkpoints.add(cmd.phase)
                        dx_mm = (robot_pose_2d.x - cur_robot_obj.x) * 1000.0
                        dy_mm = (robot_pose_2d.y - cur_robot_obj.y) * 1000.0
                        yaw_err_deg = math.degrees(_wrap_angle(robot_pose_2d.yaw - cur_robot_obj.yaw))
                        checkpoint_loc_errors.append(
                            CheckpointLocError(
                                checkpoint=cmd.phase,
                                sim_time_s=round(elapsed_sim, 3),
                                pos_err_mm=round(math.hypot(dx_mm, dy_mm), 2),
                                dx_mm=round(dx_mm, 2),
                                dy_mm=round(dy_mm, 2),
                                yaw_err_deg=round(yaw_err_deg, 3),
                            )
                        )

                    vx_b, vy_b, wz = compute_omni_body_cmd(
                        robot_pose_2d,
                        cmd.robot_ref_x_m,
                        cmd.robot_ref_y_m,
                        cmd.robot_ref_yaw_rad,
                        cmd.robot_ref_vx_mps,
                        cmd.robot_ref_vy_mps,
                        cmd.robot_ref_wz_rps,
                        cfg.omni_params,
                    )
                    tw = Twist()
                    tw.linear.x = vx_b
                    tw.linear.y = vy_b
                    tw.angular.z = wz
                    pub_vel.publish(tw)

                    joint_targets = {
                        DICE_LIFT_JOINT_NAME: cmd.dice.lift_m,
                        DICE_WRIST_JOINT_NAME: cmd.dice.wrist_roll_rad,
                        DICE_CLAMP_LEFT_JOINT_NAME: cmd.dice.clamp_m,
                        DICE_CLAMP_RIGHT_JOINT_NAME: cmd.dice.clamp_m,
                        SAKURA_LEFT_LIFT_JOINT: cmd.sakura_left.lift_m,
                        SAKURA_LEFT_SLIDE_JOINT: cmd.sakura_left.slide_m,
                        SAKURA_LEFT_FORK_JOINTS[0]: cmd.sakura_left.forks_m[0],
                        SAKURA_LEFT_FORK_JOINTS[1]: cmd.sakura_left.forks_m[1],
                        SAKURA_LEFT_FORK_JOINTS[2]: cmd.sakura_left.forks_m[2],
                        SAKURA_RIGHT_LIFT_JOINT: cmd.sakura_right.lift_m,
                        SAKURA_RIGHT_SLIDE_JOINT: cmd.sakura_right.slide_m,
                        SAKURA_RIGHT_FORK_JOINTS[0]: cmd.sakura_right.forks_m[0],
                        SAKURA_RIGHT_FORK_JOINTS[1]: cmd.sakura_right.forks_m[1],
                        SAKURA_RIGHT_FORK_JOINTS[2]: cmd.sakura_right.forks_m[2],
                        HERBICIDE_SWING_JOINT: cmd.herbicide.swing_rad,
                        HERBICIDE_CLAMP_LEFT_JOINT: cmd.herbicide.clamp_rad,
                        HERBICIDE_CLAMP_RIGHT_JOINT: cmd.herbicide.clamp_rad,
                    }
                    for jn, val in joint_targets.items():
                        pub_joints[jn].publish(Float64(data=val))

                    if cur_scans and (elapsed_sim - last_scan_pub_t) >= cfg.lidar_scan_period_s:
                        last_scan_pub_t = elapsed_sim
                        for sc in cur_scans:
                            if sc.sensor_name == "lidar_front":
                                pub_lidar_front.publish(_lidar_scan_to_ros_msg(sc, "lidar_front_link"))

                    if cmd.declare_mankai:
                        pub_mankai.publish(Bool(data=True))
                        mankai_topic_published = True
                        rclpy.spin_once(referee_node, timeout_sec=0.0)

                    # Record Referee & localization evaluation frames at ~10 Hz (sim_time)
                    if (elapsed_sim - last_record_t) >= 0.10 or cmd.done:
                        last_record_t = elapsed_sim
                        est_eval_poses.append((robot_pose_2d.x, robot_pose_2d.y, robot_pose_2d.yaw))
                        gt_eval_poses.append((cur_robot_obj.x, cur_robot_obj.y, cur_robot_obj.yaw))
                        recorded_frames.append(
                            RecordedFrame(
                                sim_time=elapsed_sim,
                                phase=cmd.phase,
                                robot=cur_robot_obj,
                                dice=cur_dice_obj,
                                sakura_poses=cur_sakura_copy,
                                weed_poses=cur_weeds_copy,
                                slide_left_m=cmd.sakura_left.slide_m,
                                slide_right_m=cmd.sakura_right.slide_m,
                                mankai_declared=mankai_topic_received,
                                herbicide_pose=cur_herbicide_obj,
                                opponent_weed_poses=cur_opp_weeds_copy,
                                herbicide_swing_rad=cmd.herbicide.swing_rad,
                            )
                        )

                    if cmd.done:
                        if last_announced_phase is not None:
                            print(f"[t={elapsed_sim:6.2f}s] {last_announced_phase} 完了", flush=True)
                        _publish_zero_velocity(pub_vel)
                        break

                # Evaluate & print boxed summary immediately upon match completion (before GUI hold!)
                gz_log.seek(0)
                pre_gazebo_output = gz_log.read()
                pre_fatal = tuple(find_fatal_log_errors(pre_gazebo_output))
                lidar_updates = sensor_loc.lidar_update_count if sensor_loc is not None else 0
                loc_metrics = compute_localization_metrics(
                    est_eval_poses,
                    gt_eval_poses,
                    lidar_update_count=lidar_updates,
                )
                report, ref_result = evaluate_full_match_telemetry(
                    dice_scenario=cfg.dice_scenario,
                    frames=recorded_frames,
                    mankai_topic_published=mankai_topic_published,
                    mankai_topic_received=mankai_topic_received,
                    mankai_declared_time_s=mankai_declared_time_s,
                    timed_out=timed_out,
                    fatal_errors=pre_fatal,
                    localization_mode=cfg.localization_mode,
                    localization_metrics=loc_metrics,
                    max_pos_rmse_mm=cfg.max_pos_rmse_mm,
                    max_yaw_rmse_deg=cfg.max_yaw_rmse_deg,
                    max_match_duration_s=cfg.max_match_duration_s,
                    min_throw_launch_angle_deg=cfg.min_throw_launch_angle_deg,
                    min_throw_rail_clearance_x_m=cfg.min_throw_rail_clearance_x_m,
                    herbicide_throw_trace=herbicide_throw_trace,
                    target_weed_trace=target_weed_trace,
                    checkpoint_loc_errors=checkpoint_loc_errors,
                )
                print(format_console_summary(report, ref_result), flush=True)
                if output_dir is not None:
                    write_full_match_reports(report, ref_result, output_dir)

                # Ensure robot is completely stopped while holding GUI open after goal completion
                if gui and hold_gui and gz_proc.poll() is None:
                    print(
                        "\n[GUI] 試合終了・機体停止完了。Gazebo ウィンドウを閉じるか Ctrl+C で終了します。",
                        flush=True,
                    )
                    zero_tw = Twist()
                    try:
                        while gz_proc.poll() is None:
                            pub_vel.publish(zero_tw)
                            time.sleep(0.20)
                    except KeyboardInterrupt:
                        pass
            finally:
                stop_event.set()
                with pose_cond:
                    pose_cond.notify_all()
                if pub_vel is not None:
                    try:
                        _publish_zero_velocity(pub_vel, count=5, dt=0.01)
                    except Exception:
                        pass
                if ctrl_node is not None:
                    ctrl_node.destroy_node()
                if referee_node is not None:
                    referee_node.destroy_node()
                if rclpy_inited and rclpy.ok():
                    rclpy.shutdown()
                _terminate_process(pose_proc)
                _terminate_process(bridge_proc)
                _terminate_process(gz_proc)
                pose_thread.join(timeout=3.0)
                gz_log.seek(0)
                gazebo_output = gz_log.read()

    # Re-check fatal Gazebo log errors after clean shutdown
    fatal_errors = tuple(find_fatal_log_errors(gazebo_output))
    if report is None or fatal_errors != report.fatal_errors:
        lidar_updates = sensor_loc.lidar_update_count if sensor_loc is not None else 0
        loc_metrics = compute_localization_metrics(
            est_eval_poses,
            gt_eval_poses,
            lidar_update_count=lidar_updates,
        )
        report, ref_result = evaluate_full_match_telemetry(
            dice_scenario=cfg.dice_scenario,
            frames=recorded_frames,
            mankai_topic_published=mankai_topic_published,
            mankai_topic_received=mankai_topic_received,
            mankai_declared_time_s=mankai_declared_time_s,
            timed_out=timed_out,
            fatal_errors=fatal_errors,
            localization_mode=cfg.localization_mode,
            localization_metrics=loc_metrics,
            max_pos_rmse_mm=cfg.max_pos_rmse_mm,
            max_yaw_rmse_deg=cfg.max_yaw_rmse_deg,
            max_match_duration_s=cfg.max_match_duration_s,
            min_throw_launch_angle_deg=cfg.min_throw_launch_angle_deg,
            min_throw_rail_clearance_x_m=cfg.min_throw_rail_clearance_x_m,
            herbicide_throw_trace=herbicide_throw_trace,
            target_weed_trace=target_weed_trace,
            checkpoint_loc_errors=checkpoint_loc_errors,
        )
        if output_dir is not None:
            write_full_match_reports(report, ref_result, output_dir)
    return (report, ref_result)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Run the SAKURA AVENUE full-field Phase B autonomous match in Gazebo Fortress "
            "(all 3 mechanisms + sensor-based EKF+LiDAR localization; supports --gui)."
        )
    )
    parser.add_argument(
        "--dice-scenario",
        default="face6_minus_y_plus90",
        choices=list(STANDARD_DICE_SCENARIOS.keys()),
        help="Initial 150 mm dice orientation scenario (default: face6_minus_y_plus90)",
    )
    parser.add_argument(
        "--localization",
        default="sensor",
        choices=("sensor", "ground_truth"),
        help="Localization mode for robot controller (default: sensor)",
    )
    parser.add_argument(
        "--gui",
        action="store_true",
        help="Launch Gazebo Fortress with interactive 3D GUI (WSL2 / WSLg compatible)",
    )
    parser.add_argument(
        "--no-hold-gui",
        action="store_true",
        help="Exit Gazebo GUI immediately when match finishes instead of waiting for window close",
    )
    parser.add_argument(
        "--real-time-factor",
        type=float,
        default=1.0,
        help="Gazebo physics real_time_factor (default: 1.0)",
    )
    parser.add_argument(
        "--timeout-sec",
        type=float,
        default=None,
        help="Wall-clock timeout in seconds (default: 1800s for --gui, 420s headless)",
    )
    parser.add_argument(
        "--cad-build-dir",
        type=Path,
        default=DEFAULT_CAD_BUILD_DIR,
        help="Directory containing exported CAD inertial_params.xacro and meshes/*.stl",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Optional output directory for full_match_report.json and full_match_report.md",
    )
    args = parser.parse_args(argv)

    params = FullMatchParams(
        dice_scenario=args.dice_scenario,
        localization_mode=args.localization,
    )
    report, ref_result = run_full_match(
        params,
        cad_build_dir=args.cad_build_dir,
        timeout_sec=args.timeout_sec,
        gui=args.gui,
        hold_gui=not args.no_hold_gui,
        real_time_factor=args.real_time_factor,
        output_dir=args.output_dir,
    )
    if not args.gui:
        print(render_full_match_report_markdown(report, ref_result), flush=True)
    return 0 if report.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
