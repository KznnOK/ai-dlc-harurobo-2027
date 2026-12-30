"""v2 Step 1: Realistic-Spec Nonstop Continuous-Curve Drive Controller & Gazebo GUI Runner.

Executes the Plan B full-match pure-drive route on the official 7.0 m x 7.0 m
SAKURA AVENUE field with all 3 upper mechanisms (dice, herbicide, sakura hands)
rigidly locked in `stowed` pose:
  1. Start Zone -> Dice Front (0.5 s simulated work stop)
  2. Dice Front -> Herbicide Pickup (0.5 s stop) -> Throwing Aim Point (0.5 s stop)
  3. Throwing Point -> South Opening -> Nonstop Slalom Northbound -> Sakura Zone (0.5 s stop)
  4. Sakura Zone -> Nonstop Slalom Southbound [Sakura 6-bottle transport G/jerk audit] ->
     Common Zones 1..6 (0.3 s stop each) -> North End Goal (complete zero-velocity stop)

Key guarantees:
- Strict ground-truth isolation: `CurveTracker` only receives `SensorFusionLocalization`
  (PR #40 single front 2D LiDAR + orthogonal 2 measuring wheels + IMU IEKF).
- Hard physical limits: v_max <= 2.5 m/s, a_max <= 3.5 m/s^2, omega_max <= 4.0 rad/s,
  continuous jerk limiting.
- Full `/clock` (`sim_time`) synchronization for deterministic behavior even at low RTF
  (15-30% on WSL2 Gazebo GUI `--gui`), with guaranteed zero-velocity stop on completion.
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
from typing import Any, Literal, Mapping, Sequence
import uuid
import xml.etree.ElementTree as ET

from sim.controllers.dice_rotator import (
    DICE_REST_Z_M,
    STANDARD_DICE_SCENARIOS,
    DiceRotatorParams,
    render_sponge_dice_sdf,
)
from sim.controllers.full_match import (
    DICE_MODEL_NAME,
    SAKURA_TARGET_BOTTLE_NAMES,
    WEED_BOTTLE_NAMES,
    build_sakura_pickup_placements,
)
from sim.controllers.herbicide_thrower import (
    CAD_URDF_XACRO,
    DEFAULT_CAD_BUILD_DIR,
    ROBOT_CMD_VEL_TOPIC,
    ROBOT_MODEL_NAME,
    bottle_tilt_deg,
    render_three_tier_bottle_sdf,
)
from sim.controllers.sakura_hand import (
    SAKURA_BODY_R_M,
    SAKURA_CAP_H_M,
    SAKURA_CAP_R_M,
    SAKURA_COM_Z_M,
    SAKURA_MASS_KG,
    SAKURA_NECK_H_M,
    SAKURA_NECK_R_M,
    SAKURA_RGBA,
    SAKURA_BODY_H_M,
    SakuraHandParams,
)
from sim.eval.objects_runner import ObjectPose, PoseVStreamParser
from sim.eval.world_runner import build_gazebo_env, find_fatal_log_errors
from sim.localization import (
    CircleObstacle2D,
    EkfLocalizerConfig,
    LidarScan2D,
    LocalizationMetrics,
    SensorFusionLocalization,
    SensorNoiseConfig,
    SensorSuiteSimulator,
    compute_localization_metrics,
)
from sim.navigation.curve_tracker import (
    DEFAULT_CRUISE_LIMITS,
    DEFAULT_SAKURA_TRANSPORT_LIMITS,
    HARD_MAX_ACCEL_MPS2,
    HARD_MAX_OMEGA_RPS,
    HARD_MAX_SPEED_MPS,
    ROBOT_UPPER_STOWED_HALF_X_M,
    ROBOT_UPPER_STOWED_HALF_Y_M,
    CurveTracker,
    CurveTrackerConfig,
    DriveLimits,
    FieldObstacleMap,
    PlanBRoutePlan,
    RouteLegPlan,
    TrackerCommand,
    build_plan_b_route,
    wrap_angle,
)
from sim.referee.models import (
    RefereeConfig,
    RobotState,
    WorldSnapshot,
)
from sim.referee.scorer import evaluate_run
from sim.worlds.field_map import (
    FIELD_SIZE_M,
    FLOOR_THICKNESS_M,
    RED_DICE_SQUARE,
    RED_HERBICIDE_ZONE,
    RED_SPAWN_XY,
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
    HERBICIDE_GRID_ROWS,
    OBJECT_SPECS,
    RED_WEED_BOTTLE_Y,
    RED_WEED_ZONE_CENTER_X,
    ObjectPlacement,
)

WORLD_NAME = "harurobo_v2_curve_drive"
DYNAMIC_POSE_TOPIC = f"/world/{WORLD_NAME}/dynamic_pose/info"
GRAVITY_MPS2 = 9.80665

# Prefixes of all upper-mechanism movable joints locked to `stowed` (fixed) in v2 Step 1
STOWED_MECHANISM_JOINT_PREFIXES: tuple[str, ...] = (
    "herbicide_",
    "dice_",
    "sakura_",
)


# =============================================================================
# Parameters & Telemetry Data Models
# =============================================================================
@dataclass(frozen=True)
class V2CurveDriveParams:
    """Configuration for v2 Step 1 realistic continuous-curve route verification."""

    cruise_limits: DriveLimits = DEFAULT_CRUISE_LIMITS
    sakura_limits: DriveLimits = DEFAULT_SAKURA_TRANSPORT_LIMITS
    tracker_config: CurveTrackerConfig = field(
        default_factory=lambda: CurveTrackerConfig(limits=DEFAULT_CRUISE_LIMITS)
    )
    ekf_config: EkfLocalizerConfig = field(default_factory=EkfLocalizerConfig)
    sensor_noise: SensorNoiseConfig = field(default_factory=SensorNoiseConfig)
    lidar_scan_period_s: float = 0.08  # 12.5 Hz single front 2D LiDAR
    physics_step_sec: float = 0.002
    startup_settle_s: float = 0.20
    # Acceptance thresholds (User requirements)
    max_total_time_s: float = 38.0
    max_pos_rmse_mm: float = 15.0
    max_yaw_rmse_deg: float = 1.5
    min_slalom_pass_speed_mps: float = 0.50
    min_wood_clearance_m: float = 0.015  # >= 15 mm positive clearance (0 contact)


@dataclass(frozen=True)
class TelemetrySample:
    """Single synchronized Gazebo simulation telemetry sample (used for post-hoc audit)."""

    sim_time: float
    leg_name: str
    stage: str
    is_stop_phase: bool
    gt_x: float
    gt_y: float
    gt_yaw: float
    est_x: float
    est_y: float
    est_yaw: float
    cmd_vx_w: float
    cmd_vy_w: float
    cmd_wz: float
    cmd_speed: float
    cmd_accel: float
    cross_track_err_m: float


@dataclass(frozen=True)
class LegMeasuredSummary:
    """Measured per-leg summary for quantitative reporting."""

    name: str
    stage: str
    distance_m: float
    planned_drive_s: float
    stop_after_s: float
    measured_duration_s: float
    theoretical_min_drive_s: float
    max_speed_mps: float
    min_pass_through_speed_mps: float | None
    max_lat_accel_mps2: float
    max_lat_accel_g: float
    max_total_accel_mps2: float
    max_total_accel_g: float
    max_angular_accel_rps2: float
    max_jerk_mps3: float
    min_wood_clearance_mm: float
    nearest_wood_name: str
    is_slalom: bool
    is_sakura_transport: bool


@dataclass(frozen=True)
class SakuraTransportMetrics:
    """Quantitative dynamics audit for the slalom southbound sakura-transport segment."""

    leg_name: str
    duration_s: float
    distance_m: float
    max_speed_mps: float
    min_pass_through_speed_mps: float
    max_lat_accel_mps2: float
    max_lat_accel_g: float
    max_total_accel_mps2: float
    max_total_accel_g: float
    max_angular_accel_rps2: float
    max_jerk_mps3: float
    min_wood_clearance_mm: float
    nearest_wood_name: str


@dataclass(frozen=True)
class V2CurveDriveReport:
    """Full quantitative evaluation report for v2 Step 1 continuous-curve drive."""

    passed: bool
    total_duration_s: float
    planned_duration_s: float
    theoretical_min_total_s: float
    delta_to_theoretical_s: float
    target_max_duration_s: float
    total_distance_m: float
    total_stop_s: float
    # Hard physical limits (commanded & measured)
    max_cmd_speed_mps: float
    max_cmd_accel_mps2: float
    max_cmd_omega_rps: float
    max_meas_speed_mps: float
    max_meas_accel_mps2: float
    max_meas_omega_rps: float
    # Slalom & sakura transport metrics
    slalom_min_pass_speed_mps: float
    sakura_transport: SakuraTransportMetrics
    # Safety & accuracy
    wood_contact_violations: int
    bottle_disturbance_violations: int
    referee_violation_count: int
    referee_violation_codes: tuple[str, ...]
    min_wood_clearance_mm: float
    final_speed_mps: float
    localization_metrics: dict[str, Any]
    leg_summaries: tuple[LegMeasuredSummary, ...]
    timed_out: bool
    fatal_errors: tuple[str, ...]
    failure_reasons: tuple[str, ...]


# =============================================================================
# Stowed-Mechanism CAD Robot SDF & Official Field World Generator
# =============================================================================
def lock_all_mechanisms_stowed_sdf(
    robot_sdf_xml: str,
    *,
    robot_pose_xyz: tuple[float, float, float] = (RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.002),
    robot_yaw_rad: float = 0.0,
) -> str:
    """Lock all 3 upper mechanisms (`herbicide_*`, `dice_*`, `sakura_*`) to `fixed` stowed pose.

    Keeps the CAD lower-tier chassis, inertia, collision meshes, and `VelocityControl`
    plugin untouched so v2 Step 1 evaluates pure holonomic chassis dynamics.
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

    for joint in model.findall("joint"):
        jname = joint.get("name", "")
        if any(jname.startswith(pref) for pref in STOWED_MECHANISM_JOINT_PREFIXES):
            joint.set("type", "fixed")

    return ET.tostring(model, encoding="unicode")


def build_v2_stowed_cad_robot_sdf(
    *,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    urdf_xacro_path: Path = CAD_URDF_XACRO,
    base_env: Mapping[str, str] | None = None,
) -> str:
    """Expand `harurobo_cad.urdf.xacro` -> URDF -> Ignition SDF and lock upper mechanisms stowed."""
    resolved_cad = Path(cad_build_dir).resolve()
    if not (resolved_cad / "inertial_params.xacro").is_file():
        raise FileNotFoundError(
            f"CAD build directory missing inertial_params.xacro: {resolved_cad}. "
            "Run `python3 -m cad.export --output-dir cad/build` first."
        )
    env = dict(os.environ if base_env is None else base_env)

    with tempfile.TemporaryDirectory(prefix="harurobo_v2_stowed_sdf_") as tmpdir:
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

    return lock_all_mechanisms_stowed_sdf(sdf_proc.stdout)


def build_herbicide_placements() -> tuple[ObjectPlacement, ...]:
    """Return 5 red herbicide bottles neatly placed inside RED_HERBICIDE_ZONE."""
    spec = OBJECT_SPECS["herbicide_bottle"]
    hz = RED_HERBICIDE_ZONE
    x = hz.x_min + 0.14
    y_margin = 0.16
    span = (hz.y_max - hz.y_min) - 2.0 * y_margin
    items: list[ObjectPlacement] = []
    for i in range(HERBICIDE_GRID_ROWS):
        y = hz.y_min + y_margin + (span * i / max(1, HERBICIDE_GRID_ROWS - 1))
        items.append(
            ObjectPlacement(
                name=f"red_herbicide_{i + 1:02d}",
                court="red",
                kind="herbicide_bottle",
                x=x,
                y=y,
                z=spec.spawn_z,
            )
        )
    return tuple(items)


def generate_v2_world_sdf(
    robot_model_sdf: str,
    params: V2CurveDriveParams,
    *,
    real_time_factor: float = 1.0,
) -> str:
    """Generate official 7.0 m x 7.0 m SAKURA AVENUE world SDF with all obstacles & wood frames."""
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

    # 1. Red Sponge Dice
    dx, dy = RED_DICE_SQUARE.center
    dice_rpy = STANDARD_DICE_SCENARIOS["face6_minus_y_plus90"]
    dice_xml = render_sponge_dice_sdf(
        DICE_MODEL_NAME,
        dx,
        dy,
        DICE_REST_Z_M + 0.001,
        dice_rpy[0],
        dice_rpy[1],
        dice_rpy[2],
        DiceRotatorParams(),
    )

    # 2. Six 3-tier Sakura Bottles in RED_SAKURA_ZONE
    sp = SakuraHandParams()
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

    # 3. Three Red Weed Bottles in Red Weed Zone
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

    # 4. Five Red Herbicide Bottles in RED_HERBICIDE_ZONE
    herbicide_models_xml = "\n".join(
        _render_object_model_xml(p) for p in build_herbicide_placements()
    )

    update_rate = (
        int(round(real_time_factor / params.physics_step_sec))
        if real_time_factor > 0.0
        else 0
    )

    return f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{WORLD_NAME}">
    <physics name="v2_curve_dart" type="dart">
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

{herbicide_models_xml}
  </world>
</sdf>
"""


# =============================================================================
# Route Execution Helper (Shared by Pure-Python & Gazebo Closed-Loop Runners)
# =============================================================================
def sample_route_command(
    elapsed_sim: float,
    est_pose: Any,
    plan: PlanBRoutePlan,
    tracker: CurveTracker,
    dt_sim: float,
) -> tuple[TrackerCommand, str, str, bool, bool]:
    """Compute `(cmd, leg_name, stage, is_stop_phase, done)` at `elapsed_sim`."""
    if elapsed_sim < plan.startup_settle_s:
        cmd = tracker.hold_pose_command(
            est_pose, RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.0, dt_sim
        )
        return (cmd, "startup_settle", "startup_settle", True, False)

    for leg in plan.legs:
        if elapsed_sim < leg.drive_end_s:
            t_leg = max(0.0, elapsed_sim - leg.drive_start_s)
            ref = leg.profile.sample_at_t(t_leg)
            cmd = tracker.compute_command(
                est_pose,
                leg.curve,
                ref,
                dt_sim,
                limits_override=leg.spec.limits,
            )
            return (cmd, leg.spec.name, leg.spec.stage, False, False)
        if elapsed_sim < leg.stop_end_s:
            end_sp = leg.profile.samples[-1]
            cmd = tracker.hold_pose_command(
                est_pose,
                end_sp.x,
                end_sp.y,
                end_sp.yaw,
                dt_sim,
                limits_override=leg.spec.limits,
            )
            return (cmd, leg.spec.name, leg.spec.stage, True, False)

    # Goal reached: hold final pose / zero velocity
    last_sp = plan.legs[-1].profile.samples[-1]
    cmd = tracker.hold_pose_command(
        est_pose, last_sp.x, last_sp.y, last_sp.yaw, dt_sim
    )
    return (cmd, plan.legs[-1].spec.name, plan.legs[-1].spec.stage, True, True)


# =============================================================================
# Quantitative Telemetry Evaluator (Kinematics, Clearances, Localization, Referee)
# =============================================================================
def _smooth_series(values: Sequence[float], half_win: int = 2) -> list[float]:
    """Zero-phase triangular moving average (~10 Hz low-pass at 50 Hz sampling)."""
    n = len(values)
    if n <= 2 or half_win <= 0:
        return list(values)
    out: list[float] = []
    for i in range(n):
        acc_w = 0.0
        acc_v = 0.0
        for j in range(max(0, i - half_win), min(n - 1, i + half_win) + 1):
            w = float(half_win + 1 - abs(j - i))
            acc_w += w
            acc_v += w * values[j]
        out.append(acc_v / acc_w)
    return out


def _differentiate(times: Sequence[float], values: Sequence[float]) -> list[float]:
    """Central-difference derivative with safe handling of irregular/duplicate timestamps."""
    n = len(values)
    if n < 2:
        return [0.0] * n
    out = [0.0] * n
    for i in range(1, n - 1):
        dt = times[i + 1] - times[i - 1]
        if dt > 1e-4:
            out[i] = (values[i + 1] - values[i - 1]) / dt
    dt0 = times[1] - times[0]
    if dt0 > 1e-4:
        out[0] = (values[1] - values[0]) / dt0
    dte = times[-1] - times[-2]
    if dte > 1e-4:
        out[-1] = (values[-1] - values[-2]) / dte
    return out


def _stowed_world_aabb(x: float, y: float, yaw: float) -> tuple[float, float, float, float]:
    """Conservative world XY AABB of stowed robot for Referee bounds verification."""
    c = abs(math.cos(yaw))
    s = abs(math.sin(yaw))
    hx = c * ROBOT_UPPER_STOWED_HALF_X_M + s * ROBOT_UPPER_STOWED_HALF_Y_M
    hy = s * ROBOT_UPPER_STOWED_HALF_X_M + c * ROBOT_UPPER_STOWED_HALF_Y_M
    return (x - hx, x + hx, y - hy, y + hy)


def evaluate_v2_curve_telemetry(
    samples: Sequence[TelemetrySample],
    plan: PlanBRoutePlan,
    params: V2CurveDriveParams,
    *,
    localization_metrics: LocalizationMetrics | None = None,
    bottle_disturbance_violations: int = 0,
    timed_out: bool = False,
    fatal_errors: Sequence[str] = (),
) -> V2CurveDriveReport:
    """Evaluate recorded telemetry against all v2 Step 1 hard constraints and metrics."""
    obs_map = FieldObstacleMap()
    failures: list[str] = []
    if timed_out:
        failures.append("Simulation timed out before route completion")
    if fatal_errors:
        failures.append(f"Fatal Gazebo log errors: {len(fatal_errors)}")

    loc_dict = (
        asdict(localization_metrics)
        if localization_metrics is not None
        else {
            "sample_count": 0,
            "pos_mean_mm": 0.0,
            "pos_rmse_mm": 0.0,
            "pos_max_mm": 0.0,
            "yaw_mean_deg": 0.0,
            "yaw_rmse_deg": 0.0,
            "yaw_max_deg": 0.0,
            "lidar_update_count": 0,
        }
    )

    if len(samples) < 5:
        failures.append("Insufficient telemetry samples recorded")
        empty_sakura = SakuraTransportMetrics(
            plan.sakura_transport_leg_name, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, ""
        )
        return V2CurveDriveReport(
            passed=False,
            total_duration_s=0.0,
            planned_duration_s=round(plan.total_duration_s, 3),
            theoretical_min_total_s=round(plan.theoretical_min_total_s, 3),
            delta_to_theoretical_s=0.0,
            target_max_duration_s=params.max_total_time_s,
            total_distance_m=round(plan.total_distance_m, 3),
            total_stop_s=round(plan.total_stop_s, 3),
            max_cmd_speed_mps=0.0,
            max_cmd_accel_mps2=0.0,
            max_cmd_omega_rps=0.0,
            max_meas_speed_mps=0.0,
            max_meas_accel_mps2=0.0,
            max_meas_omega_rps=0.0,
            slalom_min_pass_speed_mps=0.0,
            sakura_transport=empty_sakura,
            wood_contact_violations=0,
            bottle_disturbance_violations=bottle_disturbance_violations,
            referee_violation_count=0,
            referee_violation_codes=(),
            min_wood_clearance_mm=0.0,
            final_speed_mps=0.0,
            localization_metrics=loc_dict,
            leg_summaries=(),
            timed_out=timed_out,
            fatal_errors=tuple(fatal_errors),
            failure_reasons=tuple(failures),
        )

    # Deduplicate strictly monotonic timestamps for differentiation
    mono_samples: list[TelemetrySample] = [samples[0]]
    for s in samples[1:]:
        if s.sim_time > mono_samples[-1].sim_time + 1e-4:
            mono_samples.append(s)

    ts = [s.sim_time for s in mono_samples]
    xs = [s.gt_x for s in mono_samples]
    ys = [s.gt_y for s in mono_samples]
    # Unwrap yaw for smooth differentiation
    yaws = [mono_samples[0].gt_yaw]
    for s in mono_samples[1:]:
        yaws.append(yaws[-1] + wrap_angle(s.gt_yaw - yaws[-1]))

    # Smooth position -> velocity -> acceleration -> jerk (equivalent to ~10 Hz IMU low-pass)
    vx_raw = _differentiate(ts, xs)
    vy_raw = _differentiate(ts, ys)
    wz_raw = _differentiate(ts, yaws)
    vx_f = _smooth_series(vx_raw, half_win=2)
    vy_f = _smooth_series(vy_raw, half_win=2)
    wz_f = _smooth_series(wz_raw, half_win=2)

    ax_f = _smooth_series(_differentiate(ts, vx_f), half_win=2)
    ay_f = _smooth_series(_differentiate(ts, vy_f), half_win=2)
    alpha_f = _smooth_series(_differentiate(ts, wz_f), half_win=2)

    jx_f = _smooth_series(_differentiate(ts, ax_f), half_win=2)
    jy_f = _smooth_series(_differentiate(ts, ay_f), half_win=2)

    n = len(mono_samples)
    speeds = [math.hypot(vx_f[i], vy_f[i]) for i in range(n)]
    a_totals = [math.hypot(ax_f[i], ay_f[i]) for i in range(n)]
    a_lats = [
        abs((-vy_f[i] * ax_f[i] + vx_f[i] * ay_f[i]) / speeds[i]) if speeds[i] > 0.15 else 0.0
        for i in range(n)
    ]
    jerks = [math.hypot(jx_f[i], jy_f[i]) for i in range(n)]

    # Commanded & measured global maxima
    max_cmd_v = max(s.cmd_speed for s in mono_samples)
    max_cmd_a = max(s.cmd_accel for s in mono_samples)
    max_cmd_w = max(abs(s.cmd_wz) for s in mono_samples)
    max_meas_v = max(speeds)
    max_meas_a = max(a_totals)
    max_meas_w = max(abs(w) for w in wz_f)

    # Wood-frame clearances & Referee bounds check
    clearances: list[tuple[float, str]] = [
        obs_map.min_wood_clearance(s.gt_x, s.gt_y, s.gt_yaw) for s in mono_samples
    ]
    min_wood_clr_m = min(c[0] for c in clearances)
    wood_contact_violations = sum(1 for c, _ in clearances if c <= 0.0)

    # Referee snapshots (checks outer walls, opponent Blue court entry, size limits)
    ref_snapshots: list[WorldSnapshot] = []
    for i in range(0, n, max(1, n // 300)):
        s = mono_samples[i]
        mnx, mxx, mny, mxy = _stowed_world_aabb(s.gt_x, s.gt_y, s.gt_yaw)
        ref_snapshots.append(
            WorldSnapshot(
                time_s=s.sim_time,
                robot=RobotState(
                    x=s.gt_x,
                    y=s.gt_y,
                    z=0.0,
                    yaw=s.gt_yaw,
                    size_x=mxx - mnx,
                    size_y=mxy - mny,
                    size_z=0.65,
                    bbox_min_x=mnx,
                    bbox_max_x=mxx,
                    bbox_min_y=mny,
                    bbox_max_y=mxy,
                    bbox_min_z=0.0,
                    bbox_max_z=0.65,
                ),
                bottles=(),
                dice=(),
            )
        )
    ref_res = evaluate_run(ref_snapshots, RefereeConfig(team="red"))

    # Per-leg measured metrics
    leg_summaries: list[LegMeasuredSummary] = []
    slalom_min_pass_v = float("inf")
    sakura_metrics: SakuraTransportMetrics | None = None

    for leg in plan.legs:
        lname = leg.spec.name
        idxs = [i for i, s in enumerate(mono_samples) if s.leg_name == lname]
        drive_idxs = [i for i in idxs if not mono_samples[i].is_stop_phase]
        if not idxs:
            leg_summaries.append(
                LegMeasuredSummary(
                    name=lname,
                    stage=leg.spec.stage,
                    distance_m=round(leg.curve.total_length_m, 3),
                    planned_drive_s=round(leg.profile.duration_s, 3),
                    stop_after_s=round(leg.spec.stop_after_s, 3),
                    measured_duration_s=0.0,
                    theoretical_min_drive_s=round(leg.theoretical_min_drive_s, 3),
                    max_speed_mps=0.0,
                    min_pass_through_speed_mps=None,
                    max_lat_accel_mps2=0.0,
                    max_lat_accel_g=0.0,
                    max_total_accel_mps2=0.0,
                    max_total_accel_g=0.0,
                    max_angular_accel_rps2=0.0,
                    max_jerk_mps3=0.0,
                    min_wood_clearance_mm=0.0,
                    nearest_wood_name="",
                    is_slalom=leg.spec.is_slalom,
                    is_sakura_transport=leg.spec.is_sakura_transport,
                )
            )
            continue

        dur_s = ts[idxs[-1]] - ts[idxs[0]]
        leg_max_v = max(speeds[i] for i in idxs)
        leg_max_alat = max(a_lats[i] for i in idxs)
        leg_max_atot = max(a_totals[i] for i in idxs)
        leg_max_alpha = max(abs(alpha_f[i]) for i in idxs)
        leg_max_jerk = max(jerks[i] for i in idxs)
        min_clr_pair = min((clearances[i] for i in idxs), key=lambda p: p[0])

        # Measured minimum pass-through speed at interior s-fractions
        min_pass_v: float | None = None
        if leg.spec.pass_through_check_s_fracs and drive_idxs:
            t0_leg = ts[drive_idxs[0]]
            t1_leg = ts[drive_idxs[-1]]
            span_t = max(1e-6, t1_leg - t0_leg)
            pass_vs: list[float] = []
            for frac in leg.spec.pass_through_check_s_fracs:
                t_target = t0_leg + frac * span_t
                best_i = min(drive_idxs, key=lambda idx: abs(ts[idx] - t_target))
                pass_vs.append(speeds[best_i])
            min_pass_v = min(pass_vs)
            if leg.spec.is_slalom:
                slalom_min_pass_v = min(slalom_min_pass_v, min_pass_v)

        summary = LegMeasuredSummary(
            name=lname,
            stage=leg.spec.stage,
            distance_m=round(leg.curve.total_length_m, 3),
            planned_drive_s=round(leg.profile.duration_s, 3),
            stop_after_s=round(leg.spec.stop_after_s, 3),
            measured_duration_s=round(dur_s, 3),
            theoretical_min_drive_s=round(leg.theoretical_min_drive_s, 3),
            max_speed_mps=round(leg_max_v, 3),
            min_pass_through_speed_mps=(round(min_pass_v, 3) if min_pass_v is not None else None),
            max_lat_accel_mps2=round(leg_max_alat, 3),
            max_lat_accel_g=round(leg_max_alat / GRAVITY_MPS2, 3),
            max_total_accel_mps2=round(leg_max_atot, 3),
            max_total_accel_g=round(leg_max_atot / GRAVITY_MPS2, 3),
            max_angular_accel_rps2=round(leg_max_alpha, 3),
            max_jerk_mps3=round(leg_max_jerk, 3),
            min_wood_clearance_mm=round(min_clr_pair[0] * 1000.0, 1),
            nearest_wood_name=min_clr_pair[1],
            is_slalom=leg.spec.is_slalom,
            is_sakura_transport=leg.spec.is_sakura_transport,
        )
        leg_summaries.append(summary)

        if leg.spec.is_sakura_transport:
            sakura_metrics = SakuraTransportMetrics(
                leg_name=lname,
                duration_s=summary.measured_duration_s,
                distance_m=summary.distance_m,
                max_speed_mps=summary.max_speed_mps,
                min_pass_through_speed_mps=summary.min_pass_through_speed_mps or 0.0,
                max_lat_accel_mps2=summary.max_lat_accel_mps2,
                max_lat_accel_g=summary.max_lat_accel_g,
                max_total_accel_mps2=summary.max_total_accel_mps2,
                max_total_accel_g=summary.max_total_accel_g,
                max_angular_accel_rps2=summary.max_angular_accel_rps2,
                max_jerk_mps3=summary.max_jerk_mps3,
                min_wood_clearance_mm=summary.min_wood_clearance_mm,
                nearest_wood_name=summary.nearest_wood_name,
            )

    if sakura_metrics is None:
        sakura_metrics = SakuraTransportMetrics(
            plan.sakura_transport_leg_name, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, ""
        )

    total_dur = ts[-1] - ts[0]
    slalom_v_final = slalom_min_pass_v if math.isfinite(slalom_min_pass_v) else 0.0
    final_speed = speeds[-1]

    # === Hard Acceptance Assertions ===
    if max_cmd_v > HARD_MAX_SPEED_MPS + 1e-3:
        failures.append(f"Commanded speed {max_cmd_v:.3f} m/s > {HARD_MAX_SPEED_MPS} m/s")
    if max_cmd_a > HARD_MAX_ACCEL_MPS2 + 1e-2:
        failures.append(f"Commanded accel {max_cmd_a:.3f} m/s^2 > {HARD_MAX_ACCEL_MPS2} m/s^2")
    if max_cmd_w > HARD_MAX_OMEGA_RPS + 1e-3:
        failures.append(f"Commanded omega {max_cmd_w:.3f} rad/s > {HARD_MAX_OMEGA_RPS} rad/s")
    if max_meas_v > HARD_MAX_SPEED_MPS + 0.05:
        failures.append(f"Measured speed {max_meas_v:.3f} m/s > {HARD_MAX_SPEED_MPS} m/s")
    if max_meas_a > HARD_MAX_ACCEL_MPS2 + 0.15:
        failures.append(f"Measured accel {max_meas_a:.3f} m/s^2 > {HARD_MAX_ACCEL_MPS2} m/s^2")
    if max_meas_w > HARD_MAX_OMEGA_RPS + 0.05:
        failures.append(f"Measured omega {max_meas_w:.3f} rad/s > {HARD_MAX_OMEGA_RPS} rad/s")
    if wood_contact_violations > 0 or min_wood_clr_m < params.min_wood_clearance_m:
        failures.append(
            f"Wood frame clearance violated (contacts={wood_contact_violations}, "
            f"min_clearance={min_wood_clr_m * 1000.0:.1f} mm < {params.min_wood_clearance_m * 1000.0:.1f} mm)"
        )
    if bottle_disturbance_violations > 0:
        failures.append(f"Bottle/dice disturbance detected: {bottle_disturbance_violations} objects")
    if not ref_res.passed:
        failures.append(
            f"Referee boundary/court violations: {[c.value for c in ref_res.violation_codes]}"
        )
    if slalom_v_final < params.min_slalom_pass_speed_mps:
        failures.append(
            f"Slalom min pass-through speed {slalom_v_final:.2f} m/s < "
            f"{params.min_slalom_pass_speed_mps:.2f} m/s (stop-and-go detected)"
        )
    if total_dur > params.max_total_time_s:
        failures.append(
            f"Total route duration {total_dur:.2f} s > {params.max_total_time_s:.1f} s target"
        )
    if localization_metrics is not None and localization_metrics.sample_count > 0:
        if localization_metrics.pos_rmse_mm > params.max_pos_rmse_mm:
            failures.append(
                f"Position RMSE {localization_metrics.pos_rmse_mm:.2f} mm > {params.max_pos_rmse_mm:.1f} mm"
            )
        if localization_metrics.yaw_rmse_deg > params.max_yaw_rmse_deg:
            failures.append(
                f"Yaw RMSE {localization_metrics.yaw_rmse_deg:.3f} deg > {params.max_yaw_rmse_deg:.2f} deg"
            )

    return V2CurveDriveReport(
        passed=len(failures) == 0,
        total_duration_s=round(total_dur, 3),
        planned_duration_s=round(plan.total_duration_s, 3),
        theoretical_min_total_s=round(plan.theoretical_min_total_s, 3),
        delta_to_theoretical_s=round(total_dur - plan.theoretical_min_total_s, 3),
        target_max_duration_s=params.max_total_time_s,
        total_distance_m=round(plan.total_distance_m, 3),
        total_stop_s=round(plan.total_stop_s, 3),
        max_cmd_speed_mps=round(max_cmd_v, 3),
        max_cmd_accel_mps2=round(max_cmd_a, 3),
        max_cmd_omega_rps=round(max_cmd_w, 3),
        max_meas_speed_mps=round(max_meas_v, 3),
        max_meas_accel_mps2=round(max_meas_a, 3),
        max_meas_omega_rps=round(max_meas_w, 3),
        slalom_min_pass_speed_mps=round(slalom_v_final, 3),
        sakura_transport=sakura_metrics,
        wood_contact_violations=wood_contact_violations,
        bottle_disturbance_violations=bottle_disturbance_violations,
        referee_violation_count=len(ref_res.violations),
        referee_violation_codes=tuple(c.value for c in ref_res.violation_codes),
        min_wood_clearance_mm=round(min_wood_clr_m * 1000.0, 1),
        final_speed_mps=round(final_speed, 4),
        localization_metrics=loc_dict,
        leg_summaries=tuple(leg_summaries),
        timed_out=timed_out,
        fatal_errors=tuple(fatal_errors),
        failure_reasons=tuple(failures),
    )


def render_v2_curve_report_markdown(report: V2CurveDriveReport) -> str:
    """Render concise Markdown quantitative report for CI Job Summary and terminal output."""
    status = "PASS" if report.passed else "FAIL"
    lm = report.localization_metrics or {}
    st = report.sakura_transport

    lines = [
        "## v2 Step 1: Continuous-Curve Nonstop Drive Report (Plan B Full Route)",
        "",
        f"- **Result**: `{status}` | **Total Time**: **{report.total_duration_s:.2f} s** "
        f"(Target: ≤ `{report.target_max_duration_s:.1f} s` | Theoretical Min @ 2.5 m/s, 3.5 m/s²: "
        f"`{report.theoretical_min_total_s:.2f} s`, Δ = `+{report.delta_to_theoretical_s:.2f} s`)",
        f"- **Total Distance**: `{report.total_distance_m:.2f} m` | **Simulated Work Stops**: `{report.total_stop_s:.2f} s` | "
        f"**Slalom Min Pass-Through Speed**: `{report.slalom_min_pass_speed_mps:.2f} m/s`",
        f"- **Hard Physical Limits (Cmd / Meas)**: "
        f"v_max=`{report.max_cmd_speed_mps:.2f}` / `{report.max_meas_speed_mps:.2f} m/s` (≤ 2.5) | "
        f"a_max=`{report.max_cmd_accel_mps2:.2f}` / `{report.max_meas_accel_mps2:.2f} m/s²` (≤ 3.5) | "
        f"ω_max=`{report.max_cmd_omega_rps:.2f}` / `{report.max_meas_omega_rps:.2f} rad/s` (≤ 4.0)",
        f"- **Safety & Contacts**: Wood contacts=`{report.wood_contact_violations}`, "
        f"Bottle disturbances=`{report.bottle_disturbance_violations}`, "
        f"Referee violations=`{report.referee_violation_count}`, "
        f"Min wood clearance=`{report.min_wood_clearance_mm:.1f} mm`, "
        f"Final speed=`{report.final_speed_mps:.3f} m/s`",
        "",
        "### Sakura Transport Section Audit (Slalom Southbound — Step 2 Hardware Baseline)",
        "| Metric | Measured Value | Unit / Note |",
        "| --- | ---: | --- |",
        f"| Section | `{st.leg_name}` | Distance `{st.distance_m:.2f} m`, Duration `{st.duration_s:.2f} s` |",
        f"| Min Pass-Through Speed | `{st.min_pass_through_speed_mps:.2f}` | m/s (nonstop slalom) |",
        f"| Max Lateral Acceleration | `{st.max_lat_accel_mps2:.2f}` m/s² (`{st.max_lat_accel_g:.3f} G`) | Cornering lateral G |",
        f"| Max Combined Acceleration | `{st.max_total_accel_mps2:.2f}` m/s² (`{st.max_total_accel_g:.3f} G`) | √(a_tan² + a_lat²) |",
        f"| Max Angular Acceleration | `{st.max_angular_accel_rps2:.2f}` | rad/s² |",
        f"| Max Jerk | `{st.max_jerk_mps3:.2f}` | m/s³ |",
        f"| Min Wood-Frame Clearance | `{st.min_wood_clearance_mm:.1f}` | mm (nearest: `{st.nearest_wood_name}`) |",
    ]

    if lm.get("sample_count", 0) > 0:
        lines.extend(
            [
                "",
                "### Localization Accuracy (Single 2D LiDAR + 2 Measuring Wheels + IMU IEKF)",
                "| Metric | Mean | RMSE | Max | Target |",
                "| --- | ---: | ---: | ---: | ---: |",
                f"| Position Error (mm) | {lm.get('pos_mean_mm', 0.0):.2f} | {lm.get('pos_rmse_mm', 0.0):.2f} | {lm.get('pos_max_mm', 0.0):.2f} | ≤ 15.0 mm RMSE |",
                f"| Yaw Error (deg) | {lm.get('yaw_mean_deg', 0.0):.3f} | {lm.get('yaw_rmse_deg', 0.0):.3f} | {lm.get('yaw_max_deg', 0.0):.3f} | ≤ 1.50° RMSE |",
            ]
        )

    lines.extend(
        [
            "",
            "### Per-Leg Breakdown",
            "| Leg | Dist (m) | Time (s) | Stop (s) | Max v (m/s) | Min Pass v (m/s) | Max a_lat (G) | Min Clr (mm) |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
    )
    for lg in report.leg_summaries:
        pv = f"{lg.min_pass_through_speed_mps:.2f}" if lg.min_pass_through_speed_mps is not None else "-"
        lines.append(
            f"| `{lg.name}` | {lg.distance_m:.2f} | {lg.measured_duration_s:.2f} | "
            f"{lg.stop_after_s:.2f} | {lg.max_speed_mps:.2f} | {pv} | "
            f"{lg.max_lat_accel_g:.3f} | {lg.min_wood_clearance_mm:.1f} |"
        )

    if report.failure_reasons:
        lines.extend(["", "### Failure Reasons"])
        for reason in report.failure_reasons:
            lines.append(f"- {reason}")

    return "\n".join(lines) + "\n"


def write_v2_curve_reports(report: V2CurveDriveReport, output_dir: Path) -> tuple[Path, Path]:
    """Write `v2_step1_curve_drive_report.json` and `.md` into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / "v2_step1_curve_drive_report.json"
    md_path = output_dir / "v2_step1_curve_drive_report.md"
    json_path.write_text(
        json.dumps(asdict(report), indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    md_path.write_text(render_v2_curve_report_markdown(report), encoding="utf-8")
    return (json_path, md_path)


# =============================================================================
# Gazebo Fortress Runner (Headless CI & WSL2 `--gui`, `/clock` Synchronized)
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
    from geometry_msgs.msg import Twist

    zero = Twist()
    for _ in range(count):
        pub_vel.publish(zero)
        time.sleep(dt)


def run_v2_curve_drive(
    params: V2CurveDriveParams | None = None,
    *,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    timeout_sec: float | None = None,
    base_env: Mapping[str, str] | None = None,
    gui: bool = False,
    hold_gui: bool = True,
    real_time_factor: float = 1.0,
    output_dir: Path | None = None,
) -> V2CurveDriveReport:
    """Run v2 Step 1 nonstop continuous-curve Plan B route in Gazebo Fortress."""
    if shutil.which("ign") is None:
        raise RuntimeError("Gazebo Fortress (`ign`) is not installed in this environment")

    import rclpy
    from geometry_msgs.msg import Twist
    from rosgraph_msgs.msg import Clock

    cfg = params or V2CurveDriveParams()
    effective_timeout = (
        timeout_sec if timeout_sec is not None else (1800.0 if gui else 240.0)
    )
    plan = build_plan_b_route(
        cruise_limits=cfg.cruise_limits,
        sakura_limits=cfg.sakura_limits,
        startup_settle_s=cfg.startup_settle_s,
    )
    robot_sdf = build_v2_stowed_cad_robot_sdf(
        cad_build_dir=cad_build_dir,
        base_env=base_env,
    )
    world_sdf_text = generate_v2_world_sdf(
        robot_sdf, cfg, real_time_factor=real_time_factor
    )

    with tempfile.TemporaryDirectory(prefix="harurobo_v2_curve_") as tmpdir:
        world_path = Path(tmpdir) / f"{WORLD_NAME}.sdf"
        world_path.write_text(world_sdf_text, encoding="utf-8")

        env = build_gazebo_env(world_path, base_env=base_env)
        unique_id = uuid.uuid4().hex[:8]
        env["IGN_PARTITION"] = f"harurobo_v2_{unique_id}"
        domain_id = 30 + (int(unique_id[:4], 16) % 60)
        env["ROS_DOMAIN_ID"] = str(domain_id)
        os.environ["ROS_DOMAIN_ID"] = str(domain_id)

        # Strict ground-truth isolation: controller ONLY reads SensorFusionLocalization
        sensor_loc = SensorFusionLocalization(
            RED_SPAWN_XY[0], RED_SPAWN_XY[1], 0.0, config=cfg.ekf_config
        )
        sensor_sim = SensorSuiteSimulator(cfg.sensor_noise)
        tracker = CurveTracker(cfg.tracker_config)

        lock = threading.Lock()
        stop_event = threading.Event()
        sim_time_pose = 0.0
        sim_time_clock = 0.0
        latest_robot: ObjectPose | None = None
        latest_dice: ObjectPose | None = None
        latest_sakura: dict[str, ObjectPose] = {}
        latest_weeds: dict[str, ObjectPose] = {}
        initial_objects: dict[str, ObjectPose] = {}
        last_lidar_t = -1.0

        sakura_set = set(SAKURA_TARGET_BOTTLE_NAMES)
        weed_set = set(WEED_BOTTLE_NAMES)
        herbicide_set = {p.name for p in build_herbicide_placements()}
        tracked_objects = {DICE_MODEL_NAME, *sakura_set, *weed_set, *herbicide_set}

        bridge_cmd = [
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            f"{ROBOT_CMD_VEL_TOPIC}@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
        ]

        gz_cmd = ["ign", "gazebo", "-r", "-v", "2", str(world_path)]
        if not gui:
            gz_cmd.insert(2, "-s")

        telemetry: list[TelemetrySample] = []
        est_eval_poses: list[tuple[float, float, float]] = []
        gt_eval_poses: list[tuple[float, float, float]] = []
        timed_out = False

        with (
            tempfile.TemporaryFile(mode="w+", encoding="utf-8") as gz_log,
            tempfile.TemporaryFile(mode="w+", encoding="utf-8") as bridge_log,
        ):
            gz_proc = subprocess.Popen(
                gz_cmd, stdout=gz_log, stderr=subprocess.STDOUT, text=True, env=env
            )
            bridge_proc = subprocess.Popen(
                bridge_cmd, stdout=bridge_log, stderr=subprocess.STDOUT, text=True, env=env
            )
            pose_proc = subprocess.Popen(
                ["stdbuf", "-oL", "ign", "topic", "-e", "-t", DYNAMIC_POSE_TOPIC],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                env=env,
            )

            def _pose_reader() -> None:
                nonlocal sim_time_pose, latest_robot, latest_dice, last_lidar_t
                parser = PoseVStreamParser()
                assert pose_proc.stdout is not None
                for raw_line in pose_proc.stdout:
                    if stop_event.is_set():
                        break
                    frame = parser.feed_line(raw_line)
                    if frame is None:
                        continue
                    with lock:
                        if frame.sim_time > sim_time_pose:
                            sim_time_pose = frame.sim_time
                        for oname in tracked_objects:
                            if oname in frame.poses:
                                if oname not in initial_objects:
                                    initial_objects[oname] = frame.poses[oname]
                                if oname == DICE_MODEL_NAME:
                                    latest_dice = frame.poses[oname]
                                elif oname in sakura_set:
                                    latest_sakura[oname] = frame.poses[oname]
                                elif oname in weed_set:
                                    latest_weeds[oname] = frame.poses[oname]
                        if ROBOT_MODEL_NAME in frame.poses:
                            latest_robot = frame.poses[ROBOT_MODEL_NAME]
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
                                if latest_dice is not None:
                                    dyn_obs.append(CircleObstacle2D(latest_dice.x, latest_dice.y, 0.085))
                                for bp in latest_sakura.values():
                                    dyn_obs.append(CircleObstacle2D(bp.x, bp.y, SAKURA_BODY_R_M))
                                for wp in latest_weeds.values():
                                    dyn_obs.append(CircleObstacle2D(wp.x, wp.y, 0.041))
                                scans: tuple[LidarScan2D, ...] = sensor_sim.sample_lidar_scans(
                                    latest_robot.sim_time,
                                    latest_robot.x,
                                    latest_robot.y,
                                    latest_robot.yaw,
                                    dynamic_obstacles=dyn_obs,
                                )
                                sensor_loc.ingest_lidar_scans(scans)

            pose_thread = threading.Thread(target=_pose_reader, daemon=True)
            pose_thread.start()

            rclpy_inited = False
            ctrl_node = None
            pub_vel = None
            sim_t0: float | None = None
            wall_t0: float | None = None
            prev_sim_t: float | None = None
            last_logged_leg = ""
            final_objects: dict[str, ObjectPose] = {}

            try:
                if not rclpy.ok():
                    rclpy.init()
                    rclpy_inited = True
                ctrl_node = rclpy.create_node(f"v2_curve_ctrl_{unique_id}")
                pub_vel = ctrl_node.create_publisher(Twist, ROBOT_CMD_VEL_TOPIC, 10)

                def _on_clock(msg: Clock) -> None:
                    nonlocal sim_time_clock
                    t_c = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
                    with lock:
                        if t_c > sim_time_clock:
                            sim_time_clock = t_c

                ctrl_node.create_subscription(Clock, "/clock", _on_clock, 10)

                print(
                    f"[v2 Step 1] Waiting for Gazebo Fortress ({'GUI' if gui else 'headless'}) "
                    f"& /clock sync...",
                    flush=True,
                )

                deadline = time.monotonic() + effective_timeout
                while True:
                    if gz_proc.poll() is not None:
                        break
                    if time.monotonic() >= deadline:
                        timed_out = True
                        _publish_zero_velocity(pub_vel)
                        break

                    rclpy.spin_once(ctrl_node, timeout_sec=0.0)

                    # Controller ONLY receives estimated pose from SensorFusionLocalization
                    est_pose = sensor_loc.get_robot_pose()
                    with lock:
                        cur_sim_t = max(sim_time_pose, sim_time_clock)
                        cur_gt = latest_robot
                        if latest_dice is not None:
                            final_objects[DICE_MODEL_NAME] = latest_dice
                        final_objects.update(latest_sakura)
                        final_objects.update(latest_weeds)

                    ready = (
                        est_pose is not None
                        and cur_gt is not None
                        and pub_vel.get_subscription_count() > 0
                    )
                    if ready and sim_t0 is None:
                        sim_t0 = cur_sim_t
                        wall_t0 = time.monotonic()
                        prev_sim_t = cur_sim_t
                        print(
                            f"[v2 Step 1] Started at sim_t={sim_t0:.2f}s | "
                            f"Planned: {plan.total_duration_s:.2f}s ({plan.total_distance_m:.2f}m)",
                            flush=True,
                        )

                    if sim_t0 is not None and est_pose is not None and cur_gt is not None:
                        # Advance controller strictly on simulation time delta (`/clock` sync)
                        assert prev_sim_t is not None
                        dt_sim = cur_sim_t - prev_sim_t
                        if dt_sim < 0.005:
                            time.sleep(0.005)
                            continue
                        prev_sim_t = cur_sim_t
                        elapsed_sim = max(0.0, cur_sim_t - sim_t0)

                        cmd, leg_name, stage, is_stop, done = sample_route_command(
                            elapsed_sim, est_pose, plan, tracker, dt_sim
                        )

                        if leg_name != last_logged_leg:
                            last_logged_leg = leg_name
                            wall_el = max(1e-3, time.monotonic() - (wall_t0 or time.monotonic()))
                            rtf_est = elapsed_sim / wall_el
                            print(
                                f"  [sim {elapsed_sim:5.2f}s | RTF {rtf_est*100:4.0f}%] "
                                f"-> {leg_name} (v={cmd.speed_mps:.2f} m/s)",
                                flush=True,
                            )

                        tw = Twist()
                        if done:
                            tw.linear.x = 0.0
                            tw.linear.y = 0.0
                            tw.angular.z = 0.0
                        else:
                            tw.linear.x = cmd.vx_body_mps
                            tw.linear.y = cmd.vy_body_mps
                            tw.angular.z = cmd.wz_rps
                        pub_vel.publish(tw)

                        telemetry.append(
                            TelemetrySample(
                                sim_time=elapsed_sim,
                                leg_name=leg_name,
                                stage=stage,
                                is_stop_phase=is_stop,
                                gt_x=cur_gt.x,
                                gt_y=cur_gt.y,
                                gt_yaw=cur_gt.yaw,
                                est_x=est_pose.x,
                                est_y=est_pose.y,
                                est_yaw=est_pose.yaw,
                                cmd_vx_w=cmd.vx_world_mps,
                                cmd_vy_w=cmd.vy_world_mps,
                                cmd_wz=cmd.wz_rps,
                                cmd_speed=cmd.speed_mps,
                                cmd_accel=cmd.accel_mps2,
                                cross_track_err_m=cmd.cross_track_error_m,
                            )
                        )
                        est_eval_poses.append((est_pose.x, est_pose.y, est_pose.yaw))
                        gt_eval_poses.append((cur_gt.x, cur_gt.y, cur_gt.yaw))

                        if done:
                            _publish_zero_velocity(pub_vel)
                            print(
                                f"[v2 Step 1] Goal reached at sim_t={elapsed_sim:.2f}s — zero velocity stop.",
                                flush=True,
                            )
                            break

                    time.sleep(0.005)

                if gui and hold_gui and gz_proc.poll() is None:
                    print(
                        "\n[GUI] Route completed & robot stopped at zero velocity. "
                        "Close Gazebo window or press Ctrl+C to exit.",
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
                if pub_vel is not None:
                    try:
                        _publish_zero_velocity(pub_vel, count=5, dt=0.01)
                    except Exception:
                        pass
                if ctrl_node is not None:
                    ctrl_node.destroy_node()
                if rclpy_inited and rclpy.ok():
                    rclpy.shutdown()
                _terminate_process(pose_proc)
                _terminate_process(bridge_proc)
                _terminate_process(gz_proc)
                pose_thread.join(timeout=3.0)
                gz_log.seek(0)
                gazebo_output = gz_log.read()

    # Check if any field bottle/dice was disturbed (> 35 mm displacement or > 15 deg tilt)
    bottle_disturbances = 0
    for oname, init_p in initial_objects.items():
        fin_p = final_objects.get(oname)
        if fin_p is None:
            continue
        disp = math.hypot(fin_p.x - init_p.x, fin_p.y - init_p.y)
        tilt = bottle_tilt_deg(fin_p.roll, fin_p.pitch) if oname != DICE_MODEL_NAME else 0.0
        if disp > 0.035 or tilt > 15.0:
            bottle_disturbances += 1

    fatal_errors = tuple(find_fatal_log_errors(gazebo_output))
    loc_metrics = compute_localization_metrics(
        est_eval_poses, gt_eval_poses, lidar_update_count=sensor_loc.lidar_update_count
    )
    report = evaluate_v2_curve_telemetry(
        telemetry,
        plan,
        cfg,
        localization_metrics=loc_metrics,
        bottle_disturbance_violations=bottle_disturbances,
        timed_out=timed_out,
        fatal_errors=fatal_errors,
    )
    if output_dir is not None:
        write_v2_curve_reports(report, output_dir)
    return report


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Run v2 Step 1 nonstop continuous-curve Plan B full route in Gazebo Fortress "
            "(sensor-based IEKF only, all upper mechanisms locked stowed; supports --gui)."
        )
    )
    parser.add_argument(
        "--gui",
        action="store_true",
        help="Launch Gazebo Fortress with interactive 3D GUI (WSL2 / WSLg compatible)",
    )
    parser.add_argument(
        "--no-hold-gui",
        action="store_true",
        help="Exit Gazebo GUI immediately when route finishes",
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
        help="Wall-clock timeout in seconds (default: 1800s for --gui, 240s headless)",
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
        help="Optional output directory for v2_step1_curve_drive_report.{json,md}",
    )
    args = parser.parse_args(argv)

    report = run_v2_curve_drive(
        V2CurveDriveParams(),
        cad_build_dir=args.cad_build_dir,
        timeout_sec=args.timeout_sec,
        gui=args.gui,
        hold_gui=not args.no_hold_gui,
        real_time_factor=args.real_time_factor,
        output_dir=args.output_dir,
    )
    print("\n" + render_v2_curve_report_markdown(report), flush=True)
    return 0 if report.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
