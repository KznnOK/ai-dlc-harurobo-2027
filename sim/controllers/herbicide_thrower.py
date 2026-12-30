"""Gazebo Fortress physics verification controller & runner for the front herbicide swing-arm.

Verifies Mechanism 1 (+X front-center 2-axis overhand swing-arm + 29 mm neck-hook U-groove
L-cradle + symmetric clamp jaws) from `sim/robot/harurobo_cad.urdf.xacro` across 3 phases:

- Phase 1 (Pickup -> Windup):
    Approach an upright 3-tier 500 ml herbicide bottle (150 g), engage the 29 mm neck-hook
    U-groove, close clamp jaws, and lift/swing cleanly to the windup pose (+185 deg).
- Phase 2 (Release & Trajectory):
    Pre-open clamp jaws at windup, accelerate forward at target angular velocity, brake
    sharply at the release angle (+120 deg) for inertial tangent-forward release, clear the
    Common Zone wood frames (width 300 mm, rails 38 x 89 mm), and reach 1.0..1.5 m range.
- Phase 3 (Target Hit & Repeatability):
    Run N consecutive trials against an upright 3-tier 1000 ml weed bottle (150 g) placed
    across the Common Zone and output quantitative JSON + Markdown diagnostic reports.

This module uses only the Python standard library at import time (`rclpy` is imported
lazily inside the Gazebo trial runner) so unit tests run cleanly without ROS 2 / Gazebo.
"""

from __future__ import annotations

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
from sim.eval.objects_runner import ObjectPose, PoseVStreamParser
from sim.eval.world_runner import build_gazebo_env, find_fatal_log_errors
from sim.worlds.field_map import (
    COMMON_ZONE_INNER_WIDTH_M,
    WOOD_HEIGHT_M,
    WOOD_WIDTH_M,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
CAD_URDF_XACRO = REPO_ROOT / "sim" / "robot" / "harurobo_cad.urdf.xacro"
DEFAULT_CAD_BUILD_DIR = REPO_ROOT / "cad" / "build"
WORLD_NAME = "herbicide_test"
ROBOT_MODEL_NAME = "harurobo_cad"
HERBICIDE_BOTTLE_NAME = "herbicide_bottle_target"
WEED_BOTTLE_NAME = "weed_bottle_target"

SWING_JOINT_NAME = "herbicide_swing_joint"
CLAMP_LEFT_JOINT_NAME = "herbicide_clamp_left_joint"
CLAMP_RIGHT_JOINT_NAME = "herbicide_clamp_right_joint"

SWING_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{SWING_JOINT_NAME}/cmd_pos"
CLAMP_LEFT_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{CLAMP_LEFT_JOINT_NAME}/cmd_pos"
CLAMP_RIGHT_CMD_TOPIC = f"/model/{ROBOT_MODEL_NAME}/joint/{CLAMP_RIGHT_JOINT_NAME}/cmd_pos"
ROBOT_CMD_VEL_TOPIC = "/model/harurobo/cmd_vel"
JOINT_STATE_TOPIC = f"/world/{WORLD_NAME}/model/{ROBOT_MODEL_NAME}/joint_state"
DYNAMIC_POSE_TOPIC = f"/world/{WORLD_NAME}/dynamic_pose/info"

# =============================================================================
# 3-Tier Bottle Physical Specifications (500 ml Herbicide & 1000 ml Weed, 150 g)
# =============================================================================
# Herbicide bottle: Ø67x170 mm body + Ø28x25 mm neck + Ø34x20 mm cap = 215 mm, 150 g
HERBICIDE_BODY_R_M: float = cad_spec.HERBICIDE_BOTTLE_BODY_DIAMETER_MM * 1e-3 / 2.0  # 0.0335
HERBICIDE_BODY_H_M: float = cad_spec.HERBICIDE_BOTTLE_BODY_HEIGHT_MM * 1e-3  # 0.170
HERBICIDE_NECK_R_M: float = cad_spec.HERBICIDE_BOTTLE_NECK_DIAMETER_MM * 1e-3 / 2.0  # 0.014
HERBICIDE_NECK_H_M: float = cad_spec.HERBICIDE_BOTTLE_NECK_HEIGHT_MM * 1e-3  # 0.025
HERBICIDE_CAP_R_M: float = cad_spec.HERBICIDE_BOTTLE_CAP_DIAMETER_MM * 1e-3 / 2.0  # 0.017
HERBICIDE_CAP_H_M: float = cad_spec.HERBICIDE_BOTTLE_CAP_HEIGHT_MM * 1e-3  # 0.020
HERBICIDE_TOTAL_H_M: float = HERBICIDE_BODY_H_M + HERBICIDE_NECK_H_M + HERBICIDE_CAP_H_M  # 0.215
HERBICIDE_MASS_KG: float = cad_spec.HERBICIDE_BOTTLE_MASS_KG  # 0.150
HERBICIDE_COM_Z_M: float = 0.065  # Bottom-weighted by internal superballs (150 g)

# Weed bottle: 1000 ml carbonated PET bottle (Ø82x225 body + Ø28x25 neck + Ø34x20 cap = 270 mm, 150 g)
WEED_BODY_R_M: float = 0.082 / 2.0  # 0.041
WEED_BODY_H_M: float = 0.225
WEED_NECK_R_M: float = 0.028 / 2.0  # 0.014
WEED_NECK_H_M: float = 0.025
WEED_CAP_R_M: float = 0.034 / 2.0  # 0.017
WEED_CAP_H_M: float = 0.020
WEED_TOTAL_H_M: float = WEED_BODY_H_M + WEED_NECK_H_M + WEED_CAP_H_M  # 0.270
WEED_MASS_KG: float = 0.150
WEED_COM_Z_M: float = 0.080  # Bottom-weighted by internal superballs (150 g)


# =============================================================================
# Tunable Control & Physics Parameters (logged in every diagnostic report)
# =============================================================================
@dataclass(frozen=True)
class HerbicideThrowParams:
    """Tunable joint, PID, timing, and layout parameters for herbicide throw evaluation."""

    # Swing joint physical limits & dynamics
    swing_effort_nm: float = 25.0
    swing_velocity_limit_radps: float = 15.0
    swing_damping: float = 0.05
    swing_friction: float = 0.02

    # Swing joint PID gains (JointPositionController torque PID; crisp tracking & braking within 25 N*m)
    swing_p_gain: float = 260.0
    swing_i_gain: float = 0.0
    swing_d_gain: float = 5.0

    # Clamp jaw PID gains (low-inertia link I ~ 5e-5 kg*m^2 -> critical damping at p=2.0, d=0.02)
    clamp_effort_nm: float = 5.0
    clamp_p_gain: float = 2.0
    clamp_i_gain: float = 0.0
    clamp_d_gain: float = 0.02

    # Key elevation angles (deg: +X = 0, +Z = +90, -X = +180)
    pickup_angle_deg: float = cad_spec.HERBICIDE_PICKUP_ANGLE_DEG  # -58.0
    windup_angle_deg: float = 195.0  # Within 200 deg URDF limit (+15 mm above dice tower) for upward throw stroke
    release_angle_deg: float = 158.0  # U-groove exit (+36 deg upward) -> true upward parabola clearing wood frames
    # Negative squeeze command (within HERBICIDE_CLAMP_LOWER_ANGLE_DEG = -7.0 deg) for firm
    # compression grasp without oscillation on the low-inertia clamp jaw links.
    clamp_closed_deg: float = -4.0
    clamp_open_deg: float = cad_spec.HERBICIDE_CLAMP_OPEN_ANGLE_DEG  # 55.0

    # Motion timing & speed profiles (trimmed non-throw dwell to keep CI trial sim_time ~5.4s)
    settle_sec: float = 0.50
    approach_offset_x_m: float = 0.060  # Robot starts +60 mm ahead of pickup pose, backs into bottle neck
    approach_speed_mps: float = 0.110
    approach_settle_sec: float = 0.15
    clamp_close_sec: float = 0.25
    windup_omega_radps: float = 2.6  # Smooth carry (~0.18g) while trimming windup sim_time
    windup_hold_sec: float = 0.20
    preopen_hold_sec: float = 0.20  # Static +195 deg pre-open to full 55 deg (supported by z=54 mm lower rib)
    throw_clamp_open_delay_sec: float = 0.0  # Clamp already 55 deg open before forward acceleration starts
    throw_omega_radps: float = 15.0  # High-speed forward swing (at 15 rad/s joint limit) for reliable upward throw
    post_release_observe_sec: float = 1.25

    # Field obstacle (Common Zone rails) and weed target layout (robot at x = 0 after approach)
    common_zone_near_rail_x_m: float = 0.550  # Near wood rail x in [0.550, 0.588]
    common_zone_width_m: float = COMMON_ZONE_INNER_WIDTH_M  # 0.300 -> far rail x in [0.888, 0.926]
    weed_target_x_m: float = 1.200  # Across Common Zone in opponent court weed zone
    weed_target_y_m: float = 0.000

    # Bottle contact surface properties
    bottle_mu: float = 0.45
    bottle_restitution: float = 0.05

    # Physics step size (0.5 ms prevents tunneling through 8 mm U-groove during fast swing)
    physics_step_sec: float = 0.0005

    @property
    def common_zone_far_rail_max_x_m(self) -> float:
        return self.common_zone_near_rail_x_m + WOOD_WIDTH_M + self.common_zone_width_m + WOOD_WIDTH_M


# =============================================================================
# Kinematics & Inertial Math Helpers
# =============================================================================
def elevation_deg_to_joint_rad(elevation_deg: float) -> float:
    """Convert side-view elevation angle (deg) to `herbicide_swing_joint` position (rad).

    In `harurobo_cad.urdf.xacro`, `q_swing = 0` is stowed (+135 deg) and positive rotation
    about +Y sweeps +Z -> +X (decreasing elevation angle).
    """
    return math.radians(cad_spec.HERBICIDE_STOWED_ANGLE_DEG - elevation_deg)


def joint_rad_to_elevation_deg(q_swing_rad: float) -> float:
    """Convert `herbicide_swing_joint` position (rad) to side-view elevation angle (deg)."""
    return cad_spec.HERBICIDE_STOWED_ANGLE_DEG - math.degrees(q_swing_rad)


def herbicide_pickup_bottle_xy_local() -> tuple[float, float]:
    """Return upright floor bottle center (x, y) in meters in robot body frame at pickup pose."""
    theta_p = math.radians(cad_spec.HERBICIDE_PICKUP_ANGLE_DEG)
    x_m = (cad_spec.HERBICIDE_PIVOT_X_MM + cad_spec.HERBICIDE_ARM_RADIUS_MM * math.cos(theta_p)) * 1e-3
    y_m = cad_spec.HERBICIDE_PIVOT_Y_MM * 1e-3
    return (x_m, y_m)


def cradle_hold_center_robot_frame(elevation_deg: float) -> tuple[float, float, float]:
    """Return cradle hold-center (x, y, z) in meters in robot body frame for given elevation."""
    rad = math.radians(elevation_deg)
    x_m = (cad_spec.HERBICIDE_PIVOT_X_MM + cad_spec.HERBICIDE_ARM_RADIUS_MM * math.cos(rad)) * 1e-3
    y_m = cad_spec.HERBICIDE_PIVOT_Y_MM * 1e-3
    z_m = (cad_spec.HERBICIDE_PIVOT_Z_MM + cad_spec.HERBICIDE_ARM_RADIUS_MM * math.sin(rad)) * 1e-3
    return (x_m, y_m, z_m)


def compute_bottom_weighted_bottle_inertia(
    mass_kg: float,
    body_radius_m: float,
    total_height_m: float,
    com_z_m: float,
    bottom_ballast_fraction: float = 0.65,
) -> tuple[float, float, float]:
    """Compute physically valid (ixx, iyy, izz) about CoM for a superball-weighted PET bottle.

    Models the bottle as a thin-ish shell cylinder spanning [0, total_height_m] plus a
    bottom superball ballast cylinder spanning [0, 2 * z_ballast] chosen so the combined
    center of mass sits at `com_z_m`.
    """
    m_shell = mass_kg * (1.0 - bottom_ballast_fraction)
    m_ballast = mass_kg * bottom_ballast_fraction
    z_shell = 0.5 * total_height_m
    z_ballast = max(0.015, (mass_kg * com_z_m - m_shell * z_shell) / m_ballast)
    h_ballast = min(total_height_m * 0.5, 2.0 * z_ballast)
    r = body_radius_m

    # Cylinder inertia about own center + parallel axis shift to combined CoM
    ixx_shell = (m_shell / 12.0) * (3.0 * r * r + total_height_m * total_height_m) + m_shell * (
        z_shell - com_z_m
    ) ** 2
    izz_shell = 0.5 * m_shell * r * r

    ixx_ballast = (m_ballast / 12.0) * (3.0 * r * r + h_ballast * h_ballast) + m_ballast * (
        z_ballast - com_z_m
    ) ** 2
    izz_ballast = 0.5 * m_ballast * r * r

    ixx = ixx_shell + ixx_ballast
    izz = izz_shell + izz_ballast
    return (ixx, ixx, izz)


# =============================================================================
# 3-Tier Bottle SDF & Test World SDF Builders
# =============================================================================
def render_three_tier_bottle_sdf(
    name: str,
    x: float,
    y: float,
    z_bottom: float,
    *,
    body_radius_m: float,
    body_height_m: float,
    neck_radius_m: float,
    neck_height_m: float,
    cap_radius_m: float,
    cap_height_m: float,
    mass_kg: float,
    com_z_m: float,
    rgba: str,
    mu: float = 0.45,
    restitution: float = 0.05,
) -> str:
    """Render an SDF `<model>` for a 3-tier PET bottle (body + neck + cap) with origin at base.

    Using three separate cylinder collision primitives preserves the exact step from
    Ø28 mm neck to Ø34 mm cap so Gazebo DART physically reproduces neck-hook U-groove
    centrifugal retention and tangent-forward release.
    """
    total_h = body_height_m + neck_height_m + cap_height_m
    ixx, iyy, izz = compute_bottom_weighted_bottle_inertia(
        mass_kg=mass_kg,
        body_radius_m=body_radius_m,
        total_height_m=total_h,
        com_z_m=com_z_m,
    )
    z_body = body_height_m * 0.5
    z_neck = body_height_m + neck_height_m * 0.5
    z_cap = body_height_m + neck_height_m + cap_height_m * 0.5

    def _tier_blocks(tier: str, z_c: float, r: float, h: float, color: str) -> str:
        return f"""      <collision name="{tier}_collision">
        <pose>0 0 {z_c:.6f} 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>{r:.6f}</radius>
            <length>{h:.6f}</length>
          </cylinder>
        </geometry>
        <surface>
          <friction>
            <ode>
              <mu>{mu:.3f}</mu>
              <mu2>{mu:.3f}</mu2>
            </ode>
          </friction>
          <bounce>
            <restitution_coefficient>{restitution:.3f}</restitution_coefficient>
            <threshold>0.01</threshold>
          </bounce>
          <contact>
            <ode>
              <kp>100000.0</kp>
              <kd>50.0</kd>
            </ode>
          </contact>
        </surface>
      </collision>
      <visual name="{tier}_visual">
        <pose>0 0 {z_c:.6f} 0 0 0</pose>
        <geometry>
          <cylinder>
            <radius>{r:.6f}</radius>
            <length>{h:.6f}</length>
          </cylinder>
        </geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
          <specular>0.15 0.15 0.15 1</specular>
        </material>
      </visual>"""

    cap_rgba = "0.95 0.95 0.95 1"
    return f"""    <model name="{name}">
      <pose>{x:.6f} {y:.6f} {z_bottom:.6f} 0 0 0</pose>
      <link name="bottle_link">
        <inertial>
          <pose>0 0 {com_z_m:.6f} 0 0 0</pose>
          <mass>{mass_kg:.6f}</mass>
          <inertia>
            <ixx>{ixx:.8f}</ixx>
            <ixy>0</ixy>
            <ixz>0</ixz>
            <iyy>{iyy:.8f}</iyy>
            <iyz>0</iyz>
            <izz>{izz:.8f}</izz>
          </inertia>
        </inertial>
{_tier_blocks("body", z_body, body_radius_m, body_height_m, rgba)}
{_tier_blocks("neck", z_neck, neck_radius_m, neck_height_m, rgba)}
{_tier_blocks("cap", z_cap, cap_radius_m, cap_height_m, cap_rgba)}
      </link>
    </model>"""


def inject_herbicide_control_plugins(
    robot_sdf_xml: str,
    params: HerbicideThrowParams,
    *,
    robot_pose_xyz: tuple[float, float, float] = (0.0, 0.0, 0.002),
    initial_swing_elevation_deg: float | None = None,
    initial_clamp_open_deg: float | None = None,
    lock_sakura_joints: bool = True,
) -> str:
    """Modify an `ign sdf -p` converted `harurobo_cad` SDF `<model>` for herbicide throw tests.

    - Applies tunable `effort`, `velocity`, `damping`, `friction` to `herbicide_swing_joint`.
    - Optionally locks unused `sakura_*_joint` prismatic axes to `fixed` so they do not sag.
    - Injects `JointStatePublisher` and 3 `JointPositionController` plugins (swing + 2 clamps).
    """
    root = ET.fromstring(robot_sdf_xml)
    model = root.find("model") if root.tag == "sdf" else root
    if model is None or model.tag != "model":
        raise ValueError("Expected <sdf><model>...</model></sdf> or <model> root element")

    model.set("name", ROBOT_MODEL_NAME)

    # Set initial robot pose
    pose_el = model.find("pose")
    if pose_el is None:
        pose_el = ET.Element("pose")
        model.insert(0, pose_el)
    pose_el.text = f"{robot_pose_xyz[0]:.6f} {robot_pose_xyz[1]:.6f} {robot_pose_xyz[2]:.6f} 0 0 0"

    # Update joint parameters and optionally lock unused sakura/dice joints
    for joint in model.findall("joint"):
        jname = joint.get("name", "")
        if lock_sakura_joints and jname.startswith(("sakura_", "dice_")):
            joint.set("type", "fixed")
            continue
        if jname == SWING_JOINT_NAME:
            axis = joint.find("axis")
            if axis is not None:
                limit = axis.find("limit")
                if limit is None:
                    limit = ET.SubElement(axis, "limit")
                for tag, val in (
                    ("effort", params.swing_effort_nm),
                    ("velocity", params.swing_velocity_limit_radps),
                ):
                    el = limit.find(tag)
                    if el is None:
                        el = ET.SubElement(limit, tag)
                    el.text = f"{val:.6f}"
                dyn = axis.find("dynamics")
                if dyn is None:
                    dyn = ET.SubElement(axis, "dynamics")
                for tag, val in (
                    ("damping", params.swing_damping),
                    ("friction", params.swing_friction),
                ):
                    el = dyn.find(tag)
                    if el is None:
                        el = ET.SubElement(dyn, tag)
                    el.text = f"{val:.6f}"

    init_elev = (
        params.pickup_angle_deg
        if initial_swing_elevation_deg is None
        else initial_swing_elevation_deg
    )
    init_clamp_deg = (
        params.clamp_open_deg if initial_clamp_open_deg is None else initial_clamp_open_deg
    )
    init_swing_rad = elevation_deg_to_joint_rad(init_elev)
    init_clamp_rad = math.radians(init_clamp_deg)

    # JointStatePublisher for herbicide joints
    jsp = ET.SubElement(
        model,
        "plugin",
        {
            "filename": "ignition-gazebo-joint-state-publisher-system",
            "name": "ignition::gazebo::systems::JointStatePublisher",
        },
    )
    for jn in (SWING_JOINT_NAME, CLAMP_LEFT_JOINT_NAME, CLAMP_RIGHT_JOINT_NAME):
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
        ET.SubElement(pl, "i_max").text = "1.0"
        ET.SubElement(pl, "i_min").text = "-1.0"
        ET.SubElement(pl, "cmd_max").text = f"{effort:.6f}"
        ET.SubElement(pl, "cmd_min").text = f"{-effort:.6f}"
        ET.SubElement(pl, "initial_position").text = f"{init_pos:.6f}"

    _add_pos_controller(
        SWING_JOINT_NAME,
        SWING_CMD_TOPIC,
        params.swing_p_gain,
        params.swing_i_gain,
        params.swing_d_gain,
        params.swing_effort_nm,
        init_swing_rad,
    )
    _add_pos_controller(
        CLAMP_LEFT_JOINT_NAME,
        CLAMP_LEFT_CMD_TOPIC,
        params.clamp_p_gain,
        params.clamp_i_gain,
        params.clamp_d_gain,
        params.clamp_effort_nm,
        init_clamp_rad,
    )
    _add_pos_controller(
        CLAMP_RIGHT_JOINT_NAME,
        CLAMP_RIGHT_CMD_TOPIC,
        params.clamp_p_gain,
        params.clamp_i_gain,
        params.clamp_d_gain,
        params.clamp_effort_nm,
        init_clamp_rad,
    )

    return ET.tostring(model, encoding="unicode")


def build_cad_robot_sdf(
    params: HerbicideThrowParams,
    *,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    urdf_xacro_path: Path = CAD_URDF_XACRO,
    robot_pose_xyz: tuple[float, float, float] = (0.0, 0.0, 0.002),
    initial_swing_elevation_deg: float | None = None,
    initial_clamp_open_deg: float | None = None,
    base_env: Mapping[str, str] | None = None,
) -> str:
    """Expand `harurobo_cad.urdf.xacro` -> URDF -> Ignition SDF and inject herbicide plugins."""
    resolved_cad = Path(cad_build_dir).resolve()
    if not (resolved_cad / "inertial_params.xacro").is_file():
        raise FileNotFoundError(
            f"CAD build directory missing inertial_params.xacro: {resolved_cad}. "
            "Run `python3 -m cad.export --output-dir cad/build` first."
        )
    env = dict(os.environ if base_env is None else base_env)

    with tempfile.TemporaryDirectory(prefix="harurobo_cad_sdf_") as tmpdir:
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

    return inject_herbicide_control_plugins(
        sdf_proc.stdout,
        params,
        robot_pose_xyz=robot_pose_xyz,
        initial_swing_elevation_deg=initial_swing_elevation_deg,
        initial_clamp_open_deg=initial_clamp_open_deg,
    )


def generate_herbicide_test_world_sdf(
    robot_model_sdf: str,
    params: HerbicideThrowParams,
    *,
    include_weed_target: bool = True,
    bottle_xy: tuple[float, float] | None = None,
    real_time_factor: float = 1.0,
) -> str:
    """Generate a self-contained Gazebo Fortress world SDF for herbicide pickup/throw tests."""
    bx, by = herbicide_pickup_bottle_xy_local() if bottle_xy is None else bottle_xy
    near_rail_cx = params.common_zone_near_rail_x_m + WOOD_WIDTH_M * 0.5
    far_rail_cx = (
        params.common_zone_near_rail_x_m
        + WOOD_WIDTH_M
        + params.common_zone_width_m
        + WOOD_WIDTH_M * 0.5
    )
    rail_len_y = 1.600
    rail_cz = WOOD_HEIGHT_M * 0.5

    herbicide_bottle_sdf = render_three_tier_bottle_sdf(
        HERBICIDE_BOTTLE_NAME,
        bx,
        by,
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
        mu=params.bottle_mu,
        restitution=params.bottle_restitution,
    )

    weed_bottle_sdf = ""
    if include_weed_target:
        weed_bottle_sdf = render_three_tier_bottle_sdf(
            WEED_BOTTLE_NAME,
            params.weed_target_x_m,
            params.weed_target_y_m,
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
            mu=params.bottle_mu,
            restitution=params.bottle_restitution,
        )

    return f"""<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="{WORLD_NAME}">
    <physics name="herbicide_dart" type="dart">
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
          <pose>1.0 0 -0.025 0 0 0</pose>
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
          <pose>1.0 0 -0.025 0 0 0</pose>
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

    <!-- Common Zone wood rails (width 300 mm clear span, rails 38 mm x 89 mm) -->
    <model name="common_zone_rails">
      <static>true</static>
      <link name="rails_link">
        <collision name="near_rail_col">
          <pose>{near_rail_cx:.6f} 0 {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{WOOD_WIDTH_M:.6f} {rail_len_y:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
        </collision>
        <visual name="near_rail_vis">
          <pose>{near_rail_cx:.6f} 0 {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{WOOD_WIDTH_M:.6f} {rail_len_y:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
          <material>
            <ambient>0.62 0.43 0.25 1</ambient>
            <diffuse>0.62 0.43 0.25 1</diffuse>
          </material>
        </visual>
        <collision name="far_rail_col">
          <pose>{far_rail_cx:.6f} 0 {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{WOOD_WIDTH_M:.6f} {rail_len_y:.6f} {WOOD_HEIGHT_M:.6f}</size>
            </box>
          </geometry>
        </collision>
        <visual name="far_rail_vis">
          <pose>{far_rail_cx:.6f} 0 {rail_cz:.6f} 0 0 0</pose>
          <geometry>
            <box>
              <size>{WOOD_WIDTH_M:.6f} {rail_len_y:.6f} {WOOD_HEIGHT_M:.6f}</size>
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

{herbicide_bottle_sdf}

{weed_bottle_sdf}
  </world>
</sdf>
"""


# =============================================================================
# JointState Stream Parser (`ignition.msgs.Model` from JointStatePublisher)
# =============================================================================
@dataclass(frozen=True)
class JointStateSample:
    """Single timestamped snapshot of herbicide joint positions and velocities."""

    sim_time: float
    swing_pos_rad: float
    swing_vel_radps: float
    clamp_left_pos_rad: float
    clamp_right_pos_rad: float

    @property
    def elevation_deg(self) -> float:
        return joint_rad_to_elevation_deg(self.swing_pos_rad)


_JS_NUM_RE = re.compile(r"^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*([-+0-9.eE]+)\s*$")
_JS_STR_RE = re.compile(r'^\s*([a-zA-Z_][a-zA-Z0-9_]*)\s*:\s*"([^"]*)"\s*$')


def parse_joint_state_model_text(text: str) -> JointStateSample | None:
    """Parse protobuf DebugString output of `ignition.msgs.Model` from JointStatePublisher."""
    stack: list[str] = []
    sec = 0
    nsec = 0
    cur_joint: str | None = None
    joints: dict[str, tuple[float, float]] = {}
    cur_pos = 0.0
    cur_vel = 0.0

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
                cur_vel = 0.0
            continue
        if line == "}":
            if stack == ["joint"] and cur_joint is not None:
                joints[cur_joint] = (cur_pos, cur_vel)
                cur_joint = None
            if stack:
                stack.pop()
            continue

        sm = _JS_STR_RE.match(line)
        if sm:
            key, val = sm.group(1), sm.group(2)
            if stack == ["joint"] and key == "name":
                cur_joint = val
            continue

        nm = _JS_NUM_RE.match(line)
        if not nm:
            continue
        key, raw_val = nm.group(1), nm.group(2)
        if stack == ["header", "stamp"]:
            if key == "sec":
                sec = int(float(raw_val))
            elif key == "nsec":
                nsec = int(float(raw_val))
        elif stack == ["joint", "axis1"]:
            if key == "position":
                cur_pos = float(raw_val)
            elif key == "velocity":
                cur_vel = float(raw_val)

    if SWING_JOINT_NAME not in joints:
        return None
    swing_p, swing_v = joints[SWING_JOINT_NAME]
    cl_p = joints.get(CLAMP_LEFT_JOINT_NAME, (0.0, 0.0))[0]
    cr_p = joints.get(CLAMP_RIGHT_JOINT_NAME, (0.0, 0.0))[0]
    return JointStateSample(
        sim_time=sec + nsec * 1e-9,
        swing_pos_rad=swing_p,
        swing_vel_radps=swing_v,
        clamp_left_pos_rad=cl_p,
        clamp_right_pos_rad=cr_p,
    )


class JointStateStreamParser:
    """Incremental parser for continuous `ign topic -e` output of `ignition.msgs.Model`."""

    def __init__(self) -> None:
        self._lines: list[str] = []
        self._depth: int = 0
        self._has_joint: bool = False

    def feed_line(self, raw_line: str) -> JointStateSample | None:
        stripped = raw_line.strip()
        if not stripped:
            if self._depth == 0 and self._has_joint:
                return self._flush()
            return None

        if stripped == "header {" and self._depth == 0 and self._has_joint:
            sample = self._flush()
            self._lines.append(raw_line)
            self._depth = 1
            return sample

        self._lines.append(raw_line)
        if stripped.endswith("{"):
            if self._depth == 0 and stripped.startswith("joint"):
                self._has_joint = True
            self._depth += 1
        elif stripped == "}":
            self._depth = max(0, self._depth - 1)
        return None

    def flush(self) -> JointStateSample | None:
        if self._depth == 0 and self._has_joint:
            return self._flush()
        return None

    def _flush(self) -> JointStateSample | None:
        text = "\n".join(self._lines)
        self._lines.clear()
        self._has_joint = False
        if not text.strip():
            return None
        return parse_joint_state_model_text(text)


# =============================================================================
# Telemetry Analysis & Diagnostic Report Structures
# =============================================================================
@dataclass(frozen=True)
class ReleaseDiagnostics:
    """Kinematic state captured at the exact moment the herbicide bottle leaves the cradle."""

    detected: bool
    sim_time_s: float
    arm_elevation_deg: float
    arm_omega_radps: float
    bottle_vx_mps: float
    bottle_vy_mps: float
    bottle_vz_mps: float
    bottle_speed_mps: float
    launch_angle_deg: float
    bottle_pitch_rate_radps: float
    premature_centrifugal_slip: bool


@dataclass(frozen=True)
class HerbicideTrialReport:
    """Complete quantitative diagnostic report for a single pickup -> throw -> target trial."""

    trial_index: int
    phase1_pickup_engaged: bool
    phase1_windup_held: bool
    phase1_passed: bool
    phase2_preopen_held: bool
    phase2_no_centrifugal_slip: bool
    phase2_clean_release: bool
    phase2_cleared_wood_frames: bool
    phase2_range_in_target_band: bool
    phase2_lateral_within_tolerance: bool
    phase2_passed: bool
    phase3_weed_toppled: bool
    phase3_weed_max_tilt_deg: float
    phase3_weed_final_z_m: float
    release: ReleaseDiagnostics
    apex_z_m: float
    wood_clearance_z_m: float | None
    landing_x_m: float
    landing_y_m: float
    final_bottle_x_m: float
    final_bottle_y_m: float
    final_bottle_z_m: float
    windup_bottle_dist_m: float
    sim_time_reached_s: float
    timed_out: bool
    fatal_errors: tuple[str, ...]
    failure_reasons: tuple[str, ...]
    checkpoints: dict[str, dict[str, float]] = None  # type: ignore[assignment]


def bottle_tilt_deg(roll: float, pitch: float) -> float:
    """Compute upright tilt angle (deg) from roll and pitch (0 deg = strictly vertical)."""
    cos_tilt = max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))
    return math.degrees(math.acos(cos_tilt))


def _nearest_joint_sample(
    joint_samples: Sequence[JointStateSample],
    target_t: float,
) -> JointStateSample | None:
    if not joint_samples:
        return None
    return min(joint_samples, key=lambda s: abs(s.sim_time - target_t))


def _nearest_pose(poses: Sequence[ObjectPose], target_t: float) -> ObjectPose | None:
    if not poses:
        return None
    return min(poses, key=lambda p: abs(p.sim_time - target_t))


def _bottle_to_cradle_distance(
    bottle: ObjectPose,
    robot: ObjectPose,
    elevation_deg: float,
) -> float:
    """Compute 3D distance (m) between bottle neck-hold point and cradle hold center."""
    cx_r, cy_r, cz_r = cradle_hold_center_robot_frame(elevation_deg)
    cy = math.cos(robot.yaw)
    sy = math.sin(robot.yaw)
    cx_w = robot.x + cx_r * cy - cy_r * sy
    cy_w = robot.y + cx_r * sy + cy_r * cy
    cz_w = robot.z + cz_r

    # Approximate bottle hold-point (~0.18 m along bottle local +Z axis from bottle base)
    hold_h = cad_spec.HERBICIDE_BOTTLE_HOLD_Z_LOCAL_MM * 1e-3
    cr = math.cos(bottle.roll)
    sr = math.sin(bottle.roll)
    cp = math.cos(bottle.pitch)
    sp = math.sin(bottle.pitch)
    # Local +Z unit vector rotated by Rz(yaw) * Ry(pitch) * Rx(roll)
    cy_b = math.cos(bottle.yaw)
    sy_b = math.sin(bottle.yaw)
    ux = cy_b * sp * cr + sy_b * sr
    uy = sy_b * sp * cr - cy_b * sr
    uz = cp * cr

    bx_hold = bottle.x + hold_h * ux
    by_hold = bottle.y + hold_h * uy
    bz_hold = bottle.z + hold_h * uz
    return math.sqrt((bx_hold - cx_w) ** 2 + (by_hold - cy_w) ** 2 + (bz_hold - cz_w) ** 2)


def analyze_trial_telemetry(
    *,
    trial_index: int,
    params: HerbicideThrowParams,
    bottle_poses: Sequence[ObjectPose],
    robot_poses: Sequence[ObjectPose],
    weed_poses: Sequence[ObjectPose],
    joint_samples: Sequence[JointStateSample],
    t_pickup_check: float,
    t_windup_check: float,
    t_throw_start: float,
    sim_time_reached: float,
    timed_out: bool,
    fatal_errors: Sequence[str],
    run_throw: bool = True,
) -> HerbicideTrialReport:
    """Compute all Phase 1, Phase 2, and Phase 3 diagnostic metrics from raw telemetry."""
    failures: list[str] = []
    if timed_out:
        failures.append(f"Simulation timed out at sim_time={sim_time_reached:.3f}s")
    if fatal_errors:
        failures.append(f"Fatal Gazebo errors: {len(fatal_errors)}")

    if not bottle_poses or not robot_poses or not joint_samples:
        failures.append("Missing telemetry streams (bottle/robot/joint_state)")
        empty_rel = ReleaseDiagnostics(
            detected=False,
            sim_time_s=0.0,
            arm_elevation_deg=0.0,
            arm_omega_radps=0.0,
            bottle_vx_mps=0.0,
            bottle_vy_mps=0.0,
            bottle_vz_mps=0.0,
            bottle_speed_mps=0.0,
            launch_angle_deg=0.0,
            bottle_pitch_rate_radps=0.0,
            premature_centrifugal_slip=False,
        )
        return HerbicideTrialReport(
            trial_index=trial_index,
            phase1_pickup_engaged=False,
            phase1_windup_held=False,
            phase1_passed=False,
            phase2_preopen_held=False,
            phase2_no_centrifugal_slip=False,
            phase2_clean_release=False,
            phase2_cleared_wood_frames=False,
            phase2_range_in_target_band=False,
            phase2_lateral_within_tolerance=False,
            phase2_passed=False,
            phase3_weed_toppled=False,
            phase3_weed_max_tilt_deg=0.0,
            phase3_weed_final_z_m=0.0,
            release=empty_rel,
            apex_z_m=0.0,
            wood_clearance_z_m=None,
            landing_x_m=0.0,
            landing_y_m=0.0,
            final_bottle_x_m=0.0,
            final_bottle_y_m=0.0,
            final_bottle_z_m=0.0,
            windup_bottle_dist_m=999.0,
            sim_time_reached_s=sim_time_reached,
            timed_out=timed_out,
            fatal_errors=tuple(fatal_errors),
            failure_reasons=tuple(failures),
        )

    # --- Phase 1a: Pickup engagement check ---
    b_pick = _nearest_pose(bottle_poses, t_pickup_check)
    r_pick = _nearest_pose(robot_poses, t_pickup_check)
    j_pick = _nearest_joint_sample(joint_samples, t_pickup_check)
    assert b_pick is not None and r_pick is not None and j_pick is not None
    pick_tilt = bottle_tilt_deg(b_pick.roll, b_pick.pitch)
    pick_dist = _bottle_to_cradle_distance(b_pick, r_pick, j_pick.elevation_deg)
    phase1_pickup_engaged = pick_tilt <= 20.0 and pick_dist <= 0.080
    if not phase1_pickup_engaged:
        failures.append(
            f"Phase 1 pickup failed: tilt={pick_tilt:.1f}deg, cradle_dist={pick_dist*1000:.1f}mm"
        )

    # --- Phase 1b: Windup retention check ---
    b_wind = _nearest_pose(bottle_poses, t_windup_check)
    r_wind = _nearest_pose(robot_poses, t_windup_check)
    j_wind = _nearest_joint_sample(joint_samples, t_windup_check)
    assert b_wind is not None and r_wind is not None and j_wind is not None
    windup_dist = _bottle_to_cradle_distance(b_wind, r_wind, j_wind.elevation_deg)
    phase1_windup_held = (
        abs(j_wind.elevation_deg - params.windup_angle_deg) <= 15.0
        and windup_dist <= 0.095
        and b_wind.z >= 0.15
    )
    if not phase1_windup_held:
        failures.append(
            f"Phase 1 windup retention failed: elev={j_wind.elevation_deg:.1f}deg, "
            f"cradle_dist={windup_dist*1000:.1f}mm, z={b_wind.z:.3f}m"
        )
    phase1_passed = phase1_pickup_engaged and phase1_windup_held and not timed_out and not fatal_errors

    # --- Phase 2a: Pre-open retention check (just before throw acceleration starts) ---
    b_pre = _nearest_pose(bottle_poses, t_throw_start)
    r_pre = _nearest_pose(robot_poses, t_throw_start)
    j_pre = _nearest_joint_sample(joint_samples, t_throw_start)
    assert b_pre is not None and r_pre is not None and j_pre is not None
    preopen_dist = _bottle_to_cradle_distance(b_pre, r_pre, j_pre.elevation_deg)
    phase2_preopen_held = preopen_dist <= 0.100 and b_pre.z >= 0.15
    if run_throw and not phase2_preopen_held:
        failures.append(
            f"Phase 2 pre-open retention failed: cradle_dist={preopen_dist*1000:.1f}mm, z={b_pre.z:.3f}m"
        )

    # --- Phase 2b: Release detection & kinematics ---
    throw_bottle_poses = [p for p in bottle_poses if p.sim_time >= t_throw_start]
    release_idx: int | None = None
    release_dist_threshold_m = 0.075
    for idx, bp in enumerate(throw_bottle_poses):
        rp = _nearest_pose(robot_poses, bp.sim_time)
        jp = _nearest_joint_sample(joint_samples, bp.sim_time)
        if rp is None or jp is None:
            continue
        if _bottle_to_cradle_distance(bp, rp, jp.elevation_deg) > release_dist_threshold_m:
            release_idx = idx
            break

    if release_idx is not None and len(throw_bottle_poses) >= 2:
        i0 = max(0, release_idx - 1)
        i1 = min(len(throw_bottle_poses) - 1, release_idx + 1)
        if i1 == i0:
            i0 = max(0, i1 - 1)
        p0, p1 = throw_bottle_poses[i0], throw_bottle_poses[i1]
        dt = max(1e-4, p1.sim_time - p0.sim_time)
        vx = (p1.x - p0.x) / dt
        vy = (p1.y - p0.y) / dt
        vz = (p1.z - p0.z) / dt
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        launch_deg = math.degrees(math.atan2(vz, max(1e-6, vx)))
        pitch_rate = (p1.pitch - p0.pitch) / dt
        rel_bp = throw_bottle_poses[release_idx]
        rel_js = _nearest_joint_sample(joint_samples, rel_bp.sim_time)
        rel_elev = rel_js.elevation_deg if rel_js is not None else 0.0
        rel_omega = rel_js.swing_vel_radps if rel_js is not None else 0.0
        # Premature slip if bottle leaves cradle well before approaching release angle
        premature_slip = rel_elev > (params.release_angle_deg + 25.0)
        release = ReleaseDiagnostics(
            detected=True,
            sim_time_s=rel_bp.sim_time,
            arm_elevation_deg=rel_elev,
            arm_omega_radps=rel_omega,
            bottle_vx_mps=vx,
            bottle_vy_mps=vy,
            bottle_vz_mps=vz,
            bottle_speed_mps=speed,
            launch_angle_deg=launch_deg,
            bottle_pitch_rate_radps=pitch_rate,
            premature_centrifugal_slip=premature_slip,
        )
    else:
        release = ReleaseDiagnostics(
            detected=False,
            sim_time_s=0.0,
            arm_elevation_deg=0.0,
            arm_omega_radps=0.0,
            bottle_vx_mps=0.0,
            bottle_vy_mps=0.0,
            bottle_vz_mps=0.0,
            bottle_speed_mps=0.0,
            launch_angle_deg=0.0,
            bottle_pitch_rate_radps=0.0,
            premature_centrifugal_slip=False,
        )

    # --- Phase 2c: Flight trajectory, wood-frame clearance, and landing ---
    flight_poses = throw_bottle_poses[release_idx:] if release_idx is not None else throw_bottle_poses
    apex_z = max((p.z for p in flight_poses), default=0.0)

    # Minimum Z while passing over Common Zone rails [near_rail_min_x, far_rail_max_x]
    rail_x_min = params.common_zone_near_rail_x_m
    rail_x_max = params.common_zone_far_rail_max_x_m
    over_rails = [p.z for p in flight_poses if rail_x_min <= p.x <= rail_x_max]
    wood_clearance_z = min(over_rails) if over_rails else None

    # First landing point after reaching apex (z drops <= 0.12 m after x > 0.45 m)
    landing_pose = flight_poses[-1] if flight_poses else bottle_poses[-1]
    seen_flight_high = False
    for fp in flight_poses:
        if fp.z >= 0.25:
            seen_flight_high = True
        if seen_flight_high and fp.x >= 0.45 and fp.z <= 0.12:
            landing_pose = fp
            break

    final_b = bottle_poses[-1]
    phase2_no_centrifugal_slip = release.detected and not release.premature_centrifugal_slip
    phase2_clean_release = release.detected and release.bottle_vx_mps >= 1.2
    phase2_cleared_wood_frames = (
        wood_clearance_z is not None
        and wood_clearance_z > WOOD_HEIGHT_M
        and landing_pose.x > rail_x_max
    )
    phase2_range_in_target_band = 1.00 <= landing_pose.x <= 1.50
    phase2_lateral_within_tolerance = abs(landing_pose.y) <= 0.060

    if run_throw:
        if not release.detected:
            failures.append("Phase 2 release not detected (bottle remained snagged in cradle)")
        elif release.premature_centrifugal_slip:
            failures.append(
                f"Phase 2 premature centrifugal slip at elev={release.arm_elevation_deg:.1f}deg "
                f"(target release={params.release_angle_deg:.1f}deg)"
            )
        if not phase2_cleared_wood_frames:
            failures.append(
                f"Phase 2 failed wood clearance: wood_z={wood_clearance_z}, landing_x={landing_pose.x:.3f}m"
            )
        if not phase2_range_in_target_band:
            failures.append(
                f"Phase 2 landing range out of [1.0, 1.5]m: landing_x={landing_pose.x:.3f}m"
            )
        if not phase2_lateral_within_tolerance:
            failures.append(
                f"Phase 2 lateral deviation > 60mm: landing_y={landing_pose.y*1000:.1f}mm"
            )

    phase2_passed = (
        phase1_passed
        and phase2_preopen_held
        and phase2_no_centrifugal_slip
        and phase2_clean_release
        and phase2_cleared_wood_frames
        and phase2_range_in_target_band
        and phase2_lateral_within_tolerance
    )

    # --- Phase 3: Weed bottle topple check ---
    if weed_poses:
        max_weed_tilt = max(bottle_tilt_deg(w.roll, w.pitch) for w in weed_poses)
        final_weed = weed_poses[-1]
        final_weed_tilt = bottle_tilt_deg(final_weed.roll, final_weed.pitch)
        weed_toppled = max_weed_tilt >= 35.0 or final_weed_tilt >= 30.0
        weed_final_z = final_weed.z
    else:
        max_weed_tilt = 0.0
        weed_toppled = False
        weed_final_z = 0.0

    def _ckpt(t_query: float) -> dict[str, float]:
        bp = _nearest_pose(bottle_poses, t_query)
        rp = _nearest_pose(robot_poses, t_query)
        jp = _nearest_joint_sample(joint_samples, t_query)
        if bp is None or rp is None or jp is None:
            return {}
        return {
            "t_s": round(bp.sim_time, 3),
            "robot_x_m": round(rp.x, 4),
            "bottle_x_m": round(bp.x, 4),
            "bottle_z_m": round(bp.z, 4),
            "bottle_tilt_deg": round(bottle_tilt_deg(bp.roll, bp.pitch), 1),
            "elev_deg": round(jp.elevation_deg, 1),
            "clamp_deg": round(math.degrees(jp.clamp_left_pos_rad), 1),
        }

    t_lift_mid = 0.5 * (t_pickup_check + t_windup_check)
    checkpoints = {
        "before_approach": _ckpt(params.settle_sec * 0.9),
        "pickup": _ckpt(t_pickup_check),
        "lift_mid": _ckpt(t_lift_mid),
        "windup": _ckpt(t_windup_check),
        "preopen": _ckpt(t_throw_start),
    }

    return HerbicideTrialReport(
        trial_index=trial_index,
        phase1_pickup_engaged=phase1_pickup_engaged,
        phase1_windup_held=phase1_windup_held,
        phase1_passed=phase1_passed,
        phase2_preopen_held=phase2_preopen_held,
        phase2_no_centrifugal_slip=phase2_no_centrifugal_slip,
        phase2_clean_release=phase2_clean_release,
        phase2_cleared_wood_frames=phase2_cleared_wood_frames,
        phase2_range_in_target_band=phase2_range_in_target_band,
        phase2_lateral_within_tolerance=phase2_lateral_within_tolerance,
        phase2_passed=phase2_passed,
        phase3_weed_toppled=weed_toppled,
        phase3_weed_max_tilt_deg=max_weed_tilt,
        phase3_weed_final_z_m=weed_final_z,
        release=release,
        apex_z_m=apex_z,
        wood_clearance_z_m=wood_clearance_z,
        landing_x_m=landing_pose.x,
        landing_y_m=landing_pose.y,
        final_bottle_x_m=final_b.x,
        final_bottle_y_m=final_b.y,
        final_bottle_z_m=final_b.z,
        windup_bottle_dist_m=windup_dist,
        sim_time_reached_s=sim_time_reached,
        timed_out=timed_out,
        fatal_errors=tuple(fatal_errors),
        failure_reasons=tuple(failures),
        checkpoints=checkpoints,
    )


# =============================================================================
# Summary & Markdown/JSON Diagnostic Report Generation
# =============================================================================
def summarize_repeatability_trials(
    trials: Sequence[HerbicideTrialReport],
    params: HerbicideThrowParams,
) -> dict[str, Any]:
    """Aggregate multi-trial results into a JSON-serializable quantitative report."""
    n = len(trials)
    p1_ok = sum(1 for t in trials if t.phase1_passed)
    p2_ok = sum(1 for t in trials if t.phase2_passed)
    p3_ok = sum(1 for t in trials if t.phase3_weed_toppled)

    def _stats(vals: list[float]) -> dict[str, float]:
        if not vals:
            return {"mean": 0.0, "std": 0.0, "min": 0.0, "max": 0.0}
        return {
            "mean": round(statistics.mean(vals), 4),
            "std": round(statistics.stdev(vals), 4) if len(vals) > 1 else 0.0,
            "min": round(min(vals), 4),
            "max": round(max(vals), 4),
        }

    land_xs = [t.landing_x_m for t in trials if t.release.detected]
    land_ys_mm = [t.landing_y_m * 1000.0 for t in trials if t.release.detected]
    speeds = [t.release.bottle_speed_mps for t in trials if t.release.detected]
    angles = [t.release.launch_angle_deg for t in trials if t.release.detected]

    return {
        "trial_count": n,
        "phase1_pass_count": p1_ok,
        "phase2_pass_count": p2_ok,
        "phase3_topple_count": p3_ok,
        "phase3_topple_rate": round(p3_ok / n, 4) if n > 0 else 0.0,
        "landing_x_m": _stats(land_xs),
        "landing_y_mm": _stats(land_ys_mm),
        "release_speed_mps": _stats(speeds),
        "launch_angle_deg": _stats(angles),
        "params": asdict(params),
        "trials": [asdict(t) for t in trials],
    }


def render_herbicide_report_markdown(summary: Mapping[str, Any]) -> str:
    """Render a concise Markdown diagnostic report for CI Job Summary and artifacts."""
    n = int(summary["trial_count"])
    p1 = int(summary["phase1_pass_count"])
    p2 = int(summary["phase2_pass_count"])
    p3 = int(summary["phase3_topple_count"])
    params = summary["params"]

    lines = [
        "## Herbicide Swing-Arm (Plan A: 29 mm Neck-Hook U-Groove) Gazebo Physics Report",
        "",
        f"- **Trials**: {n} | **Phase 1 (Pickup→Windup)**: {p1}/{n} | "
        f"**Phase 2 (Release→Range)**: {p2}/{n} | **Phase 3 (Weed Topple)**: {p3}/{n}",
        f"- **Swing Joint**: effort={params['swing_effort_nm']} N·m, "
        f"vel_limit={params['swing_velocity_limit_radps']} rad/s, "
        f"damping={params['swing_damping']}, "
        f"PID=({params['swing_p_gain']}, {params['swing_i_gain']}, {params['swing_d_gain']})",
        f"- **Throw Profile**: windup={params['windup_angle_deg']}°, "
        f"release={params['release_angle_deg']}°, "
        f"throw_omega={params['throw_omega_radps']} rad/s, "
        f"weed_target_x={params['weed_target_x_m']} m",
        "",
        "### Per-Trial Diagnostics",
        "| Trial | P1 | P2 | Weed Toppled | Rel Elev | Rel ω | v_x / v_z | Launch° | Apex Z | Wood Z | Land X | Land Y | Notes |",
        "| :---: | :---: | :---: | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |",
    ]
    for t in summary["trials"]:
        rel = t["release"]
        wood_z = f"{t['wood_clearance_z_m']:.3f}m" if t["wood_clearance_z_m"] is not None else "N/A"
        notes = "; ".join(t["failure_reasons"]) if t["failure_reasons"] else "OK"
        lines.append(
            f"| #{t['trial_index']} "
            f"| {'PASS' if t['phase1_passed'] else 'FAIL'} "
            f"| {'PASS' if t['phase2_passed'] else 'FAIL'} "
            f"| {'YES' if t['phase3_weed_toppled'] else 'NO'} ({t['phase3_weed_max_tilt_deg']:.0f}°) "
            f"| {rel['arm_elevation_deg']:.1f}° "
            f"| {rel['arm_omega_radps']:.1f} rad/s "
            f"| {rel['bottle_vx_mps']:.2f} / {rel['bottle_vz_mps']:.2f} m/s "
            f"| {rel['launch_angle_deg']:.1f}° "
            f"| {t['apex_z_m']:.3f}m "
            f"| {wood_z} "
            f"| {t['landing_x_m']:.3f}m "
            f"| {t['landing_y_m']*1000.0:+.1f}mm "
            f"| {notes} |"
        )

    lx = summary["landing_x_m"]
    ly = summary["landing_y_mm"]
    sp = summary["release_speed_mps"]
    ang = summary["launch_angle_deg"]
    lines.extend(
        [
            "",
            "### Repeatability Statistics",
            "| Metric | Mean | Std | Min | Max |",
            "| --- | ---: | ---: | ---: | ---: |",
            f"| Landing X (m) | {lx['mean']:.3f} | {lx['std']:.3f} | {lx['min']:.3f} | {lx['max']:.3f} |",
            f"| Lateral Y (mm) | {ly['mean']:+.1f} | {ly['std']:.1f} | {ly['min']:+.1f} | {ly['max']:+.1f} |",
            f"| Release Speed (m/s) | {sp['mean']:.2f} | {sp['std']:.2f} | {sp['min']:.2f} | {sp['max']:.2f} |",
            f"| Launch Angle (deg) | {ang['mean']:.1f} | {ang['std']:.1f} | {ang['min']:.1f} | {ang['max']:.1f} |",
            "",
        ]
    )
    return "\n".join(lines)


def write_herbicide_diagnostic_reports(
    summary: Mapping[str, Any],
    output_dir: Path,
) -> tuple[Path, Path]:
    """Write JSON and Markdown diagnostic reports into `output_dir`."""
    output_dir.mkdir(parents=True, exist_ok=True)
    json_path = output_dir / "herbicide_throw_report.json"
    md_path = output_dir / "herbicide_throw_report.md"
    json_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    md_path.write_text(render_herbicide_report_markdown(summary) + "\n", encoding="utf-8")
    return (json_path, md_path)


# =============================================================================
# Headless Gazebo + ros_gz_bridge Trial Runner (ROS 2 Humble + Ignition Gazebo 6)
# =============================================================================
def _terminate_process(proc: subprocess.Popen[str]) -> None:
    if proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5.0)


def _compute_command_profile(
    sim_t: float,
    params: HerbicideThrowParams,
    *,
    run_throw: bool,
) -> tuple[float, float, float, bool]:
    """Compute (swing_cmd_rad, clamp_cmd_rad, cmd_vel_x_mps, done) at simulation time `sim_t`.

    Pure deterministic state machine used by the 100 Hz ROS 2 control loop.
    """
    q_pickup = elevation_deg_to_joint_rad(params.pickup_angle_deg)
    q_windup = elevation_deg_to_joint_rad(params.windup_angle_deg)
    q_release = elevation_deg_to_joint_rad(params.release_angle_deg)
    c_open = math.radians(params.clamp_open_deg)
    c_closed = math.radians(params.clamp_closed_deg)

    t0 = params.settle_sec
    approach_dur = max(1.2, params.approach_offset_x_m / max(1e-3, params.approach_speed_mps) * 2.0)
    t1 = t0 + approach_dur
    t2 = t1 + params.approach_settle_sec
    t3 = t2 + params.clamp_close_sec
    windup_dur = abs(q_windup - q_pickup) / max(1e-3, params.windup_omega_radps)
    t4 = t3 + windup_dur
    t5 = t4 + params.windup_hold_sec
    t6 = t5 + params.preopen_hold_sec
    throw_dur = abs(q_release - q_windup) / max(1e-3, params.throw_omega_radps)
    t7 = t6 + throw_dur
    t_end = t7 + params.post_release_observe_sec if run_throw else t5

    if sim_t < t0:
        return (q_pickup, c_open, 0.0, False)
    if sim_t < t1:
        return (q_pickup, c_open, -params.approach_speed_mps, False)
    if sim_t < t2:
        return (q_pickup, c_open, 0.0, False)
    if sim_t < t3:
        frac = (sim_t - t2) / max(1e-4, params.clamp_close_sec)
        c_cmd = c_open + (c_closed - c_open) * min(1.0, max(0.0, frac))
        return (q_pickup, c_cmd, 0.0, False)
    if sim_t < t4:
        frac = (sim_t - t3) / max(1e-4, windup_dur)
        q_cmd = q_pickup + (q_windup - q_pickup) * min(1.0, max(0.0, frac))
        return (q_cmd, c_closed, 0.0, False)
    if sim_t < t5:
        return (q_windup, c_closed, 0.0, False)
    if not run_throw:
        return (q_windup, c_closed, 0.0, True)
    if sim_t < t6:
        # Pre-open clamp jaws while bottle rests in L-cradle under gravity at windup
        return (q_windup, c_open, 0.0, False)
    if sim_t < t7:
        frac = (sim_t - t6) / max(1e-4, throw_dur)
        q_cmd = q_windup + (q_release - q_windup) * min(1.0, max(0.0, frac))
        c_cmd = c_closed if (sim_t - t6) < params.throw_clamp_open_delay_sec else c_open
        return (q_cmd, c_cmd, 0.0, False)
    # Sharp brake hold at release angle while observing flight and impact
    return (q_release, c_open, 0.0, sim_t >= t_end)


def compute_phase_timestamps(params: HerbicideThrowParams) -> tuple[float, float, float]:
    """Return key evaluation timestamps (t_pickup_check, t_windup_check, t_throw_start)."""
    q_pickup = elevation_deg_to_joint_rad(params.pickup_angle_deg)
    q_windup = elevation_deg_to_joint_rad(params.windup_angle_deg)
    approach_dur = max(1.2, params.approach_offset_x_m / max(1e-3, params.approach_speed_mps) * 2.0)
    t_pickup_check = params.settle_sec + approach_dur + params.approach_settle_sec + params.clamp_close_sec
    windup_dur = abs(q_windup - q_pickup) / max(1e-3, params.windup_omega_radps)
    t_windup_check = t_pickup_check + windup_dur + params.windup_hold_sec * 0.85
    t_throw_start = t_pickup_check + windup_dur + params.windup_hold_sec + params.preopen_hold_sec
    return (t_pickup_check, t_windup_check, t_throw_start)


@dataclass(frozen=True)
class HerbicideArmCommand:
    """Instantaneous joint position setpoints (rad) for the 3-joint herbicide thrower."""

    swing_rad: float = 0.0
    clamp_rad: float = 0.0


def herbicide_stowed_command() -> HerbicideArmCommand:
    """Safe stowed pose (+155 deg elevation, clamps closed 0 deg) used outside herbicide phases."""
    return HerbicideArmCommand(
        swing_rad=elevation_deg_to_joint_rad(cad_spec.HERBICIDE_STOWED_ANGLE_DEG),
        clamp_rad=math.radians(cad_spec.HERBICIDE_CLAMP_CLOSED_ANGLE_DEG),
    )


def herbicide_windup_carry_command(params: HerbicideThrowParams) -> HerbicideArmCommand:
    """Secure windup carry pose (+195 deg elevation, clamps closed -4 deg) during transport."""
    return HerbicideArmCommand(
        swing_rad=elevation_deg_to_joint_rad(params.windup_angle_deg),
        clamp_rad=math.radians(params.clamp_closed_deg),
    )


def herbicide_pickup_windup_duration(params: HerbicideThrowParams) -> float:
    """Duration (s) from engaged neck-hook -> settle -> clamp close (-4 deg) -> windup (+195 deg)."""
    q_pickup = elevation_deg_to_joint_rad(params.pickup_angle_deg)
    q_windup = elevation_deg_to_joint_rad(params.windup_angle_deg)
    windup_dur = abs(q_windup - q_pickup) / max(1e-3, params.windup_omega_radps)
    return (
        params.approach_settle_sec
        + params.clamp_close_sec
        + windup_dur
        + params.windup_hold_sec
    )


def sample_herbicide_pickup_windup(
    local_t: float,
    params: HerbicideThrowParams,
) -> HerbicideArmCommand:
    """Sample (swing_rad, clamp_rad) for post-approach clamp close (-4 deg) & windup (+195 deg)."""
    q_pickup = elevation_deg_to_joint_rad(params.pickup_angle_deg)
    q_windup = elevation_deg_to_joint_rad(params.windup_angle_deg)
    c_open = math.radians(params.clamp_open_deg)
    c_closed = math.radians(params.clamp_closed_deg)

    t1 = params.approach_settle_sec
    t2 = t1 + params.clamp_close_sec
    windup_dur = abs(q_windup - q_pickup) / max(1e-3, params.windup_omega_radps)
    t3 = t2 + windup_dur

    if local_t < t1:
        return HerbicideArmCommand(swing_rad=q_pickup, clamp_rad=c_open)
    if local_t < t2:
        frac = min(1.0, max(0.0, (local_t - t1) / max(1e-4, params.clamp_close_sec)))
        return HerbicideArmCommand(
            swing_rad=q_pickup,
            clamp_rad=c_open + (c_closed - c_open) * frac,
        )
    if local_t < t3:
        frac = min(1.0, max(0.0, (local_t - t2) / max(1e-4, windup_dur)))
        return HerbicideArmCommand(
            swing_rad=q_pickup + (q_windup - q_pickup) * frac,
            clamp_rad=c_closed,
        )
    return HerbicideArmCommand(swing_rad=q_windup, clamp_rad=c_closed)


def herbicide_throw_duration(params: HerbicideThrowParams) -> float:
    """Duration (s) for static 55 deg pre-open -> 148 deg sharp-brake throw -> flight observation."""
    q_windup = elevation_deg_to_joint_rad(params.windup_angle_deg)
    q_release = elevation_deg_to_joint_rad(params.release_angle_deg)
    throw_dur = abs(q_release - q_windup) / max(1e-3, params.throw_omega_radps)
    return params.preopen_hold_sec + throw_dur + params.post_release_observe_sec


def sample_herbicide_throw(
    local_t: float,
    params: HerbicideThrowParams,
) -> HerbicideArmCommand:
    """Sample (swing_rad, clamp_rad) for static pre-open (55 deg) & sharp-brake release (148 deg)."""
    q_windup = elevation_deg_to_joint_rad(params.windup_angle_deg)
    q_release = elevation_deg_to_joint_rad(params.release_angle_deg)
    c_open = math.radians(params.clamp_open_deg)
    c_closed = math.radians(params.clamp_closed_deg)

    t1 = params.preopen_hold_sec
    throw_dur = abs(q_release - q_windup) / max(1e-3, params.throw_omega_radps)
    t2 = t1 + throw_dur

    if local_t < t1:
        return HerbicideArmCommand(swing_rad=q_windup, clamp_rad=c_open)
    if local_t < t2:
        frac = min(1.0, max(0.0, (local_t - t1) / max(1e-4, throw_dur)))
        c_cmd = c_closed if (local_t - t1) < params.throw_clamp_open_delay_sec else c_open
        return HerbicideArmCommand(
            swing_rad=q_windup + (q_release - q_windup) * frac,
            clamp_rad=c_cmd,
        )
    return HerbicideArmCommand(swing_rad=q_release, clamp_rad=c_open)


def run_herbicide_throw_trial(
    params: HerbicideThrowParams,
    *,
    trial_index: int = 1,
    run_throw: bool = True,
    include_weed_target: bool = True,
    cad_build_dir: Path = DEFAULT_CAD_BUILD_DIR,
    timeout_sec: float = 45.0,
    base_env: Mapping[str, str] | None = None,
    gui: bool = False,
    real_time_factor: float = 1.0,
    replay_html_path: Path | None = None,
) -> HerbicideTrialReport:
    """Execute one Gazebo Fortress trial (headless by default, or GUI with `gui=True`)."""
    if shutil.which("ign") is None:
        raise RuntimeError("Gazebo Fortress (`ign`) is not installed in this environment")

    # Lazy ROS 2 imports (available inside Docker CI image, not required in Antigravity)
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64

    robot_sdf = build_cad_robot_sdf(
        params,
        cad_build_dir=cad_build_dir,
        robot_pose_xyz=(params.approach_offset_x_m, 0.0, 0.002),
        initial_swing_elevation_deg=params.pickup_angle_deg,
        initial_clamp_open_deg=params.clamp_open_deg,
        base_env=base_env,
    )
    world_sdf_text = generate_herbicide_test_world_sdf(
        robot_sdf,
        params,
        include_weed_target=include_weed_target,
        real_time_factor=real_time_factor,
    )

    t_pickup_check, t_windup_check, t_throw_start = compute_phase_timestamps(params)

    with tempfile.TemporaryDirectory(prefix="harurobo_herb_trial_") as tmpdir:
        world_path = Path(tmpdir) / "herbicide_test.sdf"
        world_path.write_text(world_sdf_text, encoding="utf-8")

        env = build_gazebo_env(world_path, base_env=base_env)
        unique_id = uuid.uuid4().hex[:8]
        env["IGN_PARTITION"] = f"harurobo_herb_{unique_id}"
        domain_id = 30 + (int(unique_id[:4], 16) % 60)
        env["ROS_DOMAIN_ID"] = str(domain_id)
        os.environ["ROS_DOMAIN_ID"] = str(domain_id)

        bottle_poses: list[ObjectPose] = []
        robot_poses: list[ObjectPose] = []
        weed_poses: list[ObjectPose] = []
        joint_samples: list[JointStateSample] = []
        sim_time_reached = 0.0
        lock = threading.Lock()
        stop_event = threading.Event()

        bridge_cmd = [
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            f"{SWING_CMD_TOPIC}@std_msgs/msg/Float64]ignition.msgs.Double",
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
                        if HERBICIDE_BOTTLE_NAME in frame.poses:
                            bottle_poses.append(frame.poses[HERBICIDE_BOTTLE_NAME])
                        if ROBOT_MODEL_NAME in frame.poses:
                            robot_poses.append(frame.poses[ROBOT_MODEL_NAME])
                        if WEED_BOTTLE_NAME in frame.poses:
                            weed_poses.append(frame.poses[WEED_BOTTLE_NAME])

            def _js_reader() -> None:
                nonlocal sim_time_reached
                parser = JointStateStreamParser()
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
            try:
                if not rclpy.ok():
                    rclpy.init()
                    rclpy_inited = True
                node = rclpy.create_node(f"herbicide_throw_ctrl_{unique_id}")
                pub_swing = node.create_publisher(Float64, SWING_CMD_TOPIC, 10)
                pub_cl = node.create_publisher(Float64, CLAMP_LEFT_CMD_TOPIC, 10)
                pub_cr = node.create_publisher(Float64, CLAMP_RIGHT_CMD_TOPIC, 10)
                pub_vel = node.create_publisher(Twist, ROBOT_CMD_VEL_TOPIC, 10)

                deadline = time.monotonic() + timeout_sec
                sim_t0: float | None = None
                while True:
                    if gz_proc.poll() is not None:
                        break
                    if time.monotonic() >= deadline:
                        timed_out = True
                        break
                    with lock:
                        cur_sim_t = sim_time_reached
                        has_telemetry = len(bottle_poses) > 0 and len(joint_samples) > 0 and len(robot_poses) > 0
                        cur_robot_x = robot_poses[-1].x if robot_poses else params.approach_offset_x_m
                    bridge_ready = (
                        pub_swing.get_subscription_count() > 0
                        and pub_vel.get_subscription_count() > 0
                    )
                    if has_telemetry and bridge_ready and sim_t0 is None:
                        sim_t0 = cur_sim_t
                    if sim_t0 is not None:
                        elapsed_sim = cur_sim_t - sim_t0
                        q_cmd, c_cmd, vx_cmd, done = _compute_command_profile(
                            elapsed_sim, params, run_throw=run_throw
                        )
                        # Closed-loop X alignment during the approach phase so robot stops cleanly at x=0
                        if vx_cmd < 0.0:
                            vx_cmd = max(
                                -params.approach_speed_mps,
                                min(params.approach_speed_mps, -3.0 * cur_robot_x),
                            )
                            if abs(cur_robot_x) <= 0.002:
                                vx_cmd = 0.0
                        pub_swing.publish(Float64(data=q_cmd))
                        pub_cl.publish(Float64(data=c_cmd))
                        pub_cr.publish(Float64(data=c_cmd))
                        tw = Twist()
                        tw.linear.x = vx_cmd
                        pub_vel.publish(tw)
                        if done:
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
        t_offset = sim_t0 if sim_t0 is not None else (bottle_poses[0].sim_time if bottle_poses else 0.0)
        rel_bottle = [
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
            for p in bottle_poses
        ]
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
        rel_weed = [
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
            for p in weed_poses
        ]
        rel_js = [
            JointStateSample(
                sim_time=s.sim_time - t_offset,
                swing_pos_rad=s.swing_pos_rad,
                swing_vel_radps=s.swing_vel_radps,
                clamp_left_pos_rad=s.clamp_left_pos_rad,
                clamp_right_pos_rad=s.clamp_right_pos_rad,
            )
            for s in joint_samples
        ]
        reached = sim_time_reached - t_offset

    report = analyze_trial_telemetry(
        trial_index=trial_index,
        params=params,
        bottle_poses=rel_bottle,
        robot_poses=rel_robot,
        weed_poses=rel_weed,
        joint_samples=rel_js,
        t_pickup_check=t_pickup_check,
        t_windup_check=t_windup_check,
        t_throw_start=t_throw_start,
        sim_time_reached=reached,
        timed_out=timed_out,
        fatal_errors=fatal_errors,
        run_throw=run_throw,
    )
    if replay_html_path is not None:
        write_side_view_replay_html(
            replay_html_path,
            params=params,
            report=report,
            robot_poses=rel_robot,
            bottle_poses=rel_bottle,
            weed_poses=rel_weed,
            joint_samples=rel_js,
            t_throw_start=t_throw_start,
        )
    return report


# =============================================================================
# Side-View Interactive Slow-Motion HTML Replay & CLI Entrypoint
# =============================================================================
def render_side_view_replay_html(
    *,
    params: HerbicideThrowParams,
    report: HerbicideTrialReport,
    robot_poses: Sequence[ObjectPose],
    bottle_poses: Sequence[ObjectPose],
    weed_poses: Sequence[ObjectPose],
    joint_samples: Sequence[JointStateSample],
    t_throw_start: float,
    max_frames: int = 800,
) -> str:
    """Render a self-contained HTML5 Canvas side-view slow-motion replay from Gazebo telemetry."""
    if not bottle_poses:
        frames: list[dict[str, float]] = []
    else:
        step = max(1, len(bottle_poses) // max_frames)
        sampled = list(bottle_poses[::step])
        if sampled[-1].sim_time != bottle_poses[-1].sim_time:
            sampled.append(bottle_poses[-1])
        frames = []
        for bp in sampled:
            rp = _nearest_pose(robot_poses, bp.sim_time)
            jp = _nearest_joint_sample(joint_samples, bp.sim_time)
            wp = _nearest_pose(weed_poses, bp.sim_time) if weed_poses else None
            frames.append(
                {
                    "t": round(bp.sim_time, 4),
                    "rx": round(rp.x, 4) if rp else 0.0,
                    "bx": round(bp.x, 4),
                    "bz": round(bp.z, 4),
                    "bp": round(bp.pitch, 4),
                    "elev": round(jp.elevation_deg, 2) if jp else params.pickup_angle_deg,
                    "omega": round(jp.swing_vel_radps, 2) if jp else 0.0,
                    "clamp": round(math.degrees(jp.clamp_left_pos_rad), 1) if jp else 0.0,
                    "wx": round(wp.x, 4) if wp else params.weed_target_x_m,
                    "wz": round(wp.z, 4) if wp else 0.0,
                    "wp": round(wp.pitch, 4) if wp else 0.0,
                }
            )

    meta = {
        "pivot_x": cad_spec.HERBICIDE_PIVOT_X_MM * 1e-3,
        "pivot_z": cad_spec.HERBICIDE_PIVOT_Z_MM * 1e-3,
        "arm_r": cad_spec.HERBICIDE_ARM_RADIUS_MM * 1e-3,
        "pickup_deg": cad_spec.HERBICIDE_PICKUP_ANGLE_DEG,
        "hold_z_local": cad_spec.HERBICIDE_BOTTLE_HOLD_Z_LOCAL_MM * 1e-3,
        "wall_x_rel": (cad_spec.HERBICIDE_BOTTLE_BODY_DIAMETER_MM * 0.5 + cad_spec.HERBICIDE_CRADLE_CLEARANCE_MM) * 1e-3,
        "wall_z_min": cad_spec.HERBICIDE_CRADLE_LOWER_RIB_Z_MIN_MM * 1e-3,
        "wall_z_max": cad_spec.HERBICIDE_CRADLE_OUTER_WALL_Z_MAX_MM * 1e-3,
        "hook_z_min": cad_spec.HERBICIDE_CRADLE_NECK_HOOK_Z_MIN_MM * 1e-3,
        "hook_x_back": cad_spec.HERBICIDE_CRADLE_NECK_HOOK_BACK_X_MM * 1e-3,
        "com_z": HERBICIDE_COM_Z_M,
        "rail_near_x": params.common_zone_near_rail_x_m,
        "rail_far_x": params.common_zone_near_rail_x_m + WOOD_WIDTH_M + params.common_zone_width_m,
        "wood_w": WOOD_WIDTH_M,
        "wood_h": WOOD_HEIGHT_M,
        "t_throw_start": round(t_throw_start, 4),
        "title": (
            f"Herbicide Throw Replay | rel={params.release_angle_deg:.0f}deg, "
            f"omega={params.throw_omega_radps:.1f}rad/s, delay={params.throw_clamp_open_delay_sec*1000:.0f}ms | "
            f"Land X={report.landing_x_m:.3f}m, Launch={report.release.launch_angle_deg:.1f}deg, "
            f"v={report.release.bottle_speed_mps:.2f}m/s"
        ),
    }

    payload_json = json.dumps({"meta": meta, "frames": frames}, separators=(",", ":"))
    return f"""<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8"/>
<title>Herbicide Throw Side-View Replay</title>
<style>
  body {{ font-family: system-ui, sans-serif; background: #111827; color: #f3f4f6; margin: 16px; }}
  h2 {{ font-size: 15px; margin: 0 0 10px 0; color: #93c5fd; }}
  canvas {{ background: #0f172a; border: 1px solid #334155; border-radius: 6px; display: block; }}
  .bar {{ display: flex; flex-wrap: wrap; gap: 8px; align-items: center; margin-top: 10px; }}
  button, select {{ background: #1e293b; color: #f8fafc; border: 1px solid #475569; border-radius: 4px; padding: 5px 10px; cursor: pointer; }}
  button:hover {{ background: #334155; }}
  input[type=range] {{ flex: 1; min-width: 240px; }}
  .hud {{ font-family: ui-monospace, monospace; font-size: 13px; margin-top: 8px; color: #cbd5e1; }}
  .legend {{ font-size: 12px; color: #94a3b8; margin-top: 6px; }}
</style>
</head>
<body>
<h2 id="title"></h2>
<canvas id="cv" width="1100" height="540"></canvas>
<div class="bar">
  <button id="play">Pause</button>
  <button id="prev">◀ -1</button>
  <button id="next">+1 ▶</button>
  <button id="jump">Jump to Throw</button>
  <label>Speed:
    <select id="spd">
      <option value="0.05">0.05x (20x slow)</option>
      <option value="0.1" selected>0.10x (10x slow)</option>
      <option value="0.25">0.25x</option>
      <option value="0.5">0.50x</option>
      <option value="1.0">1.00x (real-time)</option>
    </select>
  </label>
  <input id="scrub" type="range" min="0" max="0" value="0"/>
</div>
<div class="hud" id="hud"></div>
<div class="legend">Legend: Orange = Swing Arm + Back Push-Plate (ends at z=112mm) + 29mm U-Groove | Yellow = 500ml Herbicide Bottle (Red dot = CoM z=65mm) | Green = 1000ml Weed Bottle | Brown = 89mm Common Zone Wood Rails</div>
<script>
const DATA = {payload_json};
const M = DATA.meta, F = DATA.frames;
document.getElementById("title").textContent = M.title;
const cv = document.getElementById("cv"), ctx = cv.getContext("2d");
const scrub = document.getElementById("scrub"), hud = document.getElementById("hud");
const playBtn = document.getElementById("play"), spdSel = document.getElementById("spd");
scrub.max = Math.max(0, F.length - 1);

// World X in [-0.95, 1.65] -> canvas [40, 1060], Z in [-0.08, 1.15] -> canvas [500, 20]
const X0 = -0.95, X1 = 1.65, Z0 = -0.08, Z1 = 1.15;
const sx = x => 40 + (x - X0) / (X1 - X0) * (cv.width - 80);
const sz = z => (cv.height - 40) - (z - Z0) / (Z1 - Z0) * (cv.height - 60);
const scale = (cv.width - 80) / (X1 - X0);

function drawBottle(bx, bz, pitch, bodyR, bodyH, neckR, neckH, capR, capH, color, showCom) {{
  ctx.save();
  ctx.translate(sx(bx), sz(bz));
  // Gazebo positive pitch about +Y rotates +Z toward +X (clockwise on screen X-right, Z-up)
  ctx.rotate(pitch);
  ctx.fillStyle = color;
  ctx.strokeStyle = "#0f172a";
  ctx.lineWidth = 1.2;
  const rect = (r, z0, h) => {{
    ctx.fillRect(-r * scale, -(z0 + h) * scale, 2 * r * scale, h * scale);
    ctx.strokeRect(-r * scale, -(z0 + h) * scale, 2 * r * scale, h * scale);
  }};
  rect(bodyR, 0, bodyH);
  rect(neckR, bodyH, neckH);
  rect(capR, bodyH + neckH, capH);
  if (showCom) {{
    ctx.fillStyle = "#ef4444";
    ctx.beginPath();
    ctx.arc(0, -M.com_z * scale, 4.5, 0, Math.PI * 2);
    ctx.fill();
  }}
  ctx.restore();
}}

function drawFrame(idx) {{
  ctx.clearRect(0, 0, cv.width, cv.height);
  // Grid
  ctx.strokeStyle = "#1e293b"; ctx.lineWidth = 1;
  for (let x = -0.8; x <= 1.61; x += 0.2) {{
    ctx.beginPath(); ctx.moveTo(sx(x), 15); ctx.lineTo(sx(x), sz(0)); ctx.stroke();
    ctx.fillStyle = "#64748b"; ctx.font = "11px monospace";
    ctx.fillText(x.toFixed(1) + "m", sx(x) - 12, sz(0) + 16);
  }}
  // Floor
  ctx.strokeStyle = "#22c55e"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(20, sz(0)); ctx.lineTo(cv.width - 20, sz(0)); ctx.stroke();
  // Common zone rails
  ctx.fillStyle = "#a16207";
  for (const rx of [M.rail_near_x, M.rail_far_x]) {{
    ctx.fillRect(sx(rx), sz(M.wood_h), M.wood_w * scale, M.wood_h * scale);
  }}
  if (!F.length) return;
  const f = F[idx];
  // Trail of bottle origin
  ctx.strokeStyle = "rgba(250, 204, 21, 0.35)"; ctx.lineWidth = 1.5;
  ctx.beginPath();
  for (let k = 0; k <= idx; k++) {{
    const p = F[k];
    if (k === 0) ctx.moveTo(sx(p.bx), sz(p.bz)); else ctx.lineTo(sx(p.bx), sz(p.bz));
  }}
  ctx.stroke();

  // Robot chassis & pivot mount
  ctx.fillStyle = "#475569";
  ctx.fillRect(sx(f.rx - 0.226), sz(0.138), 0.452 * scale, 0.118 * scale);
  const px = f.rx + M.pivot_x, pz = M.pivot_z;
  ctx.strokeStyle = "#64748b"; ctx.lineWidth = 5;
  ctx.beginPath(); ctx.moveTo(sx(px), sz(0.138)); ctx.lineTo(sx(px), sz(pz)); ctx.stroke();

  // Swing arm + cradle back-plate + 29mm U-groove
  const rad = f.elev * Math.PI / 180;
  const cx = px + M.arm_r * Math.cos(rad), cz = pz + M.arm_r * Math.sin(rad);
  ctx.strokeStyle = "#f97316"; ctx.lineWidth = 6;
  ctx.beginPath(); ctx.moveTo(sx(px), sz(pz)); ctx.lineTo(sx(cx), sz(cz)); ctx.stroke();

  // Rigidly rotate cradle local coords around hold center by delta = elev - pickup_deg
  const dRad = (f.elev - M.pickup_deg) * Math.PI / 180;
  const toWorld = (xl, zl) => {{
    const dz = zl - M.hold_z_local;
    return [
      cx + xl * Math.cos(dRad) - dz * Math.sin(dRad),
      cz + xl * Math.sin(dRad) + dz * Math.cos(dRad),
    ];
  }};
  // Back push-plate (z=112..194mm)
  const [w0x, w0z] = toWorld(M.wall_x_rel, M.wall_z_min);
  const [w1x, w1z] = toWorld(M.wall_x_rel, M.wall_z_max);
  ctx.strokeStyle = "#fb923c"; ctx.lineWidth = 5;
  ctx.beginPath(); ctx.moveTo(sx(w0x), sz(w0z)); ctx.lineTo(sx(w1x), sz(w1z)); ctx.stroke();
  // U-groove neck hook (z=190mm, x=-22..+35mm)
  const [h0x, h0z] = toWorld(M.hook_x_back, M.hook_z_min + 0.004);
  const [h1x, h1z] = toWorld(M.wall_x_rel, M.hook_z_min + 0.004);
  ctx.strokeStyle = "#fde047"; ctx.lineWidth = 4;
  ctx.beginPath(); ctx.moveTo(sx(h0x), sz(h0z)); ctx.lineTo(sx(h1x), sz(h1z)); ctx.stroke();
  // Clamp open/closed indicator dot on arm
  ctx.fillStyle = f.clamp > 25 ? "#22c55e" : "#ef4444";
  ctx.beginPath(); ctx.arc(sx(px), sz(pz), 6, 0, Math.PI * 2); ctx.fill();

  // Weed bottle & Herbicide bottle
  drawBottle(f.wx, f.wz, f.wp, 0.041, 0.225, 0.014, 0.025, 0.017, 0.020, "#65a30d", false);
  drawBottle(f.bx, f.bz, f.bp, 0.0335, 0.170, 0.014, 0.025, 0.017, 0.020, "#facc15", true);

  hud.textContent =
    `t=${{f.t.toFixed(3)}}s | elev=${{f.elev.toFixed(1)}}deg | omega=${{f.omega.toFixed(2)}}rad/s | ` +
    `clamp=${{f.clamp.toFixed(1)}}deg (${{f.clamp > 25 ? "OPEN" : "CLOSED"}}) | ` +
    `bottle=(x:${{f.bx.toFixed(3)}}m, z:${{f.bz.toFixed(3)}}m, pitch:${{(f.bp*180/Math.PI).toFixed(1)}}deg)`;
}}

let idx = 0, playing = true, lastTs = null, accSim = 0;
function step(ts) {{
  if (lastTs !== null && playing && F.length > 1) {{
    const dtReal = Math.min(0.05, (ts - lastTs) / 1000);
    accSim += dtReal * parseFloat(spdSel.value);
    while (idx < F.length - 1 && (F[idx + 1].t - F[0].t) <= accSim) idx++;
    if (idx >= F.length - 1) {{ idx = 0; accSim = 0; }}
    scrub.value = idx;
  }}
  lastTs = ts;
  drawFrame(idx);
  requestAnimationFrame(step);
}}
playBtn.onclick = () => {{ playing = !playing; playBtn.textContent = playing ? "Pause" : "Play"; }};
document.getElementById("prev").onclick = () => {{ playing = false; playBtn.textContent = "Play"; idx = Math.max(0, idx - 1); accSim = F[idx].t - F[0].t; scrub.value = idx; }};
document.getElementById("next").onclick = () => {{ playing = false; playBtn.textContent = "Play"; idx = Math.min(F.length - 1, idx + 1); accSim = F[idx].t - F[0].t; scrub.value = idx; }};
document.getElementById("jump").onclick = () => {{
  const j = F.findIndex(p => p.t >= M.t_throw_start - 0.15);
  if (j >= 0) {{ idx = j; accSim = F[idx].t - F[0].t; scrub.value = idx; }}
}};
scrub.oninput = () => {{ idx = parseInt(scrub.value, 10); accSim = F[idx].t - F[0].t; }};
requestAnimationFrame(step);
</script>
</body>
</html>
"""


def write_side_view_replay_html(
    output_path: Path,
    *,
    params: HerbicideThrowParams,
    report: HerbicideTrialReport,
    robot_poses: Sequence[ObjectPose],
    bottle_poses: Sequence[ObjectPose],
    weed_poses: Sequence[ObjectPose],
    joint_samples: Sequence[JointStateSample],
    t_throw_start: float,
) -> Path:
    """Write interactive side-view HTML5 replay to `output_path`."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    html = render_side_view_replay_html(
        params=params,
        report=report,
        robot_poses=robot_poses,
        bottle_poses=bottle_poses,
        weed_poses=weed_poses,
        joint_samples=joint_samples,
        t_throw_start=t_throw_start,
    )
    output_path.write_text(html, encoding="utf-8")
    return output_path


def get_preset_params(preset: str) -> HerbicideThrowParams:
    """Return named parameter presets for reproducing diagnostic runs (current, run3, run4, run5)."""
    if preset == "current":
        return HerbicideThrowParams()
    if preset == "run5":
        return HerbicideThrowParams(
            swing_p_gain=260.0,
            swing_d_gain=5.0,
            release_angle_deg=114.0,
            preopen_hold_sec=0.0,
            throw_omega_radps=9.2,
            throw_clamp_open_delay_sec=0.010,
        )
    if preset == "run4":
        return HerbicideThrowParams(
            swing_p_gain=260.0,
            swing_d_gain=5.0,
            release_angle_deg=112.0,
            preopen_hold_sec=0.0,
            throw_omega_radps=10.5,
            throw_clamp_open_delay_sec=0.035,
        )
    if preset == "run3":
        return HerbicideThrowParams(
            swing_p_gain=120.0,
            swing_d_gain=4.0,
            release_angle_deg=120.0,
            preopen_hold_sec=0.0,
            throw_omega_radps=8.5,
            throw_clamp_open_delay_sec=0.040,
        )
    raise ValueError(f"Unknown preset: {preset!r}. Choose from: current, run3, run4, run5")


def main(argv: Sequence[str] | None = None) -> int:
    """CLI runner for local Gazebo GUI playback and/or side-view HTML5 slow-motion replay."""
    import argparse

    parser = argparse.ArgumentParser(
        description="Run a single herbicide swing-arm Gazebo trial with optional GUI or HTML replay."
    )
    parser.add_argument(
        "--preset",
        default="current",
        choices=("current", "run3", "run4", "run5"),
        help="Parameter preset to reproduce (run4=downward slam, run5/current=backward flip, run3=forward arc).",
    )
    parser.add_argument(
        "--gui",
        action="store_true",
        help="Launch Ignition Gazebo with 3D GUI instead of headless `-s` mode.",
    )
    parser.add_argument(
        "--rtf",
        type=float,
        default=1.0,
        help="Gazebo real_time_factor (e.g. 0.25 for 4x slow-motion in GUI mode).",
    )
    parser.add_argument(
        "--replay-html",
        type=Path,
        default=None,
        help="Write a self-contained side-view slow-motion HTML5 replay (e.g. cad/build/herbicide_replay.html).",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=120.0,
        help="Wall-clock timeout in seconds (increase when using --gui / low --rtf).",
    )
    args = parser.parse_args(argv)

    params = get_preset_params(args.preset)
    report = run_herbicide_throw_trial(
        params,
        trial_index=1,
        run_throw=True,
        include_weed_target=True,
        timeout_sec=args.timeout,
        gui=args.gui,
        real_time_factor=args.rtf,
        replay_html_path=args.replay_html,
    )
    summary = summarize_repeatability_trials([report], params)
    print(render_herbicide_report_markdown(summary))
    if args.replay_html is not None:
        print(f"Saved side-view interactive replay to: {args.replay_html}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

