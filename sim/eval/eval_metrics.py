"""Structured evaluation metrics computation and JSON persistence for CI reporting."""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
from typing import Any, Mapping, Sequence
import xml.etree.ElementTree as ET

from sim.worlds.field_map import (
    MAX_INITIAL_SIZE_M,
    MAX_ROBOT_MASS_KG,
    is_in_blue_court,
    is_in_red_area2,
)
from sim.worlds.generate_field_sdf import BoxSpec, build_wood_frame_boxes

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_ROBOT_MODEL_SDF = REPO_ROOT / "sim" / "robot" / "harurobo" / "model.sdf"
EVAL_DIR_ENV = "HARUROBO_EVAL_DIR"
SUMMARY_FILENAME = "eval_summary.json"
DEFAULT_ROBOT_HALF_FOOTPRINT_M = 0.250


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _aabb_distance_2d(
    a_min_x: float,
    a_max_x: float,
    a_min_y: float,
    a_max_y: float,
    b_min_x: float,
    b_max_x: float,
    b_min_y: float,
    b_max_y: float,
) -> float:
    """Return Euclidean distance between two 2D AABBs (negative/zero if overlapping)."""
    dx = max(b_min_x - a_max_x, a_min_x - b_max_x, 0.0)
    dy = max(b_min_y - a_max_y, a_min_y - b_max_y, 0.0)
    if dx > 0.0 or dy > 0.0:
        return math.hypot(dx, dy)
    # Overlapping: return negative minimum penetration depth
    pen_x = min(a_max_x - b_min_x, b_max_x - a_min_x)
    pen_y = min(a_max_y - b_min_y, b_max_y - a_min_y)
    return -min(pen_x, pen_y)


def inspect_robot_specs(model_sdf_path: Path = DEFAULT_ROBOT_MODEL_SDF) -> dict[str, Any]:
    """Parse robot SDF and compute bounding-box dimensions, total mass, and rule compliance."""
    root = ET.parse(model_sdf_path).getroot()
    model = root.find("model")
    if model is None:
        raise ValueError(f"No <model> element in {model_sdf_path}")

    total_mass = 0.0
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []

    for link in model.findall("link"):
        mass_text = link.findtext("inertial/mass")
        if mass_text is not None:
            total_mass += float(mass_text)

        l_pose = [float(v) for v in (link.findtext("pose") or "0 0 0 0 0 0").split()]
        lx, ly, lz = l_pose[0], l_pose[1], l_pose[2]

        for col in link.findall("collision"):
            c_pose = [float(v) for v in (col.findtext("pose") or "0 0 0 0 0 0").split()]
            cx, cy, cz = lx + c_pose[0], ly + c_pose[1], lz + c_pose[2]

            box_size = col.findtext("geometry/box/size")
            sphere_r = col.findtext("geometry/sphere/radius")
            cyl_r = col.findtext("geometry/cylinder/radius")
            cyl_l = col.findtext("geometry/cylinder/length")

            if box_size is not None:
                sx, sy, sz = (float(v) for v in box_size.split())
                xs.extend([cx - sx / 2.0, cx + sx / 2.0])
                ys.extend([cy - sy / 2.0, cy + sy / 2.0])
                zs.extend([cz - sz / 2.0, cz + sz / 2.0])
            elif sphere_r is not None:
                r = float(sphere_r)
                xs.extend([cx - r, cx + r])
                ys.extend([cy - r, cy + r])
                zs.extend([cz - r, cz + r])
            elif cyl_r is not None and cyl_l is not None:
                r = float(cyl_r)
                h = float(cyl_l) / 2.0
                xs.extend([cx - r, cx + r])
                ys.extend([cy - r, cy + r])
                zs.extend([cz - h, cz + h])

    size_x = (max(xs) - min(xs)) if xs else 0.0
    size_y = (max(ys) - min(ys)) if ys else 0.0
    size_z = (max(zs) - min(zs)) if zs else 0.0

    size_ok = (
        size_x <= MAX_INITIAL_SIZE_M + 1e-6
        and size_y <= MAX_INITIAL_SIZE_M + 1e-6
        and size_z <= MAX_INITIAL_SIZE_M + 1e-6
    )
    mass_ok = total_mass <= MAX_ROBOT_MASS_KG + 1e-6

    return {
        "model_path": str(model_sdf_path.relative_to(REPO_ROOT))
        if model_sdf_path.is_relative_to(REPO_ROOT)
        else str(model_sdf_path),
        "size_x_m": round(size_x, 4),
        "size_y_m": round(size_y, 4),
        "size_z_m": round(size_z, 4),
        "max_initial_size_m": MAX_INITIAL_SIZE_M,
        "size_within_initial_limit": size_ok,
        "total_mass_kg": round(total_mass, 4),
        "max_mass_kg": MAX_ROBOT_MASS_KG,
        "mass_within_limit": mass_ok,
        "passed": size_ok and mass_ok,
    }


def compute_trajectory_metrics(
    poses: Sequence[Any],
    *,
    timed_out: bool = False,
    fatal_errors: Sequence[str] = (),
    footprint_half_x: float = DEFAULT_ROBOT_HALF_FOOTPRINT_M,
    footprint_half_y: float = DEFAULT_ROBOT_HALF_FOOTPRINT_M,
    require_area2_entry: bool = True,
    wood_boxes: Sequence[BoxSpec] | None = None,
) -> dict[str, Any]:
    """Compute physical, safety, clearance, and scoring metrics from a pose sequence."""
    boxes = list(build_wood_frame_boxes()) if wood_boxes is None else list(wood_boxes)
    collidable_boxes = [b for b in boxes if b.collidable]

    trajectory: list[dict[str, float]] = []
    max_speed = 0.0
    max_yaw_rate = 0.0
    min_z = math.inf
    max_z = -math.inf
    max_abs_roll_deg = 0.0
    max_abs_pitch_deg = 0.0
    entered_area2 = False
    entered_blue_court = False
    min_wood_clearance = math.inf

    prev_t: float | None = None
    prev_x = 0.0
    prev_y = 0.0
    prev_yaw = 0.0

    for pose in poses:
        t = float(pose.sim_time)
        x = float(pose.x)
        y = float(pose.y)
        z = float(pose.z)
        roll = float(pose.roll)
        pitch = float(pose.pitch)
        yaw = float(pose.yaw)

        if prev_t is not None and (t - prev_t) >= 1e-4:
            dt = t - prev_t
            vx = (x - prev_x) / dt
            vy = (y - prev_y) / dt
            wz = _wrap_angle(yaw - prev_yaw) / dt
            speed = math.hypot(vx, vy)
            if speed > max_speed:
                max_speed = speed
            if abs(wz) > max_yaw_rate:
                max_yaw_rate = abs(wz)
        else:
            vx = 0.0
            vy = 0.0

        prev_t, prev_x, prev_y, prev_yaw = t, x, y, yaw

        min_z = min(min_z, z)
        max_z = max(max_z, z)
        max_abs_roll_deg = max(max_abs_roll_deg, abs(math.degrees(roll)))
        max_abs_pitch_deg = max(max_abs_pitch_deg, abs(math.degrees(pitch)))

        if is_in_red_area2(x, y):
            entered_area2 = True
        if is_in_blue_court(x, y, footprint_half_x=footprint_half_x, footprint_half_y=footprint_half_y):
            entered_blue_court = True

        for wb in collidable_boxes:
            dist = _aabb_distance_2d(
                x - footprint_half_x,
                x + footprint_half_x,
                y - footprint_half_y,
                y + footprint_half_y,
                wb.x_min,
                wb.x_max,
                wb.y_min,
                wb.y_max,
            )
            if dist < min_wood_clearance:
                min_wood_clearance = dist

        trajectory.append(
            {
                "t": round(t, 4),
                "x": round(x, 4),
                "y": round(y, 4),
                "z": round(z, 4),
                "roll": round(roll, 5),
                "pitch": round(pitch, 5),
                "yaw": round(yaw, 5),
                "vx": round(vx, 4),
                "vy": round(vy, 4),
            }
        )

    duration_sec = (
        round(float(poses[-1].sim_time) - float(poses[0].sim_time), 4) if len(poses) >= 2 else 0.0
    )
    if not poses:
        min_z = 0.0
        max_z = 0.0
        min_wood_clearance = 0.0

    floor_penetration = min_z < -0.02
    tipped = max_abs_roll_deg > 15.0 or max_abs_pitch_deg > 15.0
    score_points = 10 if entered_area2 else 0

    passed = (
        not timed_out
        and not fatal_errors
        and len(poses) >= 2
        and not floor_penetration
        and not tipped
        and not entered_blue_court
        and (entered_area2 if require_area2_entry else True)
    )

    return {
        "passed": passed,
        "timed_out": timed_out,
        "fatal_error_count": len(fatal_errors),
        "sample_count": len(poses),
        "duration_sec": duration_sec,
        "max_speed_mps": round(max_speed, 4),
        "max_yaw_rate_radps": round(max_yaw_rate, 4),
        "min_z_m": round(min_z, 4),
        "max_z_m": round(max_z, 4),
        "floor_penetration": floor_penetration,
        "max_abs_roll_deg": round(max_abs_roll_deg, 2),
        "max_abs_pitch_deg": round(max_abs_pitch_deg, 2),
        "entered_area2": entered_area2,
        "entered_blue_court": entered_blue_court,
        "min_wood_clearance_m": round(min_wood_clearance, 4),
        "score_points": score_points,
        "trajectory": trajectory,
    }


def compute_objects_stability_metrics(
    final_poses: Mapping[str, Any],
    *,
    sim_time_reached: float,
    timed_out: bool,
    fatal_errors: Sequence[str],
    expected_specs: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Summarize 2s static stability results for all spawned competition objects."""
    if expected_specs is None:
        try:
            from sim.worlds.objects_spec import build_initial_placements

            expected_specs = {p.name: p for p in build_initial_placements(include_blue_court=True)}
        except ImportError:
            expected_specs = {}

    max_abs_dz = 0.0
    max_dxy = 0.0
    max_tilt_deg = 0.0
    min_z = math.inf

    for name, init_obj in expected_specs.items():
        pose = final_poses.get(name)
        if pose is None:
            continue
        min_z = min(min_z, float(pose.z))
        max_abs_dz = max(max_abs_dz, abs(float(pose.z) - float(init_obj.spec.rest_z)))
        max_dxy = max(max_dxy, math.hypot(float(pose.x) - float(init_obj.x), float(pose.y) - float(init_obj.y)))
        max_tilt_deg = max(
            max_tilt_deg,
            abs(math.degrees(float(pose.roll))),
            abs(math.degrees(float(pose.pitch))),
        )

    if min_z is math.inf:
        min_z = 0.0

    observed = len(final_poses)
    expected = len(expected_specs)
    passed = (
        not timed_out
        and not fatal_errors
        and sim_time_reached >= 2.0
        and observed == expected
        and max_abs_dz <= 0.015
        and max_dxy <= 0.030
        and max_tilt_deg <= 10.0
    )

    return {
        "passed": passed,
        "timed_out": timed_out,
        "fatal_error_count": len(fatal_errors),
        "sim_time_reached_sec": round(sim_time_reached, 4),
        "observed_count": observed,
        "expected_count": expected,
        "min_z_m": round(min_z, 4),
        "max_abs_dz_m": round(max_abs_dz, 4),
        "max_dxy_m": round(max_dxy, 4),
        "max_tilt_deg": round(max_tilt_deg, 2),
    }


def save_scenario_summary(
    eval_dir: str | Path,
    scenario_name: str,
    payload: Mapping[str, Any],
    *,
    robot_model_sdf: Path = DEFAULT_ROBOT_MODEL_SDF,
) -> Path:
    """Merge a scenario result into `<eval_dir>/eval_summary.json` atomically."""
    out_dir = Path(eval_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_path = out_dir / SUMMARY_FILENAME

    data: dict[str, Any]
    if summary_path.is_file():
        try:
            data = json.loads(summary_path.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            data = {}
    else:
        data = {}

    data["generated_at_utc"] = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    if robot_model_sdf.is_file():
        data["robot_specs"] = inspect_robot_specs(robot_model_sdf)
    scenarios = data.setdefault("scenarios", {})
    scenarios[scenario_name] = dict(payload)

    tmp_path = summary_path.with_suffix(".json.tmp")
    tmp_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp_path.replace(summary_path)
    return summary_path


def record_scenario_if_enabled(scenario_name: str, payload: Mapping[str, Any]) -> Path | None:
    """Persist scenario metrics when `HARUROBO_EVAL_DIR` environment variable is set."""
    eval_dir = os.environ.get(EVAL_DIR_ENV)
    if not eval_dir:
        return None
    return save_scenario_summary(eval_dir, scenario_name, payload)
