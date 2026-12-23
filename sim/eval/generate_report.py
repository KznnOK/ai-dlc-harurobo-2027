"""Generate CI evaluation Markdown summary, 2D top-down field SVG, and telemetry SVG.

Uses only the Python standard library (zero extra Docker dependencies) so it works
identically in Antigravity, local environments, and GitHub Actions without rebuilding
the simulation Docker image.
"""

from __future__ import annotations

import argparse
from html import escape
import json
import math
from pathlib import Path
import sys
from typing import Any, Mapping, Sequence

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim.eval.eval_metrics import (  # noqa: E402
    DEFAULT_ROBOT_HALF_FOOTPRINT_M,
    DEFAULT_ROBOT_MODEL_SDF,
    inspect_robot_specs,
)
from sim.worlds.field_map import (  # noqa: E402
    BLUE_START_ZONE,
    COMMON_ZONES,
    FIELD_SIZE_M,
    RED_DICE_ZONE,
    RED_HERBICIDE_ZONE,
    RED_SAKURA_ZONE,
    RED_START_ZONE,
)
from sim.worlds.generate_field_sdf import (  # noqa: E402
    build_marking_boxes,
    build_wood_frame_boxes,
)


def _rgba_to_svg_rgb(rgba: str) -> str:
    parts = [float(v) for v in rgba.split()]
    r = max(0, min(255, int(round(parts[0] * 255))))
    g = max(0, min(255, int(round(parts[1] * 255))))
    b = max(0, min(255, int(round(parts[2] * 255))))
    return f"rgb({r},{g},{b})"


def _pass_badge(passed: bool) -> str:
    return "PASS" if passed else "FAIL"


def _select_primary_trajectory(scenarios: Mapping[str, Any]) -> tuple[str, list[dict[str, Any]]]:
    """Choose the best available trajectory for plotting (prefer ROS 2 Area 2 drive)."""
    for preferred in ("ros2_area2_drive", "basic_area2_drive", "idle_stability"):
        sc = scenarios.get(preferred)
        if isinstance(sc, Mapping) and sc.get("trajectory"):
            return preferred, list(sc["trajectory"])
    for name, sc in scenarios.items():
        if isinstance(sc, Mapping) and sc.get("trajectory"):
            return name, list(sc["trajectory"])
    return "none", []


def render_markdown_summary(summary: Mapping[str, Any]) -> str:
    """Render concise GitHub Actions Job Summary Markdown tables."""
    lines: list[str] = ["## Harurobo 2027 Headless Simulation Evaluation Summary", ""]

    robot = summary.get("robot_specs")
    if isinstance(robot, Mapping):
        sx = float(robot.get("size_x_m", 0.0)) * 1000.0
        sy = float(robot.get("size_y_m", 0.0)) * 1000.0
        sz = float(robot.get("size_z_m", 0.0)) * 1000.0
        max_s = float(robot.get("max_initial_size_m", 0.7)) * 1000.0
        mass = float(robot.get("total_mass_kg", 0.0))
        max_m = float(robot.get("max_mass_kg", 20.0))
        lines.extend(
            [
                "### 1. Robot Specification Check",
                "| Item | Measured | Limit | Result |",
                "| --- | ---: | ---: | :---: |",
                f"| Footprint / Height (X x Y x Z) | {sx:.0f} x {sy:.0f} x {sz:.0f} mm | <= {max_s:.0f} mm cube | {_pass_badge(bool(robot.get('size_within_initial_limit')))} |",
                f"| Total Mass | {mass:.2f} kg | <= {max_m:.1f} kg | {_pass_badge(bool(robot.get('mass_within_limit')))} |",
                "",
            ]
        )

    scenarios = summary.get("scenarios", {})
    if not isinstance(scenarios, Mapping):
        scenarios = {}

    drive_rows: list[str] = []
    for name in ("ros2_area2_drive", "basic_area2_drive", "idle_stability"):
        sc = scenarios.get(name)
        if not isinstance(sc, Mapping):
            continue
        drive_rows.append(
            f"| `{name}` | {_pass_badge(bool(sc.get('passed')))} "
            f"| {float(sc.get('duration_sec', 0.0)):.2f} s "
            f"| {float(sc.get('max_speed_mps', 0.0)):.2f} m/s "
            f"| {float(sc.get('max_yaw_rate_radps', 0.0)):.2f} rad/s "
            f"| {float(sc.get('min_z_m', 0.0)):.4f} m ({'NG' if sc.get('floor_penetration') else 'OK'}) "
            f"| {float(sc.get('max_abs_roll_deg', 0.0)):.1f} / {float(sc.get('max_abs_pitch_deg', 0.0)):.1f} deg "
            f"| {'YES' if sc.get('entered_blue_court') else 'NO'} "
            f"| {float(sc.get('min_wood_clearance_m', 0.0)):.3f} m "
            f"| +{int(sc.get('score_points', 0))} |"
        )
    # Include any additional trajectory scenarios
    for name, sc in scenarios.items():
        if name in ("ros2_area2_drive", "basic_area2_drive", "idle_stability", "objects_stability"):
            continue
        if isinstance(sc, Mapping) and "duration_sec" in sc:
            drive_rows.append(
                f"| `{name}` | {_pass_badge(bool(sc.get('passed')))} "
                f"| {float(sc.get('duration_sec', 0.0)):.2f} s "
                f"| {float(sc.get('max_speed_mps', 0.0)):.2f} m/s "
                f"| {float(sc.get('max_yaw_rate_radps', 0.0)):.2f} rad/s "
                f"| {float(sc.get('min_z_m', 0.0)):.4f} m ({'NG' if sc.get('floor_penetration') else 'OK'}) "
                f"| {float(sc.get('max_abs_roll_deg', 0.0)):.1f} / {float(sc.get('max_abs_pitch_deg', 0.0)):.1f} deg "
                f"| {'YES' if sc.get('entered_blue_court') else 'NO'} "
                f"| {float(sc.get('min_wood_clearance_m', 0.0)):.3f} m "
                f"| +{int(sc.get('score_points', 0))} |"
            )

    lines.append("### 2. Drive & Physics Evaluation")
    if drive_rows:
        lines.extend(
            [
                "| Scenario | Result | Duration | Max Speed | Max Yaw Rate | Min Z (Floor) | Max Roll / Pitch | Opponent Entry | Min Wood Clearance | Score |",
                "| --- | :---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | ---: |",
                *drive_rows,
                "",
            ]
        )
    else:
        lines.extend(["_No drive evaluation metrics recorded in this run._", ""])

    obj_sc = scenarios.get("objects_stability")
    if isinstance(obj_sc, Mapping):
        lines.extend(
            [
                "### 3. Competition Objects Static Stability (2.0 s)",
                "| Result | Sim Time | Observed / Expected | Max |dz| | Max Horizontal Drift | Max Tilt |",
                "| :---: | ---: | :---: | ---: | ---: | ---: |",
                f"| {_pass_badge(bool(obj_sc.get('passed')))} "
                f"| {float(obj_sc.get('sim_time_reached_sec', 0.0)):.2f} s "
                f"| {int(obj_sc.get('observed_count', 0))} / {int(obj_sc.get('expected_count', 0))} "
                f"| {float(obj_sc.get('max_abs_dz_m', 0.0)) * 1000.0:.1f} mm "
                f"| {float(obj_sc.get('max_dxy_m', 0.0)) * 1000.0:.1f} mm "
                f"| {float(obj_sc.get('max_tilt_deg', 0.0)):.2f} deg |",
                "",
            ]
        )

    lines.append("_Plots (`field_trajectory_2d.svg`, `telemetry_timeseries.svg`) and `eval_summary.json` are attached as workflow artifacts._")
    lines.append("")
    return "\n".join(lines)


def _load_optional_object_placements() -> list[Any]:
    """Load initial competition object placements if `objects_spec` exists."""
    try:
        from sim.worlds.objects_spec import build_initial_placements

        return list(build_initial_placements(include_blue_court=True))
    except ImportError:
        return []


def render_field_2d_svg(
    trajectory: Sequence[Mapping[str, Any]],
    *,
    scenario_name: str = "",
    include_objects: bool = True,
    robot_half_extent_m: float = DEFAULT_ROBOT_HALF_FOOTPRINT_M,
) -> str:
    """Render a 2D top-down SVG of the official field, objects, and robot trajectory."""
    scale = 100.0  # 100 px per meter -> 700 x 700 px field
    margin_left = 60.0
    margin_top = 56.0
    margin_right = 200.0
    margin_bottom = 52.0
    field_px = FIELD_SIZE_M * scale
    width = margin_left + field_px + margin_right
    height = margin_top + field_px + margin_bottom

    def sx(x_m: float) -> float:
        return margin_left + x_m * scale

    def sy(y_m: float) -> float:
        # Gazebo Y-up -> SVG Y-down
        return margin_top + (FIELD_SIZE_M - y_m) * scale

    elems: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0f}" height="{height:.0f}" viewBox="0 0 {width:.0f} {height:.0f}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        f'<text x="{margin_left:.1f}" y="30" font-family="sans-serif" font-size="18" font-weight="bold" fill="#0f172a">SAKURA AVENUE 2D Field &amp; Trajectory ({escape(scenario_name or "static")})</text>',
        # Field green linoleum floor
        f'<rect x="{sx(0.0):.1f}" y="{sy(FIELD_SIZE_M):.1f}" width="{field_px:.1f}" height="{field_px:.1f}" fill="#248533" stroke="#1e293b" stroke-width="1.5"/>',
    ]

    # Subtle 1 m grid lines + axis ticks
    for m in range(8):
        gx = sx(float(m))
        gy = sy(float(m))
        elems.append(
            f'<line x1="{gx:.1f}" y1="{sy(0.0):.1f}" x2="{gx:.1f}" y2="{sy(FIELD_SIZE_M):.1f}" stroke="rgba(255,255,255,0.18)" stroke-width="1" stroke-dasharray="4,4"/>'
        )
        elems.append(
            f'<line x1="{sx(0.0):.1f}" y1="{gy:.1f}" x2="{sx(FIELD_SIZE_M):.1f}" y2="{gy:.1f}" stroke="rgba(255,255,255,0.18)" stroke-width="1" stroke-dasharray="4,4"/>'
        )
        elems.append(
            f'<text x="{gx:.1f}" y="{sy(0.0) + 18:.1f}" text-anchor="middle" font-family="sans-serif" font-size="11" fill="#334155">{m}m</text>'
        )
        elems.append(
            f'<text x="{margin_left - 8:.1f}" y="{gy + 4:.1f}" text-anchor="end" font-family="sans-serif" font-size="11" fill="#334155">{m}m</text>'
        )

    # White lines & start-zone vinyl tapes
    for mark in build_marking_boxes():
        x0, y0 = sx(mark.x_min), sy(mark.y_max)
        w_px = (mark.x_max - mark.x_min) * scale
        h_px = (mark.y_max - mark.y_min) * scale
        elems.append(
            f'<rect x="{x0:.2f}" y="{y0:.2f}" width="{w_px:.2f}" height="{h_px:.2f}" fill="{_rgba_to_svg_rgb(mark.rgba)}" opacity="0.9"/>'
        )

    # Wood frames (38 x 89 mm)
    for wb in build_wood_frame_boxes():
        x0, y0 = sx(wb.x_min), sy(wb.y_max)
        w_px = (wb.x_max - wb.x_min) * scale
        h_px = (wb.y_max - wb.y_min) * scale
        elems.append(
            f'<rect x="{x0:.2f}" y="{y0:.2f}" width="{w_px:.2f}" height="{h_px:.2f}" fill="#9e6e40" stroke="#5c3d1e" stroke-width="0.6"/>'
        )

    # Zone labels
    zone_labels = [
        (RED_START_ZONE.center[0], RED_START_ZONE.center[1], "Red Start"),
        (BLUE_START_ZONE.center[0], BLUE_START_ZONE.center[1], "Blue Start"),
        (RED_DICE_ZONE.center[0], 0.17, "Red Dice"),
        (RED_SAKURA_ZONE.center[0] + 0.45, RED_SAKURA_ZONE.center[1], "Sakura"),
        (RED_HERBICIDE_ZONE.center[0] + 0.55, RED_HERBICIDE_ZONE.center[1], "Herbicide"),
        (2.25, 1.35, "Red Area 2"),
        (5.25, 3.50, "Blue Court"),
        (3.50, COMMON_ZONES[1].center[1], "C1"),
        (3.50, COMMON_ZONES[12].center[1], "C12"),
    ]
    for lx, ly, label in zone_labels:
        elems.append(
            f'<text x="{sx(lx):.1f}" y="{sy(ly):.1f}" text-anchor="middle" font-family="sans-serif" font-size="11" font-weight="bold" fill="#ffffff" opacity="0.88">{escape(label)}</text>'
        )

    # Optional competition objects initial placements
    placements = _load_optional_object_placements() if include_objects else []
    for obj in placements:
        cx, cy = sx(obj.x), sy(obj.y)
        fill = _rgba_to_svg_rgb(obj.rgba)
        if obj.spec.shape == "box":
            side_px = obj.spec.width_m * scale
            elems.append(
                f'<rect x="{cx - side_px / 2:.2f}" y="{cy - side_px / 2:.2f}" width="{side_px:.2f}" height="{side_px:.2f}" fill="{fill}" stroke="#1e293b" stroke-width="0.8"/>'
            )
        else:
            r_px = max(2.5, obj.spec.radius_m * scale)
            elems.append(
                f'<circle cx="{cx:.2f}" cy="{cy:.2f}" r="{r_px:.2f}" fill="{fill}" stroke="#1e293b" stroke-width="0.7"/>'
            )

    # Robot trajectory polyline + start/end footprints
    if trajectory:
        pts = " ".join(f"{sx(float(p['x'])):.2f},{sy(float(p['y'])):.2f}" for p in trajectory)
        elems.append(
            f'<polyline points="{pts}" fill="none" stroke="#facc15" stroke-width="3.0" stroke-linecap="round" stroke-linejoin="round"/>'
        )

        half_px = robot_half_extent_m * scale
        start_p = trajectory[0]
        end_p = trajectory[-1]

        # Start robot footprint (cyan)
        stx, sty = sx(float(start_p["x"])), sy(float(start_p["y"]))
        elems.append(
            f'<rect x="{stx - half_px:.2f}" y="{sty - half_px:.2f}" width="{2 * half_px:.2f}" height="{2 * half_px:.2f}" fill="rgba(56,189,248,0.28)" stroke="#38bdf8" stroke-width="2"/>'
        )
        elems.append(f'<circle cx="{stx:.2f}" cy="{sty:.2f}" r="4" fill="#38bdf8"/>')

        # End robot footprint (red) + heading arrow
        enx, eny = sx(float(end_p["x"])), sy(float(end_p["y"]))
        yaw = float(end_p.get("yaw", 0.0))
        elems.append(
            f'<rect x="{enx - half_px:.2f}" y="{eny - half_px:.2f}" width="{2 * half_px:.2f}" height="{2 * half_px:.2f}" fill="rgba(239,68,68,0.32)" stroke="#ef4444" stroke-width="2"/>'
        )
        hx = enx + math.cos(yaw) * half_px * 0.9
        hy = eny - math.sin(yaw) * half_px * 0.9
        elems.append(
            f'<line x1="{enx:.2f}" y1="{eny:.2f}" x2="{hx:.2f}" y2="{hy:.2f}" stroke="#ffffff" stroke-width="2.5" stroke-linecap="round"/>'
        )
        elems.append(f'<circle cx="{enx:.2f}" cy="{eny:.2f}" r="4" fill="#ef4444"/>')

    # Legend panel on right
    leg_x = margin_left + field_px + 18.0
    leg_y = margin_top + 10.0
    legend_items = [
        ("#9e6e40", "Wood Frame (38x89mm)"),
        ("#facc15", "Robot Trajectory"),
        ("#38bdf8", "Robot Start (500mm)"),
        ("#ef4444", "Robot End (500mm)"),
        ("rgb(242,102,166)", "Red Sakura Bottle"),
        ("rgb(89,140,242)", "Blue Sakura Bottle"),
        ("rgb(242,217,26)", "Herbicide Bottle"),
        ("rgb(140,235,38)", "Weed Bottle"),
        ("rgb(245,219,219)", "Dice (150mm)"),
    ]
    elems.append(
        f'<text x="{leg_x:.1f}" y="{leg_y:.1f}" font-family="sans-serif" font-size="13" font-weight="bold" fill="#0f172a">Legend</text>'
    )
    for idx, (color, label) in enumerate(legend_items):
        iy = leg_y + 22.0 + idx * 24.0
        elems.append(
            f'<rect x="{leg_x:.1f}" y="{iy - 10:.1f}" width="14" height="14" fill="{color}" stroke="#334155" stroke-width="0.7"/>'
        )
        elems.append(
            f'<text x="{leg_x + 22:.1f}" y="{iy + 1:.1f}" font-family="sans-serif" font-size="11" fill="#1e293b">{escape(label)}</text>'
        )

    elems.append("</svg>")
    return "\n".join(elems)


def _render_subplot(
    elems: list[str],
    *,
    title: str,
    y_label: str,
    times: Sequence[float],
    series: Sequence[tuple[str, str, Sequence[float]]],
    x0: float,
    y0: float,
    w: float,
    h: float,
    ref_lines: Sequence[tuple[float, str, str]] = (),
) -> None:
    elems.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{w:.1f}" height="{h:.1f}" fill="#ffffff" stroke="#cbd5e1" stroke-width="1"/>')
    elems.append(f'<text x="{x0 + 8:.1f}" y="{y0 - 8:.1f}" font-family="sans-serif" font-size="13" font-weight="bold" fill="#0f172a">{escape(title)}</text>')

    all_vals = [v for _, _, vals in series for v in vals] + [rv for rv, _, _ in ref_lines]
    if not times or not all_vals:
        elems.append(
            f'<text x="{x0 + w / 2:.1f}" y="{y0 + h / 2:.1f}" text-anchor="middle" font-family="sans-serif" font-size="12" fill="#64748b">No trajectory data</text>'
        )
        return

    t_min, t_max = min(times), max(times)
    if t_max - t_min < 1e-6:
        t_max = t_min + 1.0

    v_min, v_max = min(all_vals), max(all_vals)
    span = v_max - v_min
    pad = max(0.05, span * 0.12)
    v_min -= pad
    v_max += pad

    def px(t: float) -> float:
        return x0 + ((t - t_min) / (t_max - t_min)) * w

    def py(v: float) -> float:
        return y0 + h - ((v - v_min) / (v_max - v_min)) * h

    # Horizontal grid + Y ticks (4 divisions)
    for i in range(5):
        frac = i / 4.0
        val = v_min + frac * (v_max - v_min)
        gy = py(val)
        elems.append(f'<line x1="{x0:.1f}" y1="{gy:.1f}" x2="{x0 + w:.1f}" y2="{gy:.1f}" stroke="#e2e8f0" stroke-width="1"/>')
        elems.append(f'<text x="{x0 - 8:.1f}" y="{gy + 4:.1f}" text-anchor="end" font-family="sans-serif" font-size="10" fill="#475569">{val:.3f}</text>')

    # X ticks (4 divisions)
    for i in range(5):
        frac = i / 4.0
        tv = t_min + frac * (t_max - t_min)
        gx = px(tv)
        elems.append(f'<line x1="{gx:.1f}" y1="{y0:.1f}" x2="{gx:.1f}" y2="{y0 + h:.1f}" stroke="#f1f5f9" stroke-width="1"/>')
        elems.append(f'<text x="{gx:.1f}" y="{y0 + h + 15:.1f}" text-anchor="middle" font-family="sans-serif" font-size="10" fill="#475569">{tv:.1f}s</text>')

    # Reference lines
    for rv, color, _ in ref_lines:
        ry = py(rv)
        elems.append(f'<line x1="{x0:.1f}" y1="{ry:.1f}" x2="{x0 + w:.1f}" y2="{ry:.1f}" stroke="{color}" stroke-width="1.2" stroke-dasharray="5,4"/>')

    # Data polylines
    for idx, (label, color, vals) in enumerate(series):
        pts = " ".join(f"{px(t):.2f},{py(v):.2f}" for t, v in zip(times, vals))
        elems.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="2"/>')
        # Compact top-right legend inside panel
        lx = x0 + w - 110.0
        ly = y0 + 16.0 + idx * 16.0
        elems.append(f'<line x1="{lx:.1f}" y1="{ly - 4:.1f}" x2="{lx + 16:.1f}" y2="{ly - 4:.1f}" stroke="{color}" stroke-width="2.5"/>')
        elems.append(f'<text x="{lx + 22:.1f}" y="{ly:.1f}" font-family="sans-serif" font-size="11" fill="#1e293b">{escape(label)}</text>')

    elems.append(
        f'<text x="{x0 - 46:.1f}" y="{y0 + h / 2:.1f}" text-anchor="middle" font-family="sans-serif" font-size="11" fill="#334155" transform="rotate(-90 {x0 - 46:.1f} {y0 + h / 2:.1f})">{escape(y_label)}</text>'
    )


def render_telemetry_timeseries_svg(
    trajectory: Sequence[Mapping[str, Any]],
    *,
    scenario_name: str = "",
) -> str:
    """Render 3-panel SVG time-series plots: Z height, linear velocity, and RPY attitude."""
    width = 860.0
    height = 700.0
    x0 = 80.0
    plot_w = 740.0
    plot_h = 165.0

    times = [float(p["t"]) for p in trajectory]
    zs = [float(p["z"]) for p in trajectory]
    vxs = [float(p.get("vx", 0.0)) for p in trajectory]
    vys = [float(p.get("vy", 0.0)) for p in trajectory]
    rolls = [math.degrees(float(p.get("roll", 0.0))) for p in trajectory]
    pitches = [math.degrees(float(p.get("pitch", 0.0))) for p in trajectory]
    yaws = [math.degrees(float(p.get("yaw", 0.0))) for p in trajectory]

    elems: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0f}" height="{height:.0f}" viewBox="0 0 {width:.0f} {height:.0f}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        f'<text x="24" y="28" font-family="sans-serif" font-size="18" font-weight="bold" fill="#0f172a">Telemetry Time Series ({escape(scenario_name or "none")})</text>',
    ]

    _render_subplot(
        elems,
        title="1. Robot Z Height (Floor Penetration / Bounce Check)",
        y_label="z [m]",
        times=times,
        series=[("z [m]", "#2563eb", zs)],
        x0=x0,
        y0=65.0,
        w=plot_w,
        h=plot_h,
        ref_lines=[(0.0, "#16a34a", "floor"), (-0.02, "#dc2626", "limit")],
    )
    _render_subplot(
        elems,
        title="2. Linear Velocity (vx, vy)",
        y_label="vel [m/s]",
        times=times,
        series=[("vx [m/s]", "#0ea5e9", vxs), ("vy [m/s]", "#f97316", vys)],
        x0=x0,
        y0=285.0,
        w=plot_w,
        h=plot_h,
        ref_lines=[(0.0, "#94a3b8", "zero")],
    )
    _render_subplot(
        elems,
        title="3. Attitude Angles (Roll, Pitch, Yaw)",
        y_label="angle [deg]",
        times=times,
        series=[
            ("roll [deg]", "#ef4444", rolls),
            ("pitch [deg]", "#10b981", pitches),
            ("yaw [deg]", "#6366f1", yaws),
        ],
        x0=x0,
        y0=505.0,
        w=plot_w,
        h=plot_h,
        ref_lines=[(0.0, "#94a3b8", "zero")],
    )

    elems.append("</svg>")
    return "\n".join(elems)


def generate_report_files(
    input_json: Path,
    output_dir: Path,
    *,
    step_summary_path: Path | None = None,
    include_objects: bool = True,
    robot_model_sdf: Path = DEFAULT_ROBOT_MODEL_SDF,
) -> dict[str, Path]:
    """Read eval_summary.json (if present) and emit Markdown summary + 2 SVG plots."""
    output_dir.mkdir(parents=True, exist_ok=True)

    summary: dict[str, Any]
    if input_json.is_file():
        summary = json.loads(input_json.read_text(encoding="utf-8"))
    else:
        summary = {"scenarios": {}}

    if "robot_specs" not in summary and robot_model_sdf.is_file():
        summary["robot_specs"] = inspect_robot_specs(robot_model_sdf)

    scenarios = summary.get("scenarios", {})
    scenario_name, trajectory = _select_primary_trajectory(
        scenarios if isinstance(scenarios, Mapping) else {}
    )

    md_text = render_markdown_summary(summary)
    md_path = output_dir / "eval_summary.md"
    md_path.write_text(md_text, encoding="utf-8")

    if step_summary_path is not None:
        step_summary_path.parent.mkdir(parents=True, exist_ok=True)
        with step_summary_path.open("a", encoding="utf-8") as fh:
            fh.write(md_text)
            if not md_text.endswith("\n"):
                fh.write("\n")

    field_svg_path = output_dir / "field_trajectory_2d.svg"
    field_svg_path.write_text(
        render_field_2d_svg(
            trajectory,
            scenario_name=scenario_name,
            include_objects=include_objects,
        ),
        encoding="utf-8",
    )

    ts_svg_path = output_dir / "telemetry_timeseries.svg"
    ts_svg_path.write_text(
        render_telemetry_timeseries_svg(trajectory, scenario_name=scenario_name),
        encoding="utf-8",
    )

    return {
        "markdown": md_path,
        "field_2d": field_svg_path,
        "timeseries": ts_svg_path,
    }


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate Markdown summary and SVG plots from headless Gazebo eval JSON."
    )
    parser.add_argument(
        "--input",
        type=Path,
        default=Path("artifacts/eval_summary.json"),
        help="Path to structured evaluation JSON.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("artifacts"),
        help="Directory where Markdown and SVG plots are written.",
    )
    parser.add_argument(
        "--step-summary",
        type=str,
        default="",
        help="Optional path to GitHub Actions $GITHUB_STEP_SUMMARY file.",
    )
    args = parser.parse_args(argv)

    step_path = Path(args.step_summary) if args.step_summary else None
    outputs = generate_report_files(
        input_json=args.input,
        output_dir=args.output_dir,
        step_summary_path=step_path,
    )
    for key, path in outputs.items():
        print(f"Generated {key}: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
