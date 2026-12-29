"""CLI exporter for build123d robot CAD assets: STL, STEP, inertial YAML/Xacro, and SVG.

Usage:
    python3 -m cad.export --output-dir cad/build
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Iterable
import xml.sax.saxutils as saxutils

import build123d as b3d
import yaml

from cad import spec
from cad.assembly import (
    MM_TO_M,
    BoundingBoxMM,
    MassProperties,
    RobotAssembly,
    build_dice_cube_solid,
    build_herbicide_bottle_solid,
    build_robot_assembly,
    compute_link_mass_properties,
    compute_lower_tier_xy_bbox,
    compute_mass_properties,
    herbicide_clamp_hinge_arm_local,
    transform_shape_to_link_frame,
)

# Representative simultaneous deployment pose for human review (STEP + 3-view SVG)
DEPLOYED_OVERVIEW_POSE = spec.RobotPoseConfig(
    name="deployed_overview",
    herbicide_angle_deg=spec.HERBICIDE_RELEASE_ANGLE_DEG,
    herbicide_clamp_open_deg=spec.HERBICIDE_CLAMP_OPEN_ANGLE_DEG,
    sakura_left_slide_mm=spec.SAKURA_SLIDE_STROKE_MAX_MM,
    sakura_left_lift_mm=110.0,
    sakura_right_slide_mm=spec.SAKURA_SLIDE_STROKE_MAX_MM,
    sakura_right_lift_mm=110.0,
    sakura_left_fork_retracted=(True, False, False),
    sakura_right_fork_retracted=(False, True, False),
    dice_lift_mm=spec.DICE_ROTATE_LIFT_MM,
    dice_wrist_roll_deg=45.0,
    dice_clamp_open_mm=0.0,
)


def _scale_shape_to_meters(shape: b3d.Shape) -> b3d.Shape:
    """Scale a millimeter build123d shape into SI meters for URDF/Gazebo STL meshes."""
    return shape.scale(MM_TO_M)


def export_stl_meshes(
    assembly: RobotAssembly,
    meshes_dir: Path,
    tolerance: float = 0.001,
    angular_tolerance: float = 0.2,
) -> dict[str, Path]:
    """Export per-link STL meshes in SI meters (in each URDF link's local coordinate frame)."""
    meshes_dir.mkdir(parents=True, exist_ok=True)
    exported: dict[str, Path] = {}

    # Group non-wheel parts by urdf_link (transformed into each link's local frame)
    link_groups: dict[str, list[b3d.Shape]] = {}
    for p in assembly.parts:
        if p.urdf_link.startswith("wheel_"):
            continue
        local_shape = transform_shape_to_link_frame(p.shape, p.urdf_link, assembly.pose)
        link_groups.setdefault(p.urdf_link, []).append(local_shape)

    for link_name, shapes in sorted(link_groups.items()):
        compound = b3d.Compound(children=shapes)
        scaled = _scale_shape_to_meters(compound)
        stl_path = meshes_dir / f"{link_name}.stl"
        b3d.export_stl(
            scaled,
            str(stl_path),
            tolerance=tolerance,
            angular_tolerance=angular_tolerance,
        )
        exported[link_name] = stl_path

    # Export a single canonical omni wheel centered at origin with Z-axis rotation
    wheel_local = b3d.Cylinder(
        radius=spec.WHEEL_RADIUS_MM * MM_TO_M,
        height=spec.WHEEL_WIDTH_MM * MM_TO_M,
    )
    wheel_stl = meshes_dir / "wheel_omni.stl"
    b3d.export_stl(
        wheel_local,
        str(wheel_stl),
        tolerance=tolerance,
        angular_tolerance=angular_tolerance,
    )
    exported["wheel_omni"] = wheel_stl

    return exported


def export_step_assembly(assembly: RobotAssembly, step_path: Path) -> Path:
    """Export the full robot assembly to a STEP file in millimeters."""
    import copy

    step_path.parent.mkdir(parents=True, exist_ok=True)
    # Attach part labels on shallow copies so caller-owned shapes remain unmodified
    labeled_children = []
    for p in assembly.parts:
        child = copy.copy(p.shape)
        child.label = p.name
        labeled_children.append(child)
    root_compound = b3d.Compound(label=f"harurobo_{assembly.pose.name}", children=labeled_children)
    b3d.export_step(root_compound, str(step_path))
    return step_path


def _mass_props_to_dict(mp: MassProperties) -> dict[str, object]:
    return {
        "mass_kg": round(mp.mass_kg, 6),
        "cog_m": [round(v, 6) for v in mp.cog_m],
        "inertia_kg_m2": {
            "ixx": round(mp.ixx, 8),
            "iyy": round(mp.iyy, 8),
            "izz": round(mp.izz, 8),
            "ixy": round(mp.ixy, 8),
            "ixz": round(mp.ixz, 8),
            "iyz": round(mp.iyz, 8),
        },
        "positive_definite": mp.is_positive_definite(),
    }


def export_inertial_params(
    assembly: RobotAssembly,
    output_dir: Path,
) -> tuple[Path, Path]:
    """Export link-level and total mass/CoG/inertia to YAML and Xacro property files."""
    output_dir.mkdir(parents=True, exist_ok=True)
    total_mp = compute_mass_properties(assembly.parts)
    link_mps = compute_link_mass_properties(assembly)
    bbox = assembly.bounding_box()
    lower_bbox = compute_lower_tier_xy_bbox(assembly)

    # Canonical local wheel inertia (about wheel center, Z rotation axis)
    w_m = spec.MASS_OMNI_WHEEL_KG
    w_r = spec.WHEEL_RADIUS_MM * MM_TO_M
    w_h = spec.WHEEL_WIDTH_MM * MM_TO_M
    w_ixx = w_m * (3.0 * w_r * w_r + w_h * w_h) / 12.0
    w_izz = 0.5 * w_m * w_r * w_r

    data = {
        "pose": assembly.pose.name,
        "units": {
            "length": "m",
            "mass": "kg",
            "inertia": "kg*m^2",
            "bounding_box": "mm",
        },
        "summary": {
            **_mass_props_to_dict(total_mp),
            "bounding_box_mm": {
                "size_x": round(bbox.size_x, 3),
                "size_y": round(bbox.size_y, 3),
                "size_z": round(bbox.size_z, 3),
            },
            "lower_tier_xy_mm": {
                "size_x": round(lower_bbox.size_x, 3),
                "size_y": round(lower_bbox.size_y, 3),
            },
        },
        "wheel_local": {
            "mass_kg": round(w_m, 6),
            "radius_m": round(w_r, 6),
            "width_m": round(w_h, 6),
            "radial_offset_m": round(spec.WHEEL_RADIAL_OFFSET_MM * MM_TO_M, 6),
            "inertia_kg_m2": {
                "ixx": round(w_ixx, 8),
                "iyy": round(w_ixx, 8),
                "izz": round(w_izz, 8),
                "ixy": 0.0,
                "ixz": 0.0,
                "iyz": 0.0,
            },
        },
        "links": {
            name: _mass_props_to_dict(mp)
            for name, mp in sorted(link_mps.items())
        },
    }

    yaml_path = output_dir / "inertial_params.yaml"
    yaml_path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")

    # Generate Xacro properties file for direct xacro:include
    hinge_l_x, hinge_l_y, hinge_l_z = herbicide_clamp_hinge_arm_local("left")
    swing_stowed_pitch_rad = -math.radians(spec.HERBICIDE_STOWED_ANGLE_DEG)
    # URDF axis="0 1 0" positive rotation sweeps +Z -> +X (decreasing elevation angle):
    #   q_swing = rad(STOWED_ANGLE_DEG - elevation_deg)
    swing_lower_rad = math.radians(spec.HERBICIDE_STOWED_ANGLE_DEG - spec.HERBICIDE_SWING_ELEV_MAX_DEG)
    swing_upper_rad = math.radians(spec.HERBICIDE_STOWED_ANGLE_DEG - spec.HERBICIDE_SWING_ELEV_MIN_DEG)
    clamp_hinge_pitch_rad = math.radians(spec.HERBICIDE_PICKUP_ANGLE_DEG)
    clamp_lower_rad = math.radians(spec.HERBICIDE_CLAMP_LOWER_ANGLE_DEG)
    clamp_open_rad = math.radians(spec.HERBICIDE_CLAMP_OPEN_ANGLE_DEG)

    xacro_lines = [
        '<?xml version="1.0"?>',
        "<!-- Auto-generated by cad/export.py from build123d solid geometry. Do not edit manually. -->",
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
        f'  <xacro:property name="cad_total_mass" value="{total_mp.mass_kg:.6f}"/>',
        f'  <xacro:property name="cad_wheel_mass" value="{w_m:.6f}"/>',
        f'  <xacro:property name="cad_wheel_radius" value="{w_r:.6f}"/>',
        f'  <xacro:property name="cad_wheel_width" value="{w_h:.6f}"/>',
        f'  <xacro:property name="cad_wheel_radial_offset" value="{spec.WHEEL_RADIAL_OFFSET_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_wheel_ixx" value="{w_ixx:.8f}"/>',
        f'  <xacro:property name="cad_wheel_iyy" value="{w_ixx:.8f}"/>',
        f'  <xacro:property name="cad_wheel_izz" value="{w_izz:.8f}"/>',
        f'  <xacro:property name="cad_herbicide_pivot_x" value="{spec.HERBICIDE_PIVOT_X_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_pivot_y" value="{spec.HERBICIDE_PIVOT_Y_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_pivot_z" value="{spec.HERBICIDE_PIVOT_Z_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_stowed_pitch_rad" value="{swing_stowed_pitch_rad:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_swing_lower" value="{swing_lower_rad:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_swing_upper" value="{swing_upper_rad:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_clamp_hinge_x" value="{hinge_l_x * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_clamp_hinge_y" value="{hinge_l_y * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_clamp_hinge_z" value="{hinge_l_z * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_clamp_hinge_pitch_rad" value="{clamp_hinge_pitch_rad:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_clamp_lower_rad" value="{clamp_lower_rad:.6f}"/>',
        f'  <xacro:property name="cad_herbicide_clamp_open_rad" value="{clamp_open_rad:.6f}"/>',
        f'  <xacro:property name="cad_sakura_z_stroke" value="{spec.SAKURA_Z_STROKE_MAX_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_sakura_slide_stroke" value="{spec.SAKURA_SLIDE_STROKE_MAX_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_sakura_fork_retract_stroke" value="{spec.SAKURA_FORK_RETRACT_STROKE_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_z_lift_lower" value="{-spec.DICE_Z_STROKE_MAX_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_z_lift_upper" value="0.000000"/>',
        f'  <xacro:property name="cad_dice_wrist_x" value="{spec.DICE_WRIST_OFFSET_X_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_stowed_pivot_z" value="{spec.DICE_STOWED_PIVOT_Z_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_wrist_roll_lower" value="{math.radians(spec.DICE_WRIST_ROLL_MIN_DEG):.6f}"/>',
        f'  <xacro:property name="cad_dice_wrist_roll_upper" value="{math.radians(spec.DICE_WRIST_ROLL_MAX_DEG):.6f}"/>',
        f'  <xacro:property name="cad_dice_clamp_lower" value="{spec.DICE_CLAMP_STROKE_LOWER_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_clamp_upper" value="{spec.DICE_CLAMP_STROKE_UPPER_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_camera_x" value="{spec.DICE_CAMERA_X_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_camera_y" value="{spec.DICE_CAMERA_Y_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_camera_z" value="{spec.DICE_CAMERA_Z_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_dice_camera_pitch_rad" value="{math.radians(spec.DICE_CAMERA_PITCH_DOWN_DEG):.6f}"/>',
        f'  <xacro:property name="cad_odom_wheel_x_x" value="{spec.ODOM_WHEEL_X_POS_MM[0] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_odom_wheel_x_y" value="{spec.ODOM_WHEEL_X_POS_MM[1] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_odom_wheel_x_z" value="{spec.ODOM_WHEEL_X_POS_MM[2] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_odom_wheel_y_x" value="{spec.ODOM_WHEEL_Y_POS_MM[0] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_odom_wheel_y_y" value="{spec.ODOM_WHEEL_Y_POS_MM[1] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_odom_wheel_y_z" value="{spec.ODOM_WHEEL_Y_POS_MM[2] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_imu_x" value="{spec.IMU_POS_MM[0] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_imu_y" value="{spec.IMU_POS_MM[1] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_imu_z" value="{spec.IMU_POS_MM[2] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_lidar_front_x" value="{spec.LIDAR_FRONT_POS_MM[0] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_lidar_front_y" value="{spec.LIDAR_FRONT_POS_MM[1] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_lidar_front_z" value="{spec.LIDAR_FRONT_POS_MM[2] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_lidar_rear_x" value="{spec.LIDAR_REAR_POS_MM[0] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_lidar_rear_y" value="{spec.LIDAR_REAR_POS_MM[1] * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_lidar_rear_z" value="{spec.LIDAR_REAR_POS_MM[2] * MM_TO_M:.6f}"/>',
    ]
    for name, mp in sorted(link_mps.items()):
        if name.startswith("wheel_"):
            continue
        prefix = f"cad_{name}"
        xacro_lines.extend(
            [
                f'  <xacro:property name="{prefix}_mass" value="{mp.mass_kg:.6f}"/>',
                f'  <xacro:property name="{prefix}_cog_x" value="{mp.cog_m[0]:.6f}"/>',
                f'  <xacro:property name="{prefix}_cog_y" value="{mp.cog_m[1]:.6f}"/>',
                f'  <xacro:property name="{prefix}_cog_z" value="{mp.cog_m[2]:.6f}"/>',
                f'  <xacro:property name="{prefix}_ixx" value="{mp.ixx:.8f}"/>',
                f'  <xacro:property name="{prefix}_iyy" value="{mp.iyy:.8f}"/>',
                f'  <xacro:property name="{prefix}_izz" value="{mp.izz:.8f}"/>',
                f'  <xacro:property name="{prefix}_ixy" value="{mp.ixy:.8f}"/>',
                f'  <xacro:property name="{prefix}_ixz" value="{mp.ixz:.8f}"/>',
                f'  <xacro:property name="{prefix}_iyz" value="{mp.iyz:.8f}"/>',
            ]
        )
    xacro_lines.append("</robot>")
    xacro_path = output_dir / "inertial_params.xacro"
    xacro_path.write_text("\n".join(xacro_lines) + "\n", encoding="utf-8")

    return yaml_path, xacro_path


def _rgba_to_css(rgba: tuple[float, float, float, float]) -> str:
    r, g, b, _ = rgba
    return f"rgb({int(r * 255)},{int(g * 255)},{int(b * 255)})"


def export_orthographic_svg(
    assembly: RobotAssembly,
    svg_path: Path,
    title: str | None = None,
) -> Path:
    """Render a clean 3-view orthographic projection (Top XY, Front XZ, Side YZ) as SVG."""
    svg_path.parent.mkdir(parents=True, exist_ok=True)
    bbox = assembly.bounding_box()
    mp = compute_mass_properties(assembly.parts)
    cog_mm = (mp.cog_m[0] * 1000.0, mp.cog_m[1] * 1000.0, mp.cog_m[2] * 1000.0)

    is_stowed = assembly.pose.name == "stowed"
    limit_mm = spec.STOWED_LIMIT_XY_MM if is_stowed else spec.DEPLOYED_LIMIT_XYZ_MM
    limit_z_mm = spec.STOWED_LIMIT_Z_MM if is_stowed else spec.DEPLOYED_LIMIT_XYZ_MM

    # Layout: 3 viewports side-by-side in 1260 x 520 SVG
    width, height = 1260, 520
    panel_size = 340.0
    world_span = 1100.0  # -550..+550 mm (or Z: -50..1050 mm)
    scale = panel_size / world_span

    panels = [
        ("Top View (X-Y)", 50.0, 90.0, "xy"),
        ("Side View (X-Z, +X right)", 460.0, 90.0, "xz"),
        ("Front View (Y-Z, +Y right)", 870.0, 90.0, "yz"),
    ]

    def map_xy(x: float, y: float, ox: float, oy: float) -> tuple[float, float]:
        return ox + (x + world_span / 2.0) * scale, oy + (world_span / 2.0 - y) * scale

    def map_xz(x: float, z: float, ox: float, oy: float) -> tuple[float, float]:
        return ox + (x + world_span / 2.0) * scale, oy + panel_size - (z + 50.0) * scale

    def map_yz(y: float, z: float, ox: float, oy: float) -> tuple[float, float]:
        return ox + (y + world_span / 2.0) * scale, oy + panel_size - (z + 50.0) * scale

    header_title = title or f"Harurobo 2027 CAD — {assembly.pose.name}"
    subtitle = (
        f"BBox: {bbox.size_x:.1f} x {bbox.size_y:.1f} x {bbox.size_z:.1f} mm | "
        f"Mass: {mp.mass_kg:.2f} kg (limit {spec.MAX_ROBOT_MASS_KG:.0f} kg) | "
        f"CoG: ({cog_mm[0]:.1f}, {cog_mm[1]:.1f}, {cog_mm[2]:.1f}) mm"
    )

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        f'<text x="30" y="34" font-family="monospace" font-size="18" font-weight="bold" fill="#0f172a">{saxutils.escape(header_title)}</text>',
        f'<text x="30" y="58" font-family="monospace" font-size="12" fill="#334155">{saxutils.escape(subtitle)}</text>',
    ]

    for label, ox, oy, mode in panels:
        lines.append(
            f'<rect x="{ox:.1f}" y="{oy:.1f}" width="{panel_size:.1f}" height="{panel_size:.1f}" '
            f'fill="#ffffff" stroke="#cbd5e1" stroke-width="1.2"/>'
        )
        lines.append(
            f'<text x="{ox + panel_size / 2.0:.1f}" y="{oy - 10:.1f}" text-anchor="middle" '
            f'font-family="monospace" font-size="13" font-weight="bold" fill="#1e293b">{saxutils.escape(label)}</text>'
        )

        # Draw reference limit envelopes
        if mode == "xy":
            # Outer rulebook limit (700 or 1000 mm square)
            lx0, ly0 = map_xy(-limit_mm / 2.0, limit_mm / 2.0, ox, oy)
            lw = limit_mm * scale
            lines.append(
                f'<rect x="{lx0:.1f}" y="{ly0:.1f}" width="{lw:.1f}" height="{lw:.1f}" '
                f'fill="none" stroke="#ef4444" stroke-width="1.2" stroke-dasharray="6,4"/>'
            )
            # Lower-tier 480x480 mm reference
            bx0, by0 = map_xy(-spec.LOWER_TIER_LIMIT_XY_MM / 2.0, spec.LOWER_TIER_LIMIT_XY_MM / 2.0, ox, oy)
            bw = spec.LOWER_TIER_LIMIT_XY_MM * scale
            lines.append(
                f'<rect x="{bx0:.1f}" y="{by0:.1f}" width="{bw:.1f}" height="{bw:.1f}" '
                f'fill="none" stroke="#3b82f6" stroke-width="1.0" stroke-dasharray="4,3"/>'
            )
        else:
            # Floor line z=0
            fx0, fy0 = map_xz(-world_span / 2.0, 0.0, ox, oy)
            fx1, _ = map_xz(world_span / 2.0, 0.0, ox, oy)
            lines.append(f'<line x1="{fx0:.1f}" y1="{fy0:.1f}" x2="{fx1:.1f}" y2="{fy0:.1f}" stroke="#0f172a" stroke-width="1.5"/>')
            # z = 110 mm tier boundary
            _, ty = map_xz(0.0, spec.LOWER_TIER_Z_MAX_MM, ox, oy)
            lines.append(
                f'<line x1="{fx0:.1f}" y1="{ty:.1f}" x2="{fx1:.1f}" y2="{ty:.1f}" '
                f'stroke="#3b82f6" stroke-width="1.0" stroke-dasharray="4,3"/>'
            )
            # Rulebook limit rectangle
            rx0, ry0 = map_xz(-limit_mm / 2.0, limit_z_mm, ox, oy)
            rw = limit_mm * scale
            rh = limit_z_mm * scale
            lines.append(
                f'<rect x="{rx0:.1f}" y="{ry0:.1f}" width="{rw:.1f}" height="{rh:.1f}" '
                f'fill="none" stroke="#ef4444" stroke-width="1.2" stroke-dasharray="6,4"/>'
            )

        # Draw each part's true 3D edge projection (avoids inflated AABB boxes on angled arms/wheels)
        for part in assembly.parts:
            stroke = _rgba_to_css(part.rgba)
            stroke_w = 1.25 if part.group == "herbicide" else 0.95
            for edge in part.shape.edges():
                pts_3d = _sample_edge_3d(edge, samples=8)
                if len(pts_3d) < 2:
                    continue
                if mode == "xy":
                    proj = [map_xy(px, py, ox, oy) for px, py, _ in pts_3d]
                elif mode == "xz":
                    proj = [map_xz(px, pz, ox, oy) for px, _, pz in pts_3d]
                else:
                    proj = [map_yz(py, pz, ox, oy) for _, py, pz in pts_3d]
                coords = " ".join(f"{sx:.1f},{sy:.1f}" for sx, sy in proj)
                lines.append(
                    f'<polyline points="{coords}" fill="none" stroke="{stroke}" '
                    f'stroke-width="{stroke_w:.2f}" stroke-opacity="0.88"/>'
                )

        # CoG marker
        if mode == "xy":
            gx, gy = map_xy(cog_mm[0], cog_mm[1], ox, oy)
        elif mode == "xz":
            gx, gy = map_xz(cog_mm[0], cog_mm[2], ox, oy)
        else:
            gx, gy = map_yz(cog_mm[1], cog_mm[2], ox, oy)
        lines.append(f'<circle cx="{gx:.1f}" cy="{gy:.1f}" r="4.5" fill="#facc15" stroke="#0f172a" stroke-width="1.3"/>')
        lines.append(f'<line x1="{gx - 7:.1f}" y1="{gy:.1f}" x2="{gx + 7:.1f}" y2="{gy:.1f}" stroke="#0f172a" stroke-width="1.1"/>')
        lines.append(f'<line x1="{gx:.1f}" y1="{gy - 7:.1f}" x2="{gx:.1f}" y2="{gy + 7:.1f}" stroke="#0f172a" stroke-width="1.1"/>')

    # Legend at bottom
    legend_items = [
        ("Lower/Upper Frame", (0.38, 0.42, 0.46, 1.0)),
        ("Electronics Bay", (0.15, 0.55, 0.85, 1.0)),
        ("Omni Wheels", (0.16, 0.16, 0.18, 1.0)),
        ("Herbicide Arm (+X)", (0.92, 0.45, 0.12, 1.0)),
        ("Sakura Hands (+/-Y)", (0.94, 0.42, 0.66, 1.0)),
        ("Dice Rotator (-X)", (0.24, 0.72, 0.52, 1.0)),
    ]
    lx = 50.0
    ly = 468.0
    for text, rgba in legend_items:
        lines.append(
            f'<rect x="{lx:.1f}" y="{ly - 10:.1f}" width="14" height="14" fill="{_rgba_to_css(rgba)}" stroke="#1e293b" stroke-width="0.8"/>'
        )
        lines.append(
            f'<text x="{lx + 20:.1f}" y="{ly + 1:.1f}" font-family="monospace" font-size="11" fill="#1e293b">{saxutils.escape(text)}</text>'
        )
        lx += 195.0

    lines.append(
        '<text x="50" y="498" font-family="monospace" font-size="11" fill="#475569">'
        'Dashed Red: Rulebook Limit (700mm stowed / 1000mm deployed) | '
        'Dashed Blue: Lower-Tier Budget (480mm XY, z=110mm) | Yellow Crosshair: CoG'
        "</text>"
    )
    lines.append("</svg>")

    svg_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return svg_path


def _sample_edge_3d(edge: b3d.Edge, samples: int = 10) -> list[tuple[float, float, float]]:
    """Sample points along a build123d Edge in 3D (X, Y, Z) mm coordinates."""
    if edge.geom_type == b3d.GeomType.LINE:
        v0, v1 = edge.start_point(), edge.end_point()
        return [
            (float(v0.X), float(v0.Y), float(v0.Z)),
            (float(v1.X), float(v1.Y), float(v1.Z)),
        ]
    pts: list[tuple[float, float, float]] = []
    for i in range(samples + 1):
        p = edge.position_at(i / samples)
        pts.append((float(p.X), float(p.Y), float(p.Z)))
    return pts


def _sample_edge_xz(edge: b3d.Edge, samples: int = 10) -> list[tuple[float, float]]:
    """Sample points along a build123d Edge and project to (X, Z) mm coordinates."""
    return [(x, z) for x, _, z in _sample_edge_3d(edge, samples=samples)]


def export_herbicide_side_svg(
    assembly: RobotAssembly,
    svg_path: Path,
    title: str | None = None,
) -> Path:
    """Render an exact X-Z side-view projection of the robot with seated 3-tier herbicide bottle."""
    svg_path.parent.mkdir(parents=True, exist_ok=True)
    bottle = build_herbicide_bottle_solid(assembly.pose.herbicide_angle_deg)

    # Viewport covering X in [-320, +480] mm (800 mm), Z in [-30, +690] mm (720 mm)
    width, height = 900, 780
    margin_x, margin_y = 60.0, 80.0
    plot_w, plot_h = 780.0, 620.0
    x_min, x_max = -320.0, 480.0
    z_min, z_max = -30.0, 690.0
    scale = min(plot_w / (x_max - x_min), plot_h / (z_max - z_min))

    def map_xz(x: float, z: float) -> tuple[float, float]:
        return margin_x + (x - x_min) * scale, margin_y + (z_max - z) * scale

    header = title or f"Herbicide Mechanism Side View (X-Z) — {assembly.pose.name}"
    subtitle = (
        f"Elevation: {assembly.pose.herbicide_angle_deg:+.1f} deg | "
        f"Clamp open: {assembly.pose.herbicide_clamp_open_deg:.1f} deg | "
        f"Neck-hook U-groove: 30 mm slot (z=186..194 mm)"
    )

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        f'<text x="30" y="34" font-family="monospace" font-size="17" font-weight="bold" fill="#0f172a">{saxutils.escape(header)}</text>',
        f'<text x="30" y="56" font-family="monospace" font-size="12" fill="#334155">{saxutils.escape(subtitle)}</text>',
        f'<rect x="{margin_x:.1f}" y="{margin_y:.1f}" width="{(x_max - x_min) * scale:.1f}" '
        f'height="{(z_max - z_min) * scale:.1f}" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.2"/>',
    ]

    # Floor (z = 0) and lower-tier boundary (z = 110 mm)
    fx0, fy0 = map_xz(x_min, 0.0)
    fx1, _ = map_xz(x_max, 0.0)
    lines.append(f'<line x1="{fx0:.1f}" y1="{fy0:.1f}" x2="{fx1:.1f}" y2="{fy0:.1f}" stroke="#0f172a" stroke-width="1.6"/>')
    _, ty = map_xz(0.0, spec.LOWER_TIER_Z_MAX_MM)
    lines.append(
        f'<line x1="{fx0:.1f}" y1="{ty:.1f}" x2="{fx1:.1f}" y2="{ty:.1f}" '
        f'stroke="#3b82f6" stroke-width="1.1" stroke-dasharray="5,4"/>'
    )

    # Render non-herbicide robot parts lightly as context, then herbicide mechanism, then 3-tier bottle
    def _emit_wireframe(shape: b3d.Shape, stroke: str, stroke_width: float, opacity: float) -> None:
        for edge in shape.edges():
            pts = _sample_edge_xz(edge)
            if len(pts) < 2:
                continue
            coords = " ".join(f"{map_xz(px, pz)[0]:.1f},{map_xz(px, pz)[1]:.1f}" for px, pz in pts)
            lines.append(
                f'<polyline points="{coords}" fill="none" stroke="{stroke}" '
                f'stroke-width="{stroke_width:.2f}" stroke-opacity="{opacity:.2f}"/>'
            )

    for part in assembly.parts:
        if part.group == "herbicide":
            continue
        _emit_wireframe(part.shape, "#94a3b8", 0.7, 0.45)

    herbicide_styles = {
        "herbicide_mount_tower": ("#475569", 1.1, 0.85),
        "herbicide_mount_bearings": ("#64748b", 1.0, 0.85),
        "herbicide_swing_motor": ("#334155", 1.1, 0.90),
        "herbicide_swing_arm": ("#c2410c", 1.4, 0.95),
        "herbicide_cradle": ("#ea580c", 1.7, 1.00),
        "herbicide_clamp_servo": ("#475569", 1.0, 0.85),
        "herbicide_clamp_left": ("#d97706", 1.5, 0.95),
        "herbicide_clamp_right": ("#f59e0b", 1.3, 0.90),
    }
    for part in assembly.parts_by_group("herbicide"):
        stroke, sw, op = herbicide_styles.get(part.name, ("#ea580c", 1.3, 0.95))
        _emit_wireframe(part.shape, stroke, sw, op)

    # Seated 3-tier herbicide bottle highlighted in cyan/teal
    _emit_wireframe(bottle, "#0284c7", 1.8, 1.0)

    # Swing pivot marker
    px_svg, pz_svg = map_xz(spec.HERBICIDE_PIVOT_X_MM, spec.HERBICIDE_PIVOT_Z_MM)
    lines.append(f'<circle cx="{px_svg:.1f}" cy="{pz_svg:.1f}" r="5" fill="#ef4444" stroke="#0f172a" stroke-width="1.2"/>')

    # Legend
    lines.append(
        f'<text x="60" y="{height - 32}" font-family="monospace" font-size="11" fill="#334155">'
        "Orange: Swing Arm &amp; Neck-Hook Cradle | Amber: Clamp Jaws | "
        "Blue: 3-Tier Herbicide Bottle | Red Dot: Swing Pivot (200, 400) | Dashed Blue: z=110 mm"
        "</text>"
    )
    lines.append("</svg>")
    svg_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return svg_path


def export_dice_inspection_svg(
    assembly: RobotAssembly,
    svg_path: Path,
    title: str | None = None,
) -> Path:
    """Render side (X-Z) and rear (Y-Z) inspection projections with the 150 mm dice cube."""
    svg_path.parent.mkdir(parents=True, exist_ok=True)
    dice_cube = build_dice_cube_solid(
        lift_mm=assembly.pose.dice_lift_mm,
        wrist_roll_deg=assembly.pose.dice_wrist_roll_deg,
    )
    pivot_z = spec.DICE_STOWED_PIVOT_Z_MM - assembly.pose.dice_lift_mm
    inner_width = spec.DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM + 2.0 * assembly.pose.dice_clamp_open_mm
    cube_bb = dice_cube.bounding_box()

    width, height = 1120, 620
    panel_w, panel_h = 470.0, 440.0
    z_min, z_max = -25.0, 415.0  # 440 mm span -> 1.0 px/mm
    x_min, x_max = -460.0, 10.0  # 470 mm span -> 1.0 px/mm
    y_min, y_max = -235.0, 235.0  # 470 mm span -> 1.0 px/mm
    scale = min(panel_w / (x_max - x_min), panel_h / (z_max - z_min))

    left_ox, oy = 55.0, 92.0
    right_ox = 595.0

    def map_xz(x: float, z: float) -> tuple[float, float]:
        return left_ox + (x - x_min) * scale, oy + (z_max - z) * scale

    def map_yz(y: float, z: float) -> tuple[float, float]:
        # Rear view looking from -X toward +X: +Y is left, -Y is right (or standard +Y right)
        return right_ox + (y - y_min) * scale, oy + (z_max - z) * scale

    header = title or f"Dice 3-Axis Wrist-Roll Inspection — {assembly.pose.name}"
    subtitle = (
        f"Pivot Z: {pivot_z:.1f} mm | Roll: {assembly.pose.dice_wrist_roll_deg:+.1f} deg | "
        f"Clamp inner width: {inner_width:.1f} mm | "
        f"Dice Z_min: {float(cube_bb.min.Z):.1f} mm"
    )

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        f'<text x="30" y="34" font-family="monospace" font-size="17" font-weight="bold" fill="#0f172a">{saxutils.escape(header)}</text>',
        f'<text x="30" y="56" font-family="monospace" font-size="12" fill="#334155">{saxutils.escape(subtitle)}</text>',
    ]

    for ox, panel_title in (
        (left_ox, "Side View (X-Z, -X Rear on Left)"),
        (right_ox, "Rear View (Y-Z, X-Axis Roll Plane)"),
    ):
        lines.append(
            f'<rect x="{ox:.1f}" y="{oy:.1f}" width="{panel_w:.1f}" height="{panel_h:.1f}" '
            f'fill="#ffffff" stroke="#cbd5e1" stroke-width="1.2"/>'
        )
        lines.append(
            f'<text x="{ox + panel_w / 2.0:.1f}" y="{oy - 10:.1f}" text-anchor="middle" '
            f'font-family="monospace" font-size="13" font-weight="bold" fill="#1e293b">{saxutils.escape(panel_title)}</text>'
        )
        # Floor line z = 0
        _, fy0 = map_xz(0.0, 0.0)
        lines.append(f'<line x1="{ox:.1f}" y1="{fy0:.1f}" x2="{ox + panel_w:.1f}" y2="{fy0:.1f}" stroke="#0f172a" stroke-width="1.6"/>')
        # 20 mm minimum rotation floor clearance reference
        _, cy20 = map_xz(0.0, spec.DICE_ROTATE_FLOOR_CLEARANCE_MIN_MM)
        lines.append(
            f'<line x1="{ox:.1f}" y1="{cy20:.1f}" x2="{ox + panel_w:.1f}" y2="{cy20:.1f}" '
            f'stroke="#f59e0b" stroke-width="1.0" stroke-dasharray="4,3"/>'
        )
        # z = 110 mm lower-tier boundary
        _, ty110 = map_xz(0.0, spec.LOWER_TIER_Z_MAX_MM)
        lines.append(
            f'<line x1="{ox:.1f}" y1="{ty110:.1f}" x2="{ox + panel_w:.1f}" y2="{ty110:.1f}" '
            f'stroke="#3b82f6" stroke-width="1.0" stroke-dasharray="5,4"/>'
        )

    def _emit_both(shape: b3d.Shape, stroke: str, sw: float, op: float, clip_rear: bool = False) -> None:
        for edge in shape.edges():
            pts_3d = _sample_edge_3d(edge, samples=8)
            if len(pts_3d) < 2:
                continue
            # Side X-Z panel (skip edges completely outside panel X range)
            if any(x_min <= px <= x_max for px, _, _ in pts_3d):
                coords_xz = " ".join(f"{map_xz(px, pz)[0]:.1f},{map_xz(px, pz)[1]:.1f}" for px, _, pz in pts_3d)
                lines.append(
                    f'<polyline points="{coords_xz}" fill="none" stroke="{stroke}" '
                    f'stroke-width="{sw:.2f}" stroke-opacity="{op:.2f}"/>'
                )
            # Rear Y-Z panel (optionally restrict to rear subassemblies for readability)
            if not clip_rear or any(px <= -160.0 for px, _, _ in pts_3d):
                if any(y_min <= py <= y_max for _, py, _ in pts_3d):
                    coords_yz = " ".join(f"{map_yz(py, pz)[0]:.1f},{map_yz(py, pz)[1]:.1f}" for _, py, pz in pts_3d)
                    lines.append(
                        f'<polyline points="{coords_yz}" fill="none" stroke="{stroke}" '
                        f'stroke-width="{sw:.2f}" stroke-opacity="{op:.2f}"/>'
                    )

    for part in assembly.parts:
        if part.group == "dice_rotator":
            continue
        _emit_both(part.shape, "#94a3b8", 0.65, 0.35, clip_rear=True)

    dice_styles = {
        "dice_tower": ("#334155", 1.15, 0.85),
        "dice_lift_motor": ("#475569", 1.0, 0.80),
        "dice_camera_mount": ("#1e293b", 1.4, 0.95),
        "dice_lift_carriage": ("#0f766e", 1.25, 0.90),
        "dice_roll_motor": ("#475569", 1.0, 0.85),
        "dice_wrist_bar": ("#059669", 1.45, 0.95),
        "dice_clamp_servo": ("#334155", 1.0, 0.85),
        "dice_clamp_left": ("#10b981", 1.7, 1.0),
        "dice_clamp_right": ("#047857", 1.7, 1.0),
    }
    for part in assembly.parts_by_group("dice_rotator"):
        stroke, sw, op = dice_styles.get(part.name, ("#059669", 1.4, 0.95))
        _emit_both(part.shape, stroke, sw, op, clip_rear=False)

    # 150 mm sponge dice cube highlighted in crimson/red
    _emit_both(dice_cube, "#dc2626", 1.9, 1.0, clip_rear=False)

    # Roll axis centerline markers
    rx_s, rz_s = map_xz(spec.DICE_WRIST_OFFSET_X_MM, pivot_z)
    lines.append(f'<circle cx="{rx_s:.1f}" cy="{rz_s:.1f}" r="4.5" fill="#ef4444" stroke="#0f172a" stroke-width="1.2"/>')
    ry_r, rz_r = map_yz(0.0, pivot_z)
    lines.append(f'<circle cx="{ry_r:.1f}" cy="{rz_r:.1f}" r="4.5" fill="#ef4444" stroke="#0f172a" stroke-width="1.2"/>')

    # Camera downward sightline in side view
    cam_x0, cam_z0 = map_xz(spec.DICE_CAMERA_X_MM, spec.DICE_CAMERA_Z_MM)
    sight_len = 220.0
    pitch_rad = math.radians(spec.DICE_CAMERA_PITCH_DOWN_DEG)
    cam_x1, cam_z1 = map_xz(
        spec.DICE_CAMERA_X_MM - sight_len * math.cos(pitch_rad),
        spec.DICE_CAMERA_Z_MM - sight_len * math.sin(pitch_rad),
    )
    lines.append(
        f'<line x1="{cam_x0:.1f}" y1="{cam_z0:.1f}" x2="{cam_x1:.1f}" y2="{cam_z1:.1f}" '
        f'stroke="#6366f1" stroke-width="1.2" stroke-dasharray="6,4"/>'
    )

    lines.append(
        f'<text x="55" y="{height - 32}" font-family="monospace" font-size="11" fill="#334155">'
        "Green: 3-Axis Dice Wrist-Roll &amp; Paddles | Red: 150 mm Dice Cube | "
        "Dashed Indigo: Camera Sightline | Dashed Amber: z=20 mm | Dashed Blue: z=110 mm"
        "</text>"
    )
    lines.append("</svg>")
    svg_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return svg_path


def export_all(output_dir: Path) -> dict[str, Path]:
    """Run full CAD export pipeline: STL meshes, STEP assemblies, inertial YAML/Xacro, SVGs."""
    output_dir.mkdir(parents=True, exist_ok=True)
    stowed = build_robot_assembly("stowed")
    deployed = build_robot_assembly(DEPLOYED_OVERVIEW_POSE)
    pickup = build_robot_assembly("herbicide_pickup")
    windup = build_robot_assembly("herbicide_windup")
    dice_grasp = build_robot_assembly("dice_grasp_closed")
    dice_rot45 = build_robot_assembly("dice_rotate_45")

    outputs: dict[str, Path] = {}
    stl_map = export_stl_meshes(stowed, output_dir / "meshes")
    for k, v in stl_map.items():
        outputs[f"stl_{k}"] = v

    outputs["step_stowed"] = export_step_assembly(stowed, output_dir / "robot_stowed.step")
    outputs["step_deployed"] = export_step_assembly(deployed, output_dir / "robot_deployed.step")

    yaml_path, xacro_path = export_inertial_params(stowed, output_dir)
    outputs["inertial_yaml"] = yaml_path
    outputs["inertial_xacro"] = xacro_path

    outputs["svg_stowed"] = export_orthographic_svg(
        stowed, output_dir / "orthographic_stowed.svg", title="Harurobo 2027 CAD — Stowed (Initial <= 700 mm)"
    )
    outputs["svg_deployed"] = export_orthographic_svg(
        deployed, output_dir / "orthographic_deployed.svg", title="Harurobo 2027 CAD — Deployed (All 3 Mechanisms <= 1000 mm)"
    )
    outputs["svg_herbicide_pickup"] = export_herbicide_side_svg(
        pickup,
        output_dir / "herbicide_pickup_with_bottle.svg",
        title="Herbicide Pickup (Clamp Closed) with Seated 3-Tier Bottle",
    )
    outputs["svg_herbicide_windup"] = export_herbicide_side_svg(
        windup,
        output_dir / "herbicide_windup_with_bottle.svg",
        title="Herbicide Windup (Clamp Pre-Opened) with Seated 3-Tier Bottle",
    )
    outputs["svg_dice_grasp"] = export_dice_inspection_svg(
        dice_grasp,
        output_dir / "dice_grasp_with_cube.svg",
        title="Dice Grasp (Nominal Closed 151 mm, z=75 mm) with 150 mm Cube",
    )
    outputs["svg_dice_rotate_45deg"] = export_dice_inspection_svg(
        dice_rot45,
        output_dir / "dice_rotate_45deg_with_cube.svg",
        title="Dice Lift & Rotate (45 deg, z=145 mm) with 150 mm Cube",
    )
    return outputs


def main(argv: Iterable[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Export Harurobo 2027 build123d CAD assets.")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("cad/build"),
        help="Target output directory (default: cad/build)",
    )
    args = parser.parse_args(list(argv) if argv is not None else None)
    outputs = export_all(args.output_dir)
    for key, path in sorted(outputs.items()):
        print(f"Exported {key}: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
