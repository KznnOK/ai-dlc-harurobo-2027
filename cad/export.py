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
    dice_deploy_angle_deg=0.0,
    dice_lift_mm=95.0,
    dice_wrist_roll_deg=45.0,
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
    step_path.parent.mkdir(parents=True, exist_ok=True)
    # Attach part labels so CAD viewers (FreeCAD, Fusion, etc.) display readable names
    labeled_children = []
    for p in assembly.parts:
        child = p.shape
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
        f'  <xacro:property name="cad_herbicide_clamp_open_rad" value="{clamp_open_rad:.6f}"/>',
        f'  <xacro:property name="cad_sakura_z_stroke" value="{spec.SAKURA_Z_STROKE_MAX_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_sakura_slide_stroke" value="{spec.SAKURA_SLIDE_STROKE_MAX_MM * MM_TO_M:.6f}"/>',
        f'  <xacro:property name="cad_sakura_fork_retract_stroke" value="{spec.SAKURA_FORK_RETRACT_STROKE_MM * MM_TO_M:.6f}"/>',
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

        # Draw each part solid's projected bounding rectangle
        for part in assembly.parts:
            fill = _rgba_to_css(part.rgba)
            for solid in part.shape.solids():
                bb = solid.bounding_box()
                if mode == "xy":
                    x0, y0 = map_xy(float(bb.min.X), float(bb.max.Y), ox, oy)
                    x1, y1 = map_xy(float(bb.max.X), float(bb.min.Y), ox, oy)
                elif mode == "xz":
                    x0, y0 = map_xz(float(bb.min.X), float(bb.max.Z), ox, oy)
                    x1, y1 = map_xz(float(bb.max.X), float(bb.min.Z), ox, oy)
                else:
                    x0, y0 = map_yz(float(bb.min.Y), float(bb.max.Z), ox, oy)
                    x1, y1 = map_yz(float(bb.max.Y), float(bb.min.Z), ox, oy)
                rw = max(1.0, abs(x1 - x0))
                rh = max(1.0, abs(y1 - y0))
                lines.append(
                    f'<rect x="{min(x0, x1):.1f}" y="{min(y0, y1):.1f}" width="{rw:.1f}" height="{rh:.1f}" '
                    f'fill="{fill}" fill-opacity="0.72" stroke="#1e293b" stroke-width="0.7"/>'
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


def export_all(output_dir: Path) -> dict[str, Path]:
    """Run full CAD export pipeline: STL meshes, STEP assemblies, inertial YAML/Xacro, SVGs."""
    output_dir.mkdir(parents=True, exist_ok=True)
    stowed = build_robot_assembly("stowed")
    deployed = build_robot_assembly(DEPLOYED_OVERVIEW_POSE)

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
