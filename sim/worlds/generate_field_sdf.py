"""Generate official-rulebook parametric SDF world files from `sim/worlds/field_map.py`.

Replaces the legacy `field.stl` mesh with exact `<box>` primitives matching
Official Rulebook v1.0.0 Fig. 1 / Fig. 4:
- 7.000 m x 7.000 m green linoleum floor with top surface at Z = 0.000 m
- 38 mm x 89 mm wood frames (outer 4 sides, Area 1 center divider, Common Zones 1-12 ladder)
- Flat 50 mm white line tapes and 19 mm red/blue start-zone vinyl tapes (visual only)
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim.worlds.field_map import (  # noqa: E402
    AREA1_Y_MAX,
    BLUE_DICE_SQUARE,
    BLUE_START_ZONE,
    CENTER_WOOD_MAX_X,
    CENTER_WOOD_MIN_X,
    COMMON_ZONE_PITCH_M,
    COMMON_ZONE_RAIL_LEFT_MIN_X,
    COMMON_ZONE_RAIL_RIGHT_MAX_X,
    COMMON_ZONE_START_Y,
    COMMON_ZONE_X_MAX,
    COMMON_ZONE_X_MIN,
    COURT_INNER_MAX_M,
    COURT_INNER_MIN_M,
    FIELD_SIZE_M,
    FLOOR_THICKNESS_M,
    RED_DICE_SQUARE,
    RED_DICE_ZONE,
    RED_HERBICIDE_ZONE,
    RED_SAKURA_ZONE,
    RED_SPAWN_XY,
    RED_START_ZONE,
    START_TAPE_WIDTH_M,
    WHITE_LINE_WIDTH_M,
    WOOD_HEIGHT_M,
    WOOD_WIDTH_M,
)
from sim.worlds.objects_spec import (  # noqa: E402
    ObjectPlacement,
    build_initial_placements,
)

WOOD_RGBA = "0.62 0.43 0.25 1"
FLOOR_RGBA = "0.14 0.52 0.20 1"
WHITE_RGBA = "0.95 0.95 0.95 1"
RED_TAPE_RGBA = "0.85 0.15 0.15 1"
BLUE_TAPE_RGBA = "0.15 0.30 0.85 1"


@dataclass(frozen=True)
class BoxSpec:
    """Axis-aligned box geometry in Gazebo world frame."""

    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float
    rgba: str
    collidable: bool = True

    @property
    def center(self) -> tuple[float, float, float]:
        return (
            (self.x_min + self.x_max) / 2.0,
            (self.y_min + self.y_max) / 2.0,
            (self.z_min + self.z_max) / 2.0,
        )

    @property
    def size(self) -> tuple[float, float, float]:
        return (
            self.x_max - self.x_min,
            self.y_max - self.y_min,
            self.z_max - self.z_min,
        )


def build_wood_frame_boxes() -> list[BoxSpec]:
    """Return all collidable 38mm x 89mm wood frame boxes per official Fig. 4."""
    w = WOOD_WIDTH_M
    h = WOOD_HEIGHT_M
    L = FIELD_SIZE_M
    boxes: list[BoxSpec] = [
        # Outer perimeter 4 walls
        BoxSpec("wall_south", 0.0, L, 0.0, w, 0.0, h, WOOD_RGBA),
        BoxSpec("wall_north", 0.0, L, L - w, L, 0.0, h, WOOD_RGBA),
        BoxSpec("wall_west", 0.0, w, w, L - w, 0.0, h, WOOD_RGBA),
        BoxSpec("wall_east", L - w, L, w, L - w, 0.0, h, WOOD_RGBA),
        # Center Area 1 red/blue divider (connects south wall to Common Zone 1 bottom frame)
        BoxSpec(
            "wall_center_area1",
            CENTER_WOOD_MIN_X,
            CENTER_WOOD_MAX_X,
            w,
            COMMON_ZONE_START_Y - w,
            0.0,
            h,
            WOOD_RGBA,
        ),
        # Common Zones 1..12 left and right continuous rails
        BoxSpec(
            "common_rail_left",
            COMMON_ZONE_RAIL_LEFT_MIN_X,
            COMMON_ZONE_X_MIN,
            COMMON_ZONE_START_Y - w,
            L - w,
            0.0,
            h,
            WOOD_RGBA,
        ),
        BoxSpec(
            "common_rail_right",
            COMMON_ZONE_X_MAX,
            COMMON_ZONE_RAIL_RIGHT_MAX_X,
            COMMON_ZONE_START_Y - w,
            L - w,
            0.0,
            h,
            WOOD_RGBA,
        ),
    ]

    # 12 horizontal wood rungs: bottom of zone 1 + 11 dividers between zones 1..12
    for idx in range(12):
        y_top = COMMON_ZONE_START_Y + idx * COMMON_ZONE_PITCH_M
        y_bot = y_top - w
        boxes.append(
            BoxSpec(
                f"common_rung_{idx + 1}",
                COMMON_ZONE_X_MIN,
                COMMON_ZONE_X_MAX,
                y_bot,
                y_top,
                0.0,
                h,
                WOOD_RGBA,
            )
        )

    # Interior Area 1/2 divider, Area 2 slalom baffles, and Weed zone dividers (Fig. 4)
    # Defined on Red court (X < 3.5m) and mirrored symmetrically to Blue court (X > 3.5m)
    red_interior = [
        # Area 1 / Area 2 horizontal wood divider above Red Start Zone (preserves exact 700x700mm start zone!)
        BoxSpec("red_area1_divider", w, 1.638, AREA1_Y_MAX, AREA1_Y_MAX + w, 0.0, h, WOOD_RGBA),
        # Slalom vertical spine (1100mm south opening 0.776..1.876, 1100mm north opening 5.862..6.962)
        BoxSpec("red_slalom_vertical", 1.600, 1.638, 1.876, 5.862, 0.0, h, WOOD_RGBA),
        # Top horizontal bar connecting west outer wall to slalom spine (below Herbicide zone)
        BoxSpec("red_slalom_top_bar", w, 1.600, 5.824, 5.862, 0.0, h, WOOD_RGBA),
        # 3 alternating 500mm slalom baffles (Fig. 4: 1000mm / 1000mm / 1100mm vertical spacing)
        BoxSpec("red_slalom_baffle_low", w, 0.538, 2.610, 2.648, 0.0, h, WOOD_RGBA),
        BoxSpec("red_slalom_baffle_mid", 1.100, 1.600, 3.648, 3.686, 0.0, h, WOOD_RGBA),
        BoxSpec("red_slalom_baffle_high", w, 0.538, 4.686, 4.724, 0.0, h, WOOD_RGBA),
        # Weed zone horizontal dividers extending from Common Zone left rail (X=3.050..3.312)
        BoxSpec("red_weed_div_south", 3.050, COMMON_ZONE_RAIL_LEFT_MIN_X, 2.962, 3.000, 0.0, h, WOOD_RGBA),
        BoxSpec("red_weed_div_north", 3.050, COMMON_ZONE_RAIL_LEFT_MIN_X, 4.962, 5.000, 0.0, h, WOOD_RGBA),
    ]
    for box in red_interior:
        boxes.append(box)
        boxes.append(
            BoxSpec(
                box.name.replace("red_", "blue_", 1),
                L - box.x_max,
                L - box.x_min,
                box.y_min,
                box.y_max,
                box.z_min,
                box.z_max,
                box.rgba,
                collidable=box.collidable,
            )
        )
    return boxes


def build_marking_boxes() -> list[BoxSpec]:
    """Return flat visual-only white lines (50mm) and start-zone tapes (19mm)."""
    lw = WHITE_LINE_WIDTH_M
    tw = START_TAPE_WIDTH_M
    z0, z1 = 0.000, 0.002
    marks: list[BoxSpec] = [
        # Area 1 / Area 2 horizontal white boundary across open passage (X=1.638..3.481 & symmetric)
        BoxSpec("line_red_area1_2", 1.638, CENTER_WOOD_MIN_X, AREA1_Y_MAX, AREA1_Y_MAX + lw, z0, z1, WHITE_RGBA, collidable=False),
        BoxSpec("line_blue_area1_2", CENTER_WOOD_MAX_X, FIELD_SIZE_M - 1.638, AREA1_Y_MAX, AREA1_Y_MAX + lw, z0, z1, WHITE_RGBA, collidable=False),
        # Weed zone vertical white boundaries (X=3.000..3.050 & symmetric)
        BoxSpec("line_red_weed_west", 3.000, 3.050, AREA1_Y_MAX, COURT_INNER_MAX_M, z0, z1, WHITE_RGBA, collidable=False),
        BoxSpec("line_blue_weed_east", FIELD_SIZE_M - 3.050, FIELD_SIZE_M - 3.000, AREA1_Y_MAX, COURT_INNER_MAX_M, z0, z1, WHITE_RGBA, collidable=False),
        # Red & Blue Dice Zone left/right vertical white lines
        BoxSpec("line_red_dice_boundary", RED_DICE_ZONE.x_min - lw, RED_DICE_ZONE.x_min, COURT_INNER_MIN_M, AREA1_Y_MAX, z0, z1, WHITE_RGBA, collidable=False),
        BoxSpec("line_blue_dice_boundary", FIELD_SIZE_M - RED_DICE_ZONE.x_min, FIELD_SIZE_M - RED_DICE_ZONE.x_min + lw, COURT_INNER_MIN_M, AREA1_Y_MAX, z0, z1, WHITE_RGBA, collidable=False),
        # Red & Blue Dice 150x150mm target squares (visual markers)
        BoxSpec("mark_red_dice_sq", RED_DICE_SQUARE.x_min, RED_DICE_SQUARE.x_max, RED_DICE_SQUARE.y_min, RED_DICE_SQUARE.y_max, z0, z1, WHITE_RGBA, collidable=False),
        BoxSpec("mark_blue_dice_sq", BLUE_DICE_SQUARE.x_min, BLUE_DICE_SQUARE.x_max, BLUE_DICE_SQUARE.y_min, BLUE_DICE_SQUARE.y_max, z0, z1, WHITE_RGBA, collidable=False),
        # Red Start Zone 19mm vinyl tape boundary (east & north edges of 700x700mm zone)
        BoxSpec("tape_red_start_east", RED_START_ZONE.x_max, RED_START_ZONE.x_max + tw, RED_START_ZONE.y_min, RED_START_ZONE.y_max, z0, z1, RED_TAPE_RGBA, collidable=False),
        BoxSpec("tape_red_start_north", RED_START_ZONE.x_min, RED_START_ZONE.x_max + tw, RED_START_ZONE.y_max - tw, RED_START_ZONE.y_max, z0, z1, RED_TAPE_RGBA, collidable=False),
        # Blue Start Zone 19mm vinyl tape boundary
        BoxSpec("tape_blue_start_west", BLUE_START_ZONE.x_min - tw, BLUE_START_ZONE.x_min, BLUE_START_ZONE.y_min, BLUE_START_ZONE.y_max, z0, z1, BLUE_TAPE_RGBA, collidable=False),
        BoxSpec("tape_blue_start_north", BLUE_START_ZONE.x_min - tw, BLUE_START_ZONE.x_max, BLUE_START_ZONE.y_max - tw, BLUE_START_ZONE.y_max, z0, z1, BLUE_TAPE_RGBA, collidable=False),
        # Sakura & Herbicide zone boundary lines (Red court + symmetric Blue court)
        BoxSpec("line_red_sakura_east", RED_SAKURA_ZONE.x_max, RED_SAKURA_ZONE.x_max + lw, RED_SAKURA_ZONE.y_min, RED_HERBICIDE_ZONE.y_max, z0, z1, WHITE_RGBA, collidable=False),
        BoxSpec("line_blue_sakura_west", FIELD_SIZE_M - RED_SAKURA_ZONE.x_max - lw, FIELD_SIZE_M - RED_SAKURA_ZONE.x_max, RED_SAKURA_ZONE.y_min, RED_HERBICIDE_ZONE.y_max, z0, z1, WHITE_RGBA, collidable=False),
    ]
    return marks


def _render_box_xml(box: BoxSpec, indent: str = "        ") -> str:
    cx, cy, cz = box.center
    sx, sy, sz = box.size
    lines: list[str] = []
    if box.collidable:
        lines.append(
            f"""{indent}<collision name="{box.name}_collision">
{indent}  <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
{indent}  <geometry>
{indent}    <box>
{indent}      <size>{sx:.4f} {sy:.4f} {sz:.4f}</size>
{indent}    </box>
{indent}  </geometry>
{indent}</collision>"""
        )
    lines.append(
        f"""{indent}<visual name="{box.name}_visual">
{indent}  <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
{indent}  <geometry>
{indent}    <box>
{indent}      <size>{sx:.4f} {sy:.4f} {sz:.4f}</size>
{indent}    </box>
{indent}  </geometry>
{indent}  <material>
{indent}    <ambient>{box.rgba}</ambient>
{indent}    <diffuse>{box.rgba}</diffuse>
{indent}    <specular>0.1 0.1 0.1 1</specular>
{indent}  </material>
{indent}</visual>"""
    )
    return "\n".join(lines)


def _render_object_model_xml(obj: ObjectPlacement, indent: str = "    ") -> str:
    """Render a dynamic competition object `<model>` element in SDF 1.8."""
    spec = obj.spec
    inertia = spec.inertia
    if spec.shape == "box":
        geom_xml = (
            f"{indent}        <box>\n"
            f"{indent}          <size>{spec.width_m:.4f} {spec.width_m:.4f} {spec.height_m:.4f}</size>\n"
            f"{indent}        </box>"
        )
    else:
        geom_xml = (
            f"{indent}        <cylinder>\n"
            f"{indent}          <radius>{spec.radius_m:.4f}</radius>\n"
            f"{indent}          <length>{spec.height_m:.4f}</length>\n"
            f"{indent}        </cylinder>"
        )

    return f"""{indent}<model name="{obj.name}">
{indent}  <static>false</static>
{indent}  <pose>{obj.x:.4f} {obj.y:.4f} {obj.z:.4f} 0 0 {obj.yaw:.4f}</pose>
{indent}  <link name="{obj.name}_link">
{indent}    <inertial>
{indent}      <mass>{spec.mass_kg:.4f}</mass>
{indent}      <inertia>
{indent}        <ixx>{inertia.ixx:.8f}</ixx>
{indent}        <ixy>0.0</ixy>
{indent}        <ixz>0.0</ixz>
{indent}        <iyy>{inertia.iyy:.8f}</iyy>
{indent}        <iyz>0.0</iyz>
{indent}        <izz>{inertia.izz:.8f}</izz>
{indent}      </inertia>
{indent}    </inertial>
{indent}    <collision name="{obj.name}_collision">
{indent}      <geometry>
{geom_xml}
{indent}      </geometry>
{indent}      <surface>
{indent}        <friction>
{indent}          <ode>
{indent}            <mu>{spec.mu:.3f}</mu>
{indent}            <mu2>{spec.mu2:.3f}</mu2>
{indent}          </ode>
{indent}        </friction>
{indent}        <bounce>
{indent}          <restitution_coefficient>{spec.restitution:.3f}</restitution_coefficient>
{indent}          <threshold>0.1</threshold>
{indent}        </bounce>
{indent}      </surface>
{indent}    </collision>
{indent}    <visual name="{obj.name}_visual">
{indent}      <geometry>
{geom_xml}
{indent}      </geometry>
{indent}      <material>
{indent}        <ambient>{obj.rgba}</ambient>
{indent}        <diffuse>{obj.rgba}</diffuse>
{indent}        <specular>0.15 0.15 0.15 1</specular>
{indent}      </material>
{indent}    </visual>
{indent}  </link>
{indent}</model>"""


def generate_world_sdf(
    *,
    include_robot: bool,
    max_step_size: float,
    real_time_factor: float,
    include_objects: bool = False,
) -> str:
    """Render complete SDF 1.8 XML for the official SAKURA AVENUE field."""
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
    elements_xml = "\n".join(_render_box_xml(b) for b in all_boxes)

    robot_block = ""
    if include_robot:
        sx, sy = RED_SPAWN_XY
        robot_block = f"""
    <!-- 公式 700x700mm 赤スタートゾーン中央（X={sx:.3f}m, Y={sy:.3f}m, 床面から 2mm 上）にスポーン -->
    <include>
      <uri>model://harurobo</uri>
      <name>harurobo</name>
      <pose>{sx:.4f} {sy:.4f} 0.0020 0 0 0</pose>
    </include>"""

    objects_block = ""
    if include_objects:
        placements = build_initial_placements(include_blue_court=True)
        rendered = "\n".join(_render_object_model_xml(obj) for obj in placements)
        objects_block = f"\n    <!-- 競技オブジェクト（赤・青コート線対称配置、計 {len(placements)} 個） -->\n{rendered}"

    profile_name = f"{int(round(max_step_size * 1000))}ms"
    return f"""<?xml version="1.0" ?>
<!-- Auto-generated by sim/worlds/generate_field_sdf.py from sim/worlds/field_map.py.
     Official Rulebook v1.0.0 Fig. 4 dimensions:
     7000x7000mm field, 700x700mm start zones, 38x89mm wood frames, floor top at Z=0.000m. -->
<sdf version="1.8">
  <world name="harurobo_field">
    <physics name="{profile_name}" type="ignored">
      <max_step_size>{max_step_size:.3f}</max_step_size>
      <real_time_factor>{real_time_factor:.1f}</real_time_factor>
    </physics>

    <!-- Gazebo Fortress (Ignition Gazebo 6) 必須システムプラグイン -->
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

    <gravity>0 0 -9.8</gravity>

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
{elements_xml}
      </link>
    </model>{robot_block}{objects_block}
  </world>
</sdf>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate official SAKURA AVENUE SDF worlds.")
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify existing SDF files match generated output without writing.",
    )
    args = parser.parse_args()

    worlds_dir = Path(__file__).resolve().parent
    targets = {
        worlds_dir / "field.sdf": generate_world_sdf(
            include_robot=False,
            max_step_size=0.001,
            real_time_factor=0.0,
        ),
        worlds_dir / "field_with_robot.sdf": generate_world_sdf(
            include_robot=True,
            max_step_size=0.002,
            real_time_factor=1.0,
        ),
        worlds_dir / "field_with_objects.sdf": generate_world_sdf(
            include_robot=True,
            include_objects=True,
            max_step_size=0.002,
            real_time_factor=1.0,
        ),
    }

    for path, content in targets.items():
        if args.check:
            if not path.is_file() or path.read_text(encoding="utf-8") != content:
                print(f"OUT OF SYNC: {path}", file=sys.stderr)
                return 1
        else:
            path.write_text(content, encoding="utf-8")
            print(f"Generated: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
