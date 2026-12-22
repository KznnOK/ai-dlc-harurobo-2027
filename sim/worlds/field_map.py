"""Field coordinate definitions and zone checks for Kansai Harurobo 2027 (SAKURA AVENUE).

Coordinates are in Gazebo Z-up world frame (meters) after applying the field.sdf
transform (`pose: 0 0 -0.080 1.5707963267948966 0 0`), which places:
- Field footprint: X in [0.0, 7.0], Y in [0.0, 7.0]
- Floor top surface: Z = 0.000
- Red court: X < 3.500 (left half), Blue court: X > 3.500 (right half)

Note: The current `sim/worlds/meshes/field.stl` contains minor geometric
differences from the official rulebook (e.g., Area 1 inner Y boundary at 0.662m
and raised wall height 0.038m vs official 0.089m). All zone constants are
centralized here so updates stay isolated when the field mesh is refined.
"""

from __future__ import annotations

from dataclasses import dataclass

# === Rulebook robot constraints (docs/rules.md) ===
MAX_INITIAL_SIZE_M: float = 0.700
MAX_EXPANDED_SIZE_M: float = 1.000
MAX_ROBOT_MASS_KG: float = 20.0

# === Field global geometry ===
FIELD_SIZE_M: float = 7.000
CENTER_LINE_X: float = 3.500
WOOD_WIDTH_M: float = 0.038
FIELD_FLOOR_Z: float = 0.000
FIELD_STL_Z_OFFSET: float = -0.080


@dataclass(frozen=True)
class RectZone:
    """Axis-aligned 2D rectangular zone on the competition field (meters)."""

    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    @property
    def center(self) -> tuple[float, float]:
        return ((self.x_min + self.x_max) / 2.0, (self.y_min + self.y_max) / 2.0)

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        """Return True if point (x, y) is inside the zone (expanded by `margin`)."""
        return (
            (self.x_min - margin) <= x <= (self.x_max + margin)
            and (self.y_min - margin) <= y <= (self.y_max + margin)
        )

    def overlaps_box(self, x: float, y: float, half_x: float, half_y: float) -> bool:
        """Return True if a box centered at (x, y) overlaps this zone (正射影進入判定)."""
        return (
            (x + half_x) > self.x_min
            and (x - half_x) < self.x_max
            and (y + half_y) > self.y_min
            and (y - half_y) < self.y_max
        )


# === Court & Area zones (current field.stl aligned) ===
RED_COURT = RectZone("red_court", x_min=0.038, x_max=3.481, y_min=0.038, y_max=6.962)
BLUE_COURT = RectZone("blue_court", x_min=3.519, x_max=6.962, y_min=0.038, y_max=6.962)

# Red court zones (X < 3.5m)
RED_START_ZONE = RectZone("red_start_zone", x_min=0.038, x_max=0.700, y_min=0.038, y_max=0.662)
RED_AREA1 = RectZone("red_area1", x_min=0.038, x_max=3.481, y_min=0.038, y_max=0.662)
RED_AREA2 = RectZone("red_area2", x_min=0.038, x_max=3.012, y_min=0.700, y_max=6.962)
RED_DICE_ZONE = RectZone("red_dice_zone", x_min=2.781, x_max=3.481, y_min=0.038, y_max=0.662)

# Blue court start zone (symmetric about X = 3.500m)
BLUE_START_ZONE = RectZone(
    "blue_start_zone",
    x_min=FIELD_SIZE_M - RED_START_ZONE.x_max,
    x_max=FIELD_SIZE_M - RED_START_ZONE.x_min,
    y_min=RED_START_ZONE.y_min,
    y_max=RED_START_ZONE.y_max,
)

# Common zones 1..12 along center strip (X in [3.350, 3.650], Y from ~1.0 to 7.0)
COMMON_ZONES: dict[int, RectZone] = {
    idx: RectZone(
        f"common_zone_{idx}",
        x_min=3.350,
        x_max=3.650,
        y_min=0.962 + (idx - 1) * 0.500,
        y_max=0.962 + idx * 0.500,
    )
    for idx in range(1, 13)
}

# Recommended spawn point inside Red Start Zone (center with wall clearance)
RED_SPAWN_XY: tuple[float, float] = RED_START_ZONE.center  # (0.369, 0.350)


def is_in_red_start_zone(x: float, y: float, margin: float = 0.0) -> bool:
    """Return True if robot center (x, y) is inside Red Start Zone."""
    return RED_START_ZONE.contains(x, y, margin=margin)


def is_in_red_area2(x: float, y: float) -> bool:
    """Return True if robot center (x, y) has entered Red Area 2."""
    return RED_AREA2.contains(x, y)


def is_in_blue_court(x: float, y: float, footprint_half_x: float = 0.0, footprint_half_y: float = 0.0) -> bool:
    """Return True if robot orthographic projection enters the opponent Blue court."""
    if footprint_half_x == 0.0 and footprint_half_y == 0.0:
        return BLUE_COURT.contains(x, y)
    return BLUE_COURT.overlaps_box(x, y, footprint_half_x, footprint_half_y)
