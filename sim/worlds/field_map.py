"""Official-rulebook field geometry and zone definitions for Kansai Harurobo 2027 (SAKURA AVENUE).

All dimensions strictly follow Official Rulebook v1.0.0 Fig. 1 / Fig. 4 (meters, Gazebo Z-up):
- Outer field footprint: 7.000 m x 7.000 m (X in [0, 7.000], Y in [0, 7.000])
- Linoleum floor top surface: Z = 0.000 m
- Wood frames: width 0.038 m (38 mm) x height 0.089 m (89 mm) (Z in [0, 0.089])
- White lines: width 0.050 m (50 mm), flat visual strips (no collision)
- Start zone vinyl tape: width 0.019 m (19 mm), flat visual strips
- Red court: X in [0.038, 3.481] (inner width 3.443 m, left half)
- Blue court: X in [3.519, 6.962] (inner width 3.443 m, right half)
- Start Zone (Red/Blue): exact 0.700 m x 0.700 m inner square
- Common Zones 1..12: center strip, inner width 0.300 m, 0.500 m pitch (Y in [1.000, 6.962])

This module is the single source of truth shared by `generate_field_sdf.py`,
ROS 2 navigation, BDD evaluators, and unit tests.
"""

from __future__ import annotations

from dataclasses import dataclass

# === Rulebook robot constraints (docs/rules.md) ===
MAX_INITIAL_SIZE_M: float = 0.700
MAX_EXPANDED_SIZE_M: float = 1.000
MAX_ROBOT_MASS_KG: float = 20.0

# === Official field dimensions (meters) ===
FIELD_SIZE_M: float = 7.000
CENTER_LINE_X: float = 3.500
WOOD_WIDTH_M: float = 0.038
WOOD_HEIGHT_M: float = 0.089
WHITE_LINE_WIDTH_M: float = 0.050
START_TAPE_WIDTH_M: float = 0.019
FIELD_FLOOR_Z: float = 0.000
FLOOR_THICKNESS_M: float = 0.050

# Inner coordinates derived directly from Fig. 4
COURT_INNER_MIN_M: float = WOOD_WIDTH_M  # 0.038
COURT_INNER_MAX_M: float = FIELD_SIZE_M - WOOD_WIDTH_M  # 6.962
CENTER_WOOD_MIN_X: float = CENTER_LINE_X - WOOD_WIDTH_M / 2.0  # 3.481
CENTER_WOOD_MAX_X: float = CENTER_LINE_X + WOOD_WIDTH_M / 2.0  # 3.519

AREA1_INNER_DEPTH_M: float = 0.700
AREA1_Y_MAX: float = COURT_INNER_MIN_M + AREA1_INNER_DEPTH_M  # 0.738 (Fig. 4: 38 + 700 = 738)

COMMON_ZONE_INNER_WIDTH_M: float = 0.300
COMMON_ZONE_X_MIN: float = CENTER_LINE_X - COMMON_ZONE_INNER_WIDTH_M / 2.0  # 3.350
COMMON_ZONE_X_MAX: float = CENTER_LINE_X + COMMON_ZONE_INNER_WIDTH_M / 2.0  # 3.650
COMMON_ZONE_RAIL_LEFT_MIN_X: float = COMMON_ZONE_X_MIN - WOOD_WIDTH_M  # 3.312
COMMON_ZONE_RAIL_RIGHT_MAX_X: float = COMMON_ZONE_X_MAX + WOOD_WIDTH_M  # 3.688
COMMON_ZONE_START_Y: float = 1.000  # Bottom rung occupies [0.962, 1.000]
COMMON_ZONE_PITCH_M: float = 0.500


@dataclass(frozen=True)
class RectZone:
    """Axis-aligned 2D rectangular zone on the competition field (meters)."""

    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    @property
    def width(self) -> float:
        return self.x_max - self.x_min

    @property
    def depth(self) -> float:
        return self.y_max - self.y_min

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


# === Courts ===
RED_COURT = RectZone("red_court", x_min=COURT_INNER_MIN_M, x_max=CENTER_WOOD_MIN_X, y_min=COURT_INNER_MIN_M, y_max=COURT_INNER_MAX_M)
BLUE_COURT = RectZone("blue_court", x_min=CENTER_WOOD_MAX_X, x_max=COURT_INNER_MAX_M, y_min=COURT_INNER_MIN_M, y_max=COURT_INNER_MAX_M)

# === Red court zones (exact Fig. 4 dimensions) ===
RED_START_ZONE = RectZone("red_start_zone", x_min=0.038, x_max=0.738, y_min=0.038, y_max=0.738)
RED_AREA1 = RectZone("red_area1", x_min=0.038, x_max=CENTER_WOOD_MIN_X, y_min=0.038, y_max=AREA1_Y_MAX)
RED_DICE_ZONE = RectZone("red_dice_zone", x_min=CENTER_WOOD_MIN_X - 0.700, x_max=CENTER_WOOD_MIN_X, y_min=0.038, y_max=AREA1_Y_MAX)
# Dice 150x150mm white square: 275mm from center wood frame (3.481), 269mm from south wood frame (0.038)
RED_DICE_SQUARE = RectZone(
    "red_dice_square",
    x_min=CENTER_WOOD_MIN_X - 0.275 - 0.150,  # 3.056
    x_max=CENTER_WOOD_MIN_X - 0.275,  # 3.206
    y_min=COURT_INNER_MIN_M + 0.269,  # 0.307
    y_max=COURT_INNER_MIN_M + 0.269 + 0.150,  # 0.457
)
# Red Area 2 (between Area 1 boundary Y=0.738 and North wall, left of Common Zone/Weed strip)
RED_AREA2 = RectZone("red_area2", x_min=0.038, x_max=3.012, y_min=AREA1_Y_MAX, y_max=COURT_INNER_MAX_M)
RED_SAKURA_ZONE = RectZone("red_sakura_zone", x_min=0.038, x_max=0.538, y_min=4.724, y_max=5.824)
RED_HERBICIDE_ZONE = RectZone("red_herbicide_zone", x_min=0.038, x_max=0.538, y_min=5.862, y_max=COURT_INNER_MAX_M)

# === Symmetric Blue court zones ===
BLUE_START_ZONE = RectZone(
    "blue_start_zone",
    x_min=FIELD_SIZE_M - RED_START_ZONE.x_max,
    x_max=FIELD_SIZE_M - RED_START_ZONE.x_min,
    y_min=RED_START_ZONE.y_min,
    y_max=RED_START_ZONE.y_max,
)
BLUE_DICE_SQUARE = RectZone(
    "blue_dice_square",
    x_min=FIELD_SIZE_M - RED_DICE_SQUARE.x_max,
    x_max=FIELD_SIZE_M - RED_DICE_SQUARE.x_min,
    y_min=RED_DICE_SQUARE.y_min,
    y_max=RED_DICE_SQUARE.y_max,
)

# === Common Zones 1..12 (center strip, inner 300mm x 462mm, 500mm pitch) ===
COMMON_ZONES: dict[int, RectZone] = {
    idx: RectZone(
        f"common_zone_{idx}",
        x_min=COMMON_ZONE_X_MIN,
        x_max=COMMON_ZONE_X_MAX,
        y_min=COMMON_ZONE_START_Y + (idx - 1) * COMMON_ZONE_PITCH_M,
        y_max=COMMON_ZONE_START_Y + idx * COMMON_ZONE_PITCH_M - WOOD_WIDTH_M,
    )
    for idx in range(1, 13)
}

# Recommended spawn point: exact center of 700x700mm Red Start Zone = (0.388, 0.388)
RED_SPAWN_XY: tuple[float, float] = RED_START_ZONE.center


def is_in_red_start_zone(x: float, y: float, margin: float = 0.0) -> bool:
    """Return True if robot center (x, y) is inside Red Start Zone."""
    return RED_START_ZONE.contains(x, y, margin=margin)


def is_in_red_area2(x: float, y: float) -> bool:
    """Return True if robot center (x, y) has entered Red Area 2."""
    return RED_AREA2.contains(x, y)


def is_in_blue_court(
    x: float,
    y: float,
    footprint_half_x: float = 0.0,
    footprint_half_y: float = 0.0,
) -> bool:
    """Return True if robot orthographic projection enters the opponent Blue court."""
    if footprint_half_x == 0.0 and footprint_half_y == 0.0:
        return BLUE_COURT.contains(x, y)
    return BLUE_COURT.overlaps_box(x, y, footprint_half_x, footprint_half_y)
