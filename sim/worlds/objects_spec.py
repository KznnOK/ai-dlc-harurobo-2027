"""Competition object specifications and initial placements for Kansai Harurobo 2027.

Single source of truth for the 4 official game objects (ref: `docs/rules.md`):
- Dice (サイコロ): 150 mm cube, lightweight sponge, 1 per court
- Sakura Bottle (桜ボトル): 500 ml PET bottle with superballs, 150 g, 15 per court
- Herbicide Bottle (除草剤ボトル): 500 ml PET bottle with superballs, 150 g, 5 per court
- Weed Bottle (雑草ボトル): 1000 ml PET bottle with superballs, 150 g, 3 per court

Values not explicitly specified in `docs/rules.md` are clearly marked as
`[PROVISIONAL]` (暫定値) for human review and future adjustment.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from sim.worlds.field_map import (
    COMMON_ZONE_RAIL_LEFT_MIN_X,
    FIELD_FLOOR_Z,
    FIELD_SIZE_M,
    RED_DICE_SQUARE,
    RED_HERBICIDE_ZONE,
    RED_SAKURA_ZONE,
)

ObjectKind = Literal["dice", "sakura_bottle", "herbicide_bottle", "weed_bottle"]
ShapeKind = Literal["box", "cylinder"]
CourtSide = Literal["red", "blue"]

# === Spawn height offset above floor top (Z = 0.000 m) ===
# [PROVISIONAL] 1 mm clearance prevents initial floor interpenetration impulse.
SPAWN_Z_CLEARANCE_M: float = 0.001

# === Official counts per court (docs/rules.md Section 3) ===
DICE_COUNT_PER_COURT: int = 1
SAKURA_COUNT_PER_COURT: int = 15
HERBICIDE_COUNT_PER_COURT: int = 5
WEED_COUNT_PER_COURT: int = 3

# === Official & [PROVISIONAL] physical dimensions and parameters ===
# 1. Dice (サイコロ): 150 mm cube (official), lightweight sponge
DICE_SIDE_M: float = 0.150  # Official: 150 mm cube
DICE_MASS_KG: float = 0.100  # [PROVISIONAL] Lightweight sponge ~100 g
DICE_MU: float = 0.70  # [PROVISIONAL] Sponge-on-linoleum friction
DICE_RESTITUTION: float = 0.10  # [PROVISIONAL] Low-bounce sponge

# 2. Sakura Bottle (桜ボトル): 500 ml carbonated PET bottle (3-tier), 150 g (official)
SAKURA_BODY_DIAMETER_M: float = 0.067  # [PROVISIONAL] 500 ml PET body diameter (67 mm)
SAKURA_BODY_HEIGHT_M: float = 0.170  # [PROVISIONAL] 500 ml PET body height (170 mm)
SAKURA_NECK_DIAMETER_M: float = 0.028  # [PROVISIONAL] PET neck diameter (28 mm)
SAKURA_NECK_HEIGHT_M: float = 0.025  # [PROVISIONAL] PET neck height (25 mm)
SAKURA_CAP_DIAMETER_M: float = 0.034  # [PROVISIONAL] Cap / neck flange outer diameter (34 mm)
SAKURA_CAP_HEIGHT_M: float = 0.020  # [PROVISIONAL] Cap / flange height (20 mm)
SAKURA_DIAMETER_M: float = SAKURA_BODY_DIAMETER_M  # 67 mm outer diameter
SAKURA_HEIGHT_M: float = (
    SAKURA_BODY_HEIGHT_M + SAKURA_NECK_HEIGHT_M + SAKURA_CAP_HEIGHT_M
)  # 215 mm total height
SAKURA_MASS_KG: float = 0.150  # Official: 150 g
SAKURA_MU: float = 0.50  # [PROVISIONAL] PET-on-linoleum friction
SAKURA_RESTITUTION: float = 0.05  # [PROVISIONAL] Damped by internal superballs

# 3. Herbicide Bottle (除草剤ボトル): 500 ml PET bottle, 150 g (official)
HERBICIDE_DIAMETER_M: float = 0.066  # [PROVISIONAL] Standard 500 ml PET diameter (66 mm)
HERBICIDE_HEIGHT_M: float = 0.205  # [PROVISIONAL] Standard 500 ml PET height (205 mm)
HERBICIDE_MASS_KG: float = 0.150  # Official: 150 g
HERBICIDE_MU: float = 0.50  # [PROVISIONAL] PET-on-linoleum friction
HERBICIDE_RESTITUTION: float = 0.05  # [PROVISIONAL] Damped by internal superballs

# 4. Weed Bottle (雑草ボトル): 1000 ml PET bottle, 150 g (official)
WEED_DIAMETER_M: float = 0.082  # [PROVISIONAL] Standard 1000 ml PET diameter (82 mm)
WEED_HEIGHT_M: float = 0.270  # [PROVISIONAL] Standard 1000 ml PET height (270 mm)
WEED_MASS_KG: float = 0.150  # Official: 150 g
WEED_MU: float = 0.50  # [PROVISIONAL] PET-on-linoleum friction
WEED_RESTITUTION: float = 0.05  # [PROVISIONAL] Damped by internal superballs

# === Visual RGBA colors (high-contrast against green floor 0.14 0.52 0.20) ===
# [PROVISIONAL] Distinct color coding for easy visual inspection in Gazebo GUI
OBJECT_RGBA: dict[tuple[CourtSide, ObjectKind], str] = {
    ("red", "dice"): "0.96 0.86 0.86 1",
    ("blue", "dice"): "0.86 0.90 0.96 1",
    ("red", "sakura_bottle"): "0.95 0.40 0.65 1",
    ("blue", "sakura_bottle"): "0.35 0.55 0.95 1",
    ("red", "herbicide_bottle"): "0.95 0.85 0.10 1",
    ("blue", "herbicide_bottle"): "0.95 0.85 0.10 1",
    ("red", "weed_bottle"): "0.55 0.92 0.15 1",
    ("blue", "weed_bottle"): "0.55 0.92 0.15 1",
}

# === Red court Weed Zone geometry (derived from generate_field_sdf.py Fig. 4) ===
# Strip between west white line (X=3.050) and Common Zone left wood rail (X=3.312),
# divided by wood frames at Y=[2.962, 3.000] and Y=[4.962, 5.000].
RED_WEED_ZONE_X_MIN: float = 3.050
RED_WEED_ZONE_X_MAX: float = COMMON_ZONE_RAIL_LEFT_MIN_X  # 3.312
RED_WEED_ZONE_CENTER_X: float = (RED_WEED_ZONE_X_MIN + RED_WEED_ZONE_X_MAX) / 2.0  # 3.181
# [PROVISIONAL] 3 weed bottles centered in each of the 3 weed sub-compartments (no wood contact)
RED_WEED_BOTTLE_Y: tuple[float, float, float] = (2.000, 4.000, 6.000)

# [PROVISIONAL] Sakura 15 bottles arranged in 3x5 uniform grid inside RED_SAKURA_ZONE
SAKURA_GRID_COLS: int = 3
SAKURA_GRID_ROWS: int = 5

# [PROVISIONAL] Herbicide 5 bottles arranged in 1x5 uniform column inside RED_HERBICIDE_ZONE
HERBICIDE_GRID_ROWS: int = 5


@dataclass(frozen=True)
class InertiaDiagonal:
    """Principal moments of inertia (kg*m^2) about center of mass."""

    ixx: float
    iyy: float
    izz: float

    def is_physically_valid(self) -> bool:
        """Return True if positive definite and satisfies triangle inequalities."""
        return (
            self.ixx > 0.0
            and self.iyy > 0.0
            and self.izz > 0.0
            and (self.ixx + self.iyy) >= self.izz
            and (self.iyy + self.izz) >= self.ixx
            and (self.izz + self.ixx) >= self.iyy
        )


def box_inertia(mass_kg: float, size_x: float, size_y: float, size_z: float) -> InertiaDiagonal:
    """Compute solid rectangular prism inertia about its center of mass."""
    factor = mass_kg / 12.0
    return InertiaDiagonal(
        ixx=factor * (size_y * size_y + size_z * size_z),
        iyy=factor * (size_x * size_x + size_z * size_z),
        izz=factor * (size_x * size_x + size_y * size_y),
    )


def cylinder_inertia(mass_kg: float, radius_m: float, length_m: float) -> InertiaDiagonal:
    """Compute solid Z-axis cylinder inertia about its center of mass."""
    ixx_iyy = (mass_kg / 12.0) * (3.0 * radius_m * radius_m + length_m * length_m)
    izz = 0.5 * mass_kg * radius_m * radius_m
    return InertiaDiagonal(ixx=ixx_iyy, iyy=ixx_iyy, izz=izz)


@dataclass(frozen=True)
class ObjectTypeSpec:
    """Physical and geometric specification for one competition object type."""

    kind: ObjectKind
    shape: ShapeKind
    mass_kg: float
    height_m: float
    # For box: size_x == size_y == width_m; for cylinder: diameter == width_m
    width_m: float
    mu: float
    mu2: float
    restitution: float
    count_per_court: int

    @property
    def radius_m(self) -> float:
        """Horizontal half-extent (radius for cylinder, half-width for box)."""
        return self.width_m / 2.0

    @property
    def rest_z(self) -> float:
        """Ideal center-of-mass Z coordinate when resting flat on floor Z=0."""
        return FIELD_FLOOR_Z + self.height_m / 2.0

    @property
    def spawn_z(self) -> float:
        """Initial spawn Z coordinate with small clearance above floor."""
        return self.rest_z + SPAWN_Z_CLEARANCE_M

    @property
    def inertia(self) -> InertiaDiagonal:
        """Principal inertia tensor about center of mass."""
        if self.shape == "box":
            return box_inertia(self.mass_kg, self.width_m, self.width_m, self.height_m)
        return cylinder_inertia(self.mass_kg, self.radius_m, self.height_m)


@dataclass(frozen=True)
class ObjectPlacement:
    """Concrete spawned instance of a competition object on the field."""

    name: str
    court: CourtSide
    kind: ObjectKind
    x: float
    y: float
    z: float
    yaw: float = 0.0

    @property
    def spec(self) -> ObjectTypeSpec:
        return OBJECT_SPECS[self.kind]

    @property
    def rgba(self) -> str:
        return OBJECT_RGBA[(self.court, self.kind)]


OBJECT_SPECS: dict[ObjectKind, ObjectTypeSpec] = {
    "dice": ObjectTypeSpec(
        kind="dice",
        shape="box",
        mass_kg=DICE_MASS_KG,
        height_m=DICE_SIDE_M,
        width_m=DICE_SIDE_M,
        mu=DICE_MU,
        mu2=DICE_MU,
        restitution=DICE_RESTITUTION,
        count_per_court=DICE_COUNT_PER_COURT,
    ),
    "sakura_bottle": ObjectTypeSpec(
        kind="sakura_bottle",
        shape="cylinder",
        mass_kg=SAKURA_MASS_KG,
        height_m=SAKURA_HEIGHT_M,
        width_m=SAKURA_DIAMETER_M,
        mu=SAKURA_MU,
        mu2=SAKURA_MU,
        restitution=SAKURA_RESTITUTION,
        count_per_court=SAKURA_COUNT_PER_COURT,
    ),
    "herbicide_bottle": ObjectTypeSpec(
        kind="herbicide_bottle",
        shape="cylinder",
        mass_kg=HERBICIDE_MASS_KG,
        height_m=HERBICIDE_HEIGHT_M,
        width_m=HERBICIDE_DIAMETER_M,
        mu=HERBICIDE_MU,
        mu2=HERBICIDE_MU,
        restitution=HERBICIDE_RESTITUTION,
        count_per_court=HERBICIDE_COUNT_PER_COURT,
    ),
    "weed_bottle": ObjectTypeSpec(
        kind="weed_bottle",
        shape="cylinder",
        mass_kg=WEED_MASS_KG,
        height_m=WEED_HEIGHT_M,
        width_m=WEED_DIAMETER_M,
        mu=WEED_MU,
        mu2=WEED_MU,
        restitution=WEED_RESTITUTION,
        count_per_court=WEED_COUNT_PER_COURT,
    ),
}


def _build_red_court_placements() -> list[ObjectPlacement]:
    """Build initial placements for all 24 Red-court objects."""
    placements: list[ObjectPlacement] = []

    # 1. Dice: aligned with 150x150 mm white square inside Red Dice Zone
    dice_spec = OBJECT_SPECS["dice"]
    dx, dy = RED_DICE_SQUARE.center
    placements.append(
        ObjectPlacement(
            name="red_dice",
            court="red",
            kind="dice",
            x=dx,
            y=dy,
            z=dice_spec.spawn_z,
        )
    )

    # 2. Sakura bottles: 15 bottles in 3x5 grid inside RED_SAKURA_ZONE
    sakura_spec = OBJECT_SPECS["sakura_bottle"]
    cell_x = RED_SAKURA_ZONE.width / SAKURA_GRID_COLS
    cell_y = RED_SAKURA_ZONE.depth / SAKURA_GRID_ROWS
    idx = 1
    for row in range(SAKURA_GRID_ROWS):
        y = RED_SAKURA_ZONE.y_min + (row + 0.5) * cell_y
        for col in range(SAKURA_GRID_COLS):
            x = RED_SAKURA_ZONE.x_min + (col + 0.5) * cell_x
            placements.append(
                ObjectPlacement(
                    name=f"red_sakura_{idx:02d}",
                    court="red",
                    kind="sakura_bottle",
                    x=x,
                    y=y,
                    z=sakura_spec.spawn_z,
                )
            )
            idx += 1

    # 3. Herbicide bottles: 5 bottles in 1x5 column inside RED_HERBICIDE_ZONE
    herb_spec = OBJECT_SPECS["herbicide_bottle"]
    herb_x, _ = RED_HERBICIDE_ZONE.center
    herb_cell_y = RED_HERBICIDE_ZONE.depth / HERBICIDE_GRID_ROWS
    for row in range(HERBICIDE_GRID_ROWS):
        y = RED_HERBICIDE_ZONE.y_min + (row + 0.5) * herb_cell_y
        placements.append(
            ObjectPlacement(
                name=f"red_herbicide_{row + 1:02d}",
                court="red",
                kind="herbicide_bottle",
                x=herb_x,
                y=y,
                z=herb_spec.spawn_z,
            )
        )

    # 4. Weed bottles: 3 bottles centered in the 3 Red Weed Zone compartments
    weed_spec = OBJECT_SPECS["weed_bottle"]
    for i, wy in enumerate(RED_WEED_BOTTLE_Y, start=1):
        placements.append(
            ObjectPlacement(
                name=f"red_weed_{i:02d}",
                court="red",
                kind="weed_bottle",
                x=RED_WEED_ZONE_CENTER_X,
                y=wy,
                z=weed_spec.spawn_z,
            )
        )

    return placements


def build_initial_placements(include_blue_court: bool = True) -> list[ObjectPlacement]:
    """Return initial placements for Red court (24) and optionally mirrored Blue court (24)."""
    red_items = _build_red_court_placements()
    if not include_blue_court:
        return red_items

    blue_items = [
        ObjectPlacement(
            name=item.name.replace("red_", "blue_", 1),
            court="blue",
            kind=item.kind,
            x=FIELD_SIZE_M - item.x,
            y=item.y,
            z=item.z,
            yaw=item.yaw,
        )
        for item in red_items
    ]
    return [*red_items, *blue_items]
