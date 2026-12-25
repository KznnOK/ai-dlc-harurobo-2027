"""Parametric 3D CAD assembly builder and physical/geometric analyzers (build123d).

Builds the two-tier Kansai Harurobo 2027 robot as independent solid subassemblies:
- Lower tier: cross-shaped aluminum lower frame, 4 omni wheels, 4 drive motors,
  and central electronics keep-out bay.
- Upper tier: support columns + main deck, herbicide throwing catapult (+X),
  left/right 3-bottle sakura hands (+/-Y), and rear dice rotation unit (-X).

Provides exact Boolean interference checking, bounding-box and lower-tier slice
verification, and parallel-axis-theorem mass/CoG/inertia tensor computation.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

import build123d as b3d

from cad import spec

MM_TO_M: float = 1e-3
MM3_TO_M3: float = 1e-9
MM5_TO_M5: float = 1e-15


@dataclass(frozen=True)
class PartItem:
    """Single solid or compound subassembly with physical & visual metadata."""

    name: str
    group: str
    urdf_link: str
    shape: b3d.Shape
    density_kg_m3: float
    rgba: tuple[float, float, float, float]
    target_mass_kg: float | None = None

    @property
    def volume_mm3(self) -> float:
        return float(self.shape.volume)

    @property
    def mass_kg(self) -> float:
        if self.target_mass_kg is not None:
            return self.target_mass_kg
        return self.volume_mm3 * MM3_TO_M3 * self.density_kg_m3

    @property
    def effective_density_kg_m3(self) -> float:
        vol_m3 = self.volume_mm3 * MM3_TO_M3
        if vol_m3 <= 0.0:
            return 0.0
        return self.mass_kg / vol_m3


@dataclass(frozen=True)
class BoundingBoxMM:
    """Axis-aligned 3D bounding box in millimeters."""

    xmin: float
    xmax: float
    ymin: float
    ymax: float
    zmin: float
    zmax: float

    @property
    def size_x(self) -> float:
        return self.xmax - self.xmin

    @property
    def size_y(self) -> float:
        return self.ymax - self.ymin

    @property
    def size_z(self) -> float:
        return self.zmax - self.zmin


@dataclass(frozen=True)
class MassProperties:
    """Mass (kg), center of mass (m), and inertia tensor about CoG (kg*m^2)."""

    mass_kg: float
    cog_m: tuple[float, float, float]
    # Symmetric 3x3 inertia tensor components about CoG in URDF sign convention:
    # Ixx, Iyy, Izz > 0; Ixy = -integral(x*y dm), etc.
    ixx: float
    iyy: float
    izz: float
    ixy: float
    ixz: float
    iyz: float

    def as_matrix(self) -> tuple[tuple[float, float, float], ...]:
        return (
            (self.ixx, self.ixy, self.ixz),
            (self.ixy, self.iyy, self.iyz),
            (self.ixz, self.iyz, self.izz),
        )

    def is_positive_definite(self) -> bool:
        """Check Sylvester's criterion (all leading principal minors > 0)."""
        m = self.as_matrix()
        d1 = m[0][0]
        d2 = m[0][0] * m[1][1] - m[0][1] * m[1][0]
        d3 = (
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        )
        return d1 > 0.0 and d2 > 0.0 and d3 > 0.0


@dataclass(frozen=True)
class InterferenceResult:
    """Detected Boolean intersection between two independent parts."""

    part_a: str
    part_b: str
    volume_mm3: float


@dataclass(frozen=True)
class RobotAssembly:
    """Complete robot CAD assembly for a given kinematic pose."""

    pose: spec.RobotPoseConfig
    parts: tuple[PartItem, ...]

    def part_by_name(self, name: str) -> PartItem:
        for p in self.parts:
            if p.name == name:
                return p
        raise KeyError(f"Part not found: {name}")

    def parts_by_group(self, group: str) -> list[PartItem]:
        return [p for p in self.parts if p.group == group]

    def parts_by_urdf_link(self, link_name: str) -> list[PartItem]:
        return [p for p in self.parts if p.urdf_link == link_name]

    def compound(self) -> b3d.Compound:
        return b3d.Compound(children=[p.shape for p in self.parts])

    def bounding_box(self) -> BoundingBoxMM:
        return compute_bounding_box(p.shape for p in self.parts)


def _box_from_bounds(
    xmin: float, xmax: float, ymin: float, ymax: float, zmin: float, zmax: float
) -> b3d.Solid:
    """Create a Box solid spanning [xmin, xmax] x [ymin, ymax] x [zmin, zmax]."""
    dx = xmax - xmin
    dy = ymax - ymin
    dz = zmax - zmin
    cx = 0.5 * (xmin + xmax)
    cy = 0.5 * (ymin + ymax)
    cz = 0.5 * (zmin + zmax)
    return b3d.Box(dx, dy, dz).move(b3d.Location((cx, cy, cz)))


def _shape_solids_volume(obj: object) -> float:
    """Safely sum solid volumes from a Shape or ShapeList returned by intersect."""
    if obj is None:
        return 0.0
    if hasattr(obj, "solids"):
        solids = obj.solids()
        return float(sum(s.volume for s in solids))
    if isinstance(obj, Iterable):
        total = 0.0
        for item in obj:
            total += _shape_solids_volume(item)
        return total
    if hasattr(obj, "volume"):
        return float(obj.volume)
    return 0.0


def _fuse_all(shapes: list[b3d.Shape]) -> b3d.Shape:
    """Fuse a non-empty list of solids into a single clean solid."""
    result = shapes[0]
    for s in shapes[1:]:
        result = result.fuse(s)
    return result


def compute_bounding_box(shapes: Iterable[b3d.Shape]) -> BoundingBoxMM:
    """Compute tight axis-aligned bounding box (mm) enclosing all given shapes."""
    xmin = math.inf
    xmax = -math.inf
    ymin = math.inf
    ymax = -math.inf
    zmin = math.inf
    zmax = -math.inf
    found = False
    for sh in shapes:
        bb = sh.bounding_box()
        xmin = min(xmin, float(bb.min.X))
        xmax = max(xmax, float(bb.max.X))
        ymin = min(ymin, float(bb.min.Y))
        ymax = max(ymax, float(bb.max.Y))
        zmin = min(zmin, float(bb.min.Z))
        zmax = max(zmax, float(bb.max.Z))
        found = True
    if not found:
        raise ValueError("Cannot compute bounding box of empty shape collection")
    return BoundingBoxMM(xmin=xmin, xmax=xmax, ymin=ymin, ymax=ymax, zmin=zmin, zmax=zmax)


def _bboxes_overlap(a: b3d.BoundBox, b: b3d.BoundBox, tol: float = 1e-4) -> bool:
    return (
        a.max.X > b.min.X + tol
        and b.max.X > a.min.X + tol
        and a.max.Y > b.min.Y + tol
        and b.max.Y > a.min.Y + tol
        and a.max.Z > b.min.Z + tol
        and b.max.Z > a.min.Z + tol
    )


# =============================================================================
# Subassembly Builders
# =============================================================================
def _build_lower_frame() -> PartItem:
    """Build cross-shaped aluminum lower chassis frame (z = 24..108 mm, <= 452x452 mm)."""
    half_len = spec.LOWER_FRAME_OUTER_XY_MM / 2.0  # 226 mm
    arm_half_w = 105.0  # Arm width 210 mm -> corner distance 105*sqrt(2) = 148.5 mm
    z_bot_min = spec.LOWER_FRAME_Z_MIN_MM  # 24 mm
    z_bot_max = z_bot_min + spec.LOWER_FRAME_PLATE_THICKNESS_MM  # 30 mm
    z_top_max = spec.LOWER_FRAME_Z_MAX_MM  # 108 mm
    z_top_min = z_top_max - spec.LOWER_FRAME_PLATE_THICKNESS_MM  # 102 mm

    # Bottom cross plate
    bot_x = _box_from_bounds(-half_len, half_len, -arm_half_w, arm_half_w, z_bot_min, z_bot_max)
    bot_y = _box_from_bounds(-arm_half_w, arm_half_w, -half_len, half_len, z_bot_min, z_bot_max)
    # Top cross plate
    top_x = _box_from_bounds(-half_len, half_len, -arm_half_w, arm_half_w, z_top_min, z_top_max)
    top_y = _box_from_bounds(-arm_half_w, arm_half_w, -half_len, half_len, z_top_min, z_top_max)

    # 4 vertical end bulkheads at the tips of the cross arms (clear of electronics bay [-90, 90])
    w = spec.LOWER_FRAME_WALL_THICKNESS_MM  # 16 mm
    end_posts = [
        _box_from_bounds(half_len - w, half_len, -arm_half_w, arm_half_w, z_bot_max, z_top_min),
        _box_from_bounds(-half_len, -half_len + w, -arm_half_w, arm_half_w, z_bot_max, z_top_min),
        _box_from_bounds(-arm_half_w, arm_half_w, half_len - w, half_len, z_bot_max, z_top_min),
        _box_from_bounds(-arm_half_w, arm_half_w, -half_len, -half_len + w, z_bot_max, z_top_min),
    ]

    frame = _fuse_all([bot_x, bot_y, top_x, top_y, *end_posts])
    return PartItem(
        name="lower_frame",
        group="chassis",
        urdf_link="base_link",
        shape=frame,
        density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
        rgba=(0.30, 0.34, 0.38, 1.0),
    )


def _build_electronics_bay() -> PartItem:
    """Build central electronics keep-out volume (battery <= 24V, MCU, motor drivers)."""
    hx = spec.ELECTRONICS_BAY_X_MM / 2.0
    hy = spec.ELECTRONICS_BAY_Y_MM / 2.0
    zmin = spec.ELECTRONICS_BAY_Z_MIN_MM
    zmax = zmin + spec.ELECTRONICS_BAY_Z_MM
    bay = _box_from_bounds(-hx, hx, -hy, hy, zmin, zmax)
    return PartItem(
        name="electronics_bay",
        group="electronics",
        urdf_link="base_link",
        shape=bay,
        density_kg_m3=spec.DENSITY_PETG_KG_M3,
        target_mass_kg=spec.MASS_ELECTRONICS_BAY_KG,
        rgba=(0.15, 0.55, 0.85, 1.0),
    )


def _build_wheels_and_motors() -> list[PartItem]:
    """Build 4 omni wheels (Ø125 mm, 45 deg X-layout) and 4 inward drive motors."""
    items: list[PartItem] = []
    for wheel_name, angle_deg in spec.WHEEL_ANGLES_DEG.items():
        rad = math.radians(angle_deg)
        ux, uy = math.cos(rad), math.sin(rad)

        # Omni wheel cylinder: axis aligned radially outward at angle_deg
        wx = spec.WHEEL_RADIAL_OFFSET_MM * ux
        wy = spec.WHEEL_RADIAL_OFFSET_MM * uy
        wz = spec.WHEEL_RADIUS_MM
        wheel_solid = (
            b3d.Cylinder(radius=spec.WHEEL_RADIUS_MM, height=spec.WHEEL_WIDTH_MM)
            .rotate(b3d.Axis.Y, 90.0)
            .rotate(b3d.Axis.Z, angle_deg)
            .move(b3d.Location((wx, wy, wz)))
        )
        items.append(
            PartItem(
                name=wheel_name,
                group="drivetrain",
                urdf_link=f"{wheel_name}_link",
                shape=wheel_solid,
                density_kg_m3=spec.DENSITY_RUBBER_KG_M3,
                target_mass_kg=spec.MASS_OMNI_WHEEL_KG,
                rgba=(0.16, 0.16, 0.18, 1.0),
            )
        )

        # Drive motor cylinder radially inward from wheel (r = 155..215 mm)
        mx = spec.MOTOR_RADIAL_CENTER_MM * ux
        my = spec.MOTOR_RADIAL_CENTER_MM * uy
        mz = spec.WHEEL_RADIUS_MM
        motor_solid = (
            b3d.Cylinder(radius=spec.MOTOR_DIAMETER_MM / 2.0, height=spec.MOTOR_LENGTH_MM)
            .rotate(b3d.Axis.Y, 90.0)
            .rotate(b3d.Axis.Z, angle_deg)
            .move(b3d.Location((mx, my, mz)))
        )
        items.append(
            PartItem(
                name=f"motor_{wheel_name.split('_')[1]}",
                group="drivetrain",
                urdf_link="base_link",
                shape=motor_solid,
                density_kg_m3=spec.DENSITY_STEEL_KG_M3,
                target_mass_kg=spec.MASS_DRIVE_MOTOR_KG,
                rgba=(0.55, 0.58, 0.62, 1.0),
            )
        )
    return items


def _build_upper_frame() -> PartItem:
    """Build upper tier support columns (z=110..130) and main deck (z=132..142)."""
    half_col = spec.UPPER_COLUMN_SIZE_MM / 2.0
    columns = [
        _box_from_bounds(
            cx - half_col,
            cx + half_col,
            cy - half_col,
            cy + half_col,
            spec.UPPER_COLUMN_Z_MIN_MM,
            spec.UPPER_DECK_Z_MIN_MM,  # Meets deck underside cleanly at z=132 mm
        )
        for cx, cy in spec.UPPER_COLUMN_OFFSETS_XY_MM
    ]
    hx = spec.UPPER_DECK_X_MM / 2.0
    hy = spec.UPPER_DECK_Y_MM / 2.0
    deck_solid = _box_from_bounds(
        -hx, hx, -hy, hy, spec.UPPER_DECK_Z_MIN_MM, spec.UPPER_DECK_Z_MAX_MM
    )
    # 4 corner weight-relief pockets (keeps perimeter frame + central cross beams)
    pockets = [
        _box_from_bounds(sx * 70.0, sx * 195.0, sy * 70.0, sy * 195.0, spec.UPPER_DECK_Z_MIN_MM - 1.0, spec.UPPER_DECK_Z_MAX_MM + 1.0)
        if sx > 0 and sy > 0
        else _box_from_bounds(
            min(sx * 70.0, sx * 195.0),
            max(sx * 70.0, sx * 195.0),
            min(sy * 70.0, sy * 195.0),
            max(sy * 70.0, sy * 195.0),
            spec.UPPER_DECK_Z_MIN_MM - 1.0,
            spec.UPPER_DECK_Z_MAX_MM + 1.0,
        )
        for sx in (-1.0, 1.0)
        for sy in (-1.0, 1.0)
    ]
    deck = deck_solid
    for pkt in pockets:
        deck = deck.cut(pkt)
    upper = _fuse_all([deck, *columns])
    return PartItem(
        name="upper_frame",
        group="chassis",
        urdf_link="base_link",
        shape=upper,
        density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
        rgba=(0.45, 0.49, 0.54, 1.0),
    )


def _build_catapult(pose: spec.RobotPoseConfig) -> list[PartItem]:
    """Build +X front-center herbicide bottle throwing catapult.

    Splits hollow aluminum structure (mount + arm) and 3D-printed resin
    side-entry C-holder (both mapped to `catapult_link`).
    """
    px = spec.CATAPULT_PIVOT_X_MM
    py = spec.CATAPULT_PIVOT_Y_MM
    pz = spec.CATAPULT_PIVOT_Z_MM

    # Fixed mount base on upper deck (x = 55..165, y = -60..60, z = 138..198)
    base_plate = _box_from_bounds(
        px - spec.CATAPULT_MOUNT_WIDTH_X_MM / 2.0,
        px + spec.CATAPULT_MOUNT_WIDTH_X_MM / 2.0,
        -spec.CATAPULT_MOUNT_WIDTH_Y_MM / 2.0,
        spec.CATAPULT_MOUNT_WIDTH_Y_MM / 2.0,
        spec.CATAPULT_MOUNT_BASE_Z_MM,
        spec.CATAPULT_MOUNT_BASE_Z_MM + 12.0,
    )
    # Left & right pivot cheek brackets (clear of arm width 28 mm -> y = +/- 26..44)
    cheek_l = _box_from_bounds(
        px - 28.0, px + 28.0, 26.0, 44.0, spec.CATAPULT_MOUNT_BASE_Z_MM + 12.0, pz + 18.0
    )
    cheek_r = _box_from_bounds(
        px - 28.0, px + 28.0, -44.0, -26.0, spec.CATAPULT_MOUNT_BASE_Z_MM + 12.0, pz + 18.0
    )
    mount = _fuse_all([base_plate, cheek_l, cheek_r])

    # Rotating aluminum arm built in local frame where arm points along +X from origin
    arm_len = spec.CATAPULT_ARM_LENGTH_MM
    arm_bar = _box_from_bounds(
        -12.0,
        arm_len,
        -spec.CATAPULT_ARM_WIDTH_Y_MM / 2.0,
        spec.CATAPULT_ARM_WIDTH_Y_MM / 2.0,
        -spec.CATAPULT_ARM_DEPTH_MM / 2.0,
        spec.CATAPULT_ARM_DEPTH_MM / 2.0,
    )

    # 3D-printed side-entry C-holder at arm tip (bottle axis perpendicular to arm, open on +Y side)
    r_in = spec.CATAPULT_HOLDER_INNER_RADIUS_MM
    r_out = spec.CATAPULT_HOLDER_OUTER_RADIUS_MM
    h_cyl = spec.CATAPULT_HOLDER_HEIGHT_MM
    holder_cx = arm_len - 25.0
    holder_cz = spec.CATAPULT_ARM_DEPTH_MM / 2.0 + r_out - 4.0

    outer_cyl = b3d.Cylinder(radius=r_out, height=h_cyl).rotate(b3d.Axis.Y, 90.0)
    inner_cyl = b3d.Cylinder(radius=r_in, height=h_cyl + 4.0).rotate(b3d.Axis.Y, 90.0)
    # Cut side-entry slot along +Y so bottle slides in laterally
    slot = _box_from_bounds(-h_cyl, h_cyl, 0.0, r_out + 10.0, -r_in * 0.85, r_in * 0.85)
    c_ring = outer_cyl.cut(inner_cyl).cut(slot)

    # Bottom support plate on the -X face of the C-holder
    bottom_cap = (
        b3d.Cylinder(radius=r_out, height=spec.CATAPULT_HOLDER_BOTTOM_THICKNESS_MM)
        .rotate(b3d.Axis.Y, 90.0)
        .move(
            b3d.Location(
                (-h_cyl / 2.0 - spec.CATAPULT_HOLDER_BOTTOM_THICKNESS_MM / 2.0, 0.0, 0.0)
            )
        )
    )
    # Trim holder against arm_bar so the two separate material solids mate cleanly with 0 mm^3 overlap
    c_holder_local = c_ring.fuse(bottom_cap).move(b3d.Location((holder_cx, 0.0, holder_cz))).cut(
        arm_bar
    )

    # Rotate arm & holder in X-Z plane by -catapult_angle_deg about Y axis:
    # +90 deg elevation => +X rotates to +Z (right-hand rule around +Y sends +X to -Z)
    arm_world = arm_bar.rotate(b3d.Axis.Y, -pose.catapult_angle_deg).move(
        b3d.Location((px, py, pz))
    )
    holder_world = c_holder_local.rotate(b3d.Axis.Y, -pose.catapult_angle_deg).move(
        b3d.Location((px, py, pz))
    )

    structure = b3d.Compound(children=[mount, arm_world])
    return [
        PartItem(
            name="catapult_structure",
            group="catapult",
            urdf_link="catapult_link",
            shape=structure,
            density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
            rgba=(0.86, 0.42, 0.12, 1.0),
        ),
        PartItem(
            name="catapult_holder",
            group="catapult",
            urdf_link="catapult_link",
            shape=holder_world,
            density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
            rgba=(0.98, 0.56, 0.18, 1.0),
        ),
    ]


def _y_bounds(sign: float, y0: float, y1: float) -> tuple[float, float]:
    """Return ordered (ymin, ymax) after applying +1 (left) or -1 (right) mirror sign."""
    a, b = sign * y0, sign * y1
    return (a, b) if a <= b else (b, a)


def _fork_retract_ratio(value: bool | float) -> float:
    """Normalize a fork retraction flag/ratio into [0.0, 1.0]."""
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    ratio = float(value)
    if not (0.0 <= ratio <= 1.0):
        raise ValueError(f"Fork retract ratio must be in [0.0, 1.0], got {ratio}")
    return ratio


def sakura_slot_bottle_pose(
    side: str,
    slot_idx: int,
    slide_mm: float = 0.0,
    lift_mm: float = 0.0,
) -> tuple[float, float, float]:
    """Return nominal (cx_mm, cy_mm, z_bottom_mm) for a 3-tier sakura bottle in a hand slot."""
    if side not in ("left", "right"):
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    if slot_idx not in (0, 1, 2):
        raise ValueError(f"slot_idx must be 0, 1, or 2, got {slot_idx!r}")
    sign = 1.0 if side == "left" else -1.0
    cx = (slot_idx - 1) * spec.SAKURA_SLOT_PITCH_X_MM
    y_house_out = (
        spec.SAKURA_RAIL_Y_INNER_MM
        + spec.SAKURA_RAIL_DEPTH_Y_MM
        + spec.SAKURA_LIFT_CARRIAGE_DEPTH_Y_MM
        + spec.SAKURA_SLIDE_RAIL_MIN_Y_MM
        + spec.SAKURA_HOUSING_DEPTH_Y_MM
        + slide_mm
    )
    cy = sign * (y_house_out + spec.SAKURA_BOTTLE_OFFSET_Y_FROM_HOUSING_MM)
    z_fork_mid = spec.SAKURA_STOWED_FORK_Z_MM - lift_mm
    z_bottom = z_fork_mid - spec.SAKURA_FORK_NECK_Z_CENTER_MM
    return (cx, cy, z_bottom)


def build_sakura_bottle_solid(cx_mm: float, cy_mm: float, z_bottom_mm: float) -> b3d.Shape:
    """Build a 3-tier coaxial 500 ml sakura bottle solid (body + neck + cap/flange)."""
    body_r = spec.SAKURA_BOTTLE_BODY_DIAMETER_MM / 2.0
    body_h = spec.SAKURA_BOTTLE_BODY_HEIGHT_MM
    neck_r = spec.SAKURA_BOTTLE_NECK_DIAMETER_MM / 2.0
    neck_h = spec.SAKURA_BOTTLE_NECK_HEIGHT_MM
    cap_r = spec.SAKURA_BOTTLE_CAP_DIAMETER_MM / 2.0
    cap_h = spec.SAKURA_BOTTLE_CAP_HEIGHT_MM

    body = b3d.Cylinder(radius=body_r, height=body_h).move(
        b3d.Location((cx_mm, cy_mm, z_bottom_mm + body_h / 2.0))
    )
    neck = b3d.Cylinder(radius=neck_r, height=neck_h).move(
        b3d.Location((cx_mm, cy_mm, z_bottom_mm + body_h + neck_h / 2.0))
    )
    cap = b3d.Cylinder(radius=cap_r, height=cap_h).move(
        b3d.Location((cx_mm, cy_mm, z_bottom_mm + body_h + neck_h + cap_h / 2.0))
    )
    return _fuse_all([body, neck, cap])


def _build_sakura_hand(
    side: str,
    slide_mm: float,
    lift_mm: float,
    fork_retracted: spec.ForkStateTuple = (False, False, False),
) -> list[PartItem]:
    """Build one 3-bottle neck-hook sakura hand unit on +Y ('left') or -Y ('right').

    Physical kinematic chain (no floating subassemblies):
    1. `sakura_tower_{side}`: fixed Z-lift guide frame mounted flush on upper deck.
    2. `sakura_lift_{side}`: Z-lift carriage riding on the tower posts.
    3. `sakura_slide_rails_{side}` + `sakura_housing_{side}`: lateral slide rails
       bridging the lift carriage to the 3-slot fork manifold + lower open sway guide.
    4. `sakura_fork_{side}_{0,1,2}`: 3 independent sliding U-forks that hook under
       the bottle cap/flange (Ø34 mm) around the neck (Ø28 mm) and retract individually
       for straight-down gravity drop without any clamping arm.
    """
    if side not in ("left", "right"):
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    if len(fork_retracted) != spec.SAKURA_SLOT_COUNT:
        raise ValueError(
            f"fork_retracted must have {spec.SAKURA_SLOT_COUNT} entries, got {len(fork_retracted)}"
        )

    sign = 1.0 if side == "left" else -1.0
    group_name = f"sakura_hand_{side}"

    # 1. Fixed Z-lift tower mounted directly on upper deck (y = 195..215, z = 138..396)
    y_rail_in = spec.SAKURA_RAIL_Y_INNER_MM
    y_rail_out = y_rail_in + spec.SAKURA_RAIL_DEPTH_Y_MM  # 215 mm
    half_rx = spec.SAKURA_RAIL_WIDTH_X_MM / 2.0  # 132 mm
    post_w = spec.SAKURA_RAIL_POST_X_MM  # 18 mm -> open window x in [-114, +114]
    z_base = spec.SAKURA_BASE_Z_MM  # 138 mm
    z_top = z_base + spec.SAKURA_RAIL_HEIGHT_MM  # 396 mm
    ry0, ry1 = _y_bounds(sign, y_rail_in, y_rail_out)

    post_f = _box_from_bounds(half_rx - post_w, half_rx, ry0, ry1, z_base, z_top)
    post_r = _box_from_bounds(-half_rx, -half_rx + post_w, ry0, ry1, z_base, z_top)
    tie_b = _box_from_bounds(-half_rx, half_rx, ry0, ry1, z_base, z_base + 16.0)
    tie_t = _box_from_bounds(-half_rx, half_rx, ry0, ry1, z_top - 16.0, z_top)
    tower_shape = _fuse_all([post_f, post_r, tie_b, tie_t])

    # 2. Moving Z-lift carriage riding on outer face of tower (y = 215..227)
    z_fork_mid = spec.SAKURA_STOWED_FORK_Z_MM - lift_mm
    y_lift_in = y_rail_out  # 215 mm
    y_lift_out = y_lift_in + spec.SAKURA_LIFT_CARRIAGE_DEPTH_Y_MM  # 227 mm
    ly0, ly1 = _y_bounds(sign, y_lift_in, y_lift_out)
    # Crossbar sits below the fork plane (z_fork_mid - 30 .. z_fork_mid - 12) so retracted forks clear it
    lift_carriage = _box_from_bounds(
        -half_rx, half_rx, ly0, ly1, z_fork_mid - 30.0, z_fork_mid - 12.0
    )

    # 3a. Lateral slide rails (aluminum) bridging lift carriage to fork housing continuously
    y_house_in = y_lift_out + spec.SAKURA_SLIDE_RAIL_MIN_Y_MM + slide_mm  # 235 + slide
    y_house_out = y_house_in + spec.SAKURA_HOUSING_DEPTH_Y_MM  # 255 + slide
    sry0, sry1 = _y_bounds(sign, y_lift_out, y_house_in)
    rail_f = _box_from_bounds(114.0, 126.0, sry0, sry1, z_fork_mid - 28.0, z_fork_mid - 14.0)
    rail_r = _box_from_bounds(-126.0, -114.0, sry0, sry1, z_fork_mid - 28.0, z_fork_mid - 14.0)
    slide_rails = b3d.Compound(children=[rail_f, rail_r])

    # 3b. 3D-printed 3-slot fork housing manifold + lower open sway guide (no clamping arm)
    hy0, hy1 = _y_bounds(sign, y_house_in, y_house_out)
    half_fork_z = spec.SAKURA_FORK_THICKNESS_Z_MM / 2.0  # 4 mm
    housing_base = _box_from_bounds(
        -126.0, 126.0, hy0, hy1, z_fork_mid - 28.0, z_fork_mid - half_fork_z
    )
    # 4 vertical guide ribs framing the 3 fork channels (clear of fork outer width +/-27 mm)
    guide_ribs = [
        _box_from_bounds(x0, x1, hy0, hy1, z_fork_mid - half_fork_z, z_fork_mid + half_fork_z + 2.0)
        for x0, x1 in ((-114.0, -110.0), (-43.0, -39.0), (39.0, 43.0), (110.0, 114.0))
    ]

    # Lower open sway guide at mid-body height (non-contact rear rest, open outward for free drop)
    z_guide_mid = z_fork_mid - spec.SAKURA_SWAY_GUIDE_Z_BELOW_FORK_MM
    z_guide_bot = z_guide_mid - 8.0
    z_guide_top = z_guide_mid + 8.0
    dy0, dy1 = _y_bounds(sign, y_house_out - 12.0, y_house_out)
    drop_f = _box_from_bounds(116.0, 124.0, dy0, dy1, z_guide_bot, z_fork_mid - 28.0)
    drop_r = _box_from_bounds(-124.0, -116.0, dy0, dy1, z_guide_bot, z_fork_mid - 28.0)
    # Rear horizontal bar + shallow non-contact pads (staying 2 mm clear of Ø67 mm bottle body)
    y_bottle = y_house_out + spec.SAKURA_BOTTLE_OFFSET_Y_FROM_HOUSING_MM  # 297 + slide
    y_body_inner = y_bottle - spec.SAKURA_BOTTLE_BODY_DIAMETER_MM / 2.0  # 263.5 + slide
    y_guide_face = y_body_inner - spec.SAKURA_SWAY_GUIDE_CLEARANCE_MM  # 261.5 + slide
    gy0, gy1 = _y_bounds(sign, y_house_out - 10.0, y_guide_face)
    sway_bar = _box_from_bounds(-124.0, 124.0, gy0, gy1, z_guide_bot, z_guide_top)

    housing_shape = _fuse_all([housing_base, *guide_ribs, drop_f, drop_r, sway_bar])

    # 4. Three independent sliding U-forks (neck-hook, straight-down release)
    half_slot = spec.SAKURA_FORK_SLOT_WIDTH_MM / 2.0  # 15 mm
    tine_w = spec.SAKURA_FORK_TINE_WIDTH_MM  # 12 mm
    outer_x = half_slot + tine_w  # 27 mm
    y_stem_in_hold = y_house_in + 2.0  # 237 + slide
    y_groove_back_hold = y_bottle - spec.SAKURA_FORK_GROOVE_BACK_OFFSET_MM  # 281 + slide
    y_tip_hold = y_bottle + spec.SAKURA_FORK_TIP_PAST_CENTER_MM  # 321 + slide

    fork_items: list[PartItem] = []
    for slot_idx in range(spec.SAKURA_SLOT_COUNT):
        cx = (slot_idx - 1) * spec.SAKURA_SLOT_PITCH_X_MM
        retract_mm = _fork_retract_ratio(fork_retracted[slot_idx]) * spec.SAKURA_FORK_RETRACT_STROKE_MM
        stem_y0, stem_y1 = _y_bounds(sign, y_stem_in_hold - retract_mm, y_groove_back_hold - retract_mm)
        tine_y0, tine_y1 = _y_bounds(sign, y_groove_back_hold - retract_mm, y_tip_hold - retract_mm)
        fz0, fz1 = z_fork_mid - half_fork_z, z_fork_mid + half_fork_z

        stem = _box_from_bounds(cx - outer_x, cx + outer_x, stem_y0, stem_y1, fz0, fz1)
        tine_pos = _box_from_bounds(cx + half_slot, cx + outer_x, tine_y0, tine_y1, fz0, fz1)
        tine_neg = _box_from_bounds(cx - outer_x, cx - half_slot, tine_y0, tine_y1, fz0, fz1)
        fork_solid = _fuse_all([stem, tine_pos, tine_neg])

        fork_items.append(
            PartItem(
                name=f"sakura_fork_{side}_{slot_idx}",
                group=group_name,
                urdf_link=f"sakura_fork_{side}_{slot_idx}_link",
                shape=fork_solid,
                density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
                rgba=(0.98, 0.52, 0.74, 1.0),
            )
        )

    return [
        PartItem(
            name=f"sakura_tower_{side}",
            group=group_name,
            urdf_link=f"sakura_tower_{side}_link",
            shape=tower_shape,
            density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
            rgba=(0.68, 0.30, 0.48, 1.0),
        ),
        PartItem(
            name=f"sakura_lift_{side}",
            group=group_name,
            urdf_link=f"sakura_lift_{side}_link",
            shape=lift_carriage,
            density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
            rgba=(0.78, 0.34, 0.56, 1.0),
        ),
        PartItem(
            name=f"sakura_slide_rails_{side}",
            group=group_name,
            urdf_link=f"sakura_carriage_{side}_link",
            shape=slide_rails,
            density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
            rgba=(0.72, 0.36, 0.54, 1.0),
        ),
        PartItem(
            name=f"sakura_housing_{side}",
            group=group_name,
            urdf_link=f"sakura_carriage_{side}_link",
            shape=housing_shape,
            density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
            rgba=(0.92, 0.40, 0.64, 1.0),
        ),
        *fork_items,
    ]


def _build_dice_rotator(pose: spec.RobotPoseConfig) -> list[PartItem]:
    """Build -X rear dice rotation unit (hollow aluminum tower + 3D-printed clamp)."""
    # Fixed Z-lift tower on rear of upper deck (x = -188..-160, y = -100..100, z = 138..348)
    x_in = spec.DICE_TOWER_X_INNER_MM
    x_out = x_in - spec.DICE_TOWER_DEPTH_X_MM  # -188 mm
    half_y = spec.DICE_TOWER_WIDTH_Y_MM / 2.0  # 100 mm
    z_base = spec.DICE_BASE_Z_MM
    z_top = z_base + spec.DICE_TOWER_HEIGHT_MM

    post_l = _box_from_bounds(x_out, x_in, half_y - 18.0, half_y, z_base, z_top)
    post_r = _box_from_bounds(x_out, x_in, -half_y, -half_y + 18.0, z_base, z_top)
    tie_b = _box_from_bounds(x_out, x_in, -half_y, half_y, z_base, z_base + 16.0)
    tie_t = _box_from_bounds(x_out, x_in, -half_y, half_y, z_top - 16.0, z_top)
    tower = _fuse_all([post_l, post_r, tie_b, tie_t])

    # Rotating wrist + parallel clamp built in local frame pointing along -X from wrist pivot
    # Local origin = wrist pivot. Back plate at x = [-18, 0], jaws at x = [-163, -18].
    t_back = spec.DICE_CLAMP_BACK_THICKNESS_MM
    half_open = spec.DICE_CLAMP_OPENING_MM / 2.0  # 80 mm (fits 150 mm sponge cube)
    t_jaw = spec.DICE_CLAMP_JAW_THICKNESS_MM
    l_jaw = spec.DICE_CLAMP_JAW_LENGTH_MM
    half_h = spec.DICE_CLAMP_JAW_HEIGHT_MM / 2.0

    back_bar = _box_from_bounds(
        -t_back, 0.0, -(half_open + t_jaw), half_open + t_jaw, -half_h, half_h
    )
    jaw_l = _box_from_bounds(
        -(t_back + l_jaw), -t_back, half_open, half_open + t_jaw, -half_h, half_h
    )
    jaw_r = _box_from_bounds(
        -(t_back + l_jaw), -t_back, -(half_open + t_jaw), -half_open, -half_h, half_h
    )
    wrist_hub = (
        b3d.Cylinder(radius=22.0, height=24.0)
        .rotate(b3d.Axis.Y, 90.0)
        .move(b3d.Location((12.0, 0.0, 0.0)))
    )
    clamp_local = _fuse_all([back_bar, jaw_l, jaw_r, wrist_hub])

    # Apply 1-axis wrist roll about local X, then pitch up by dice_deploy_angle_deg about Y:
    # Right-hand rule around +Y rotates -X toward +Z for positive angle.
    pivot_x = spec.DICE_WRIST_OFFSET_X_MM  # -210 mm
    pivot_z = spec.DICE_STOWED_PIVOT_Z_MM - pose.dice_lift_mm
    clamp_world = (
        clamp_local.rotate(b3d.Axis.X, pose.dice_wrist_roll_deg)
        .rotate(b3d.Axis.Y, pose.dice_deploy_angle_deg)
        .move(b3d.Location((pivot_x, 0.0, pivot_z)))
    )

    # Clear of upper deck (x=-230) when deployed horizontally with roll: shift rearward when deployed
    if pose.dice_deploy_angle_deg < 45.0:
        clamp_world = clamp_world.move(b3d.Location((-55.0, 0.0, 0.0)))

    return [
        PartItem(
            name="dice_tower",
            group="dice_rotator",
            urdf_link="dice_rotator_link",
            shape=tower,
            density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
            rgba=(0.18, 0.56, 0.40, 1.0),
        ),
        PartItem(
            name="dice_clamp",
            group="dice_rotator",
            urdf_link="dice_rotator_link",
            shape=clamp_world,
            density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
            rgba=(0.24, 0.72, 0.52, 1.0),
        ),
    ]


def build_robot_assembly(pose: spec.RobotPoseConfig | str = "stowed") -> RobotAssembly:
    """Build the full parametric robot CAD assembly in the specified pose."""
    if isinstance(pose, str):
        if pose not in spec.PRESET_POSES:
            raise KeyError(f"Unknown preset pose {pose!r}. Available: {sorted(spec.PRESET_POSES)}")
        pose_cfg = spec.PRESET_POSES[pose]
    else:
        pose_cfg = pose

    parts: list[PartItem] = [
        _build_lower_frame(),
        _build_electronics_bay(),
        *_build_wheels_and_motors(),
        _build_upper_frame(),
        *_build_catapult(pose_cfg),
        *_build_sakura_hand(
            "left",
            pose_cfg.sakura_left_slide_mm,
            pose_cfg.sakura_left_lift_mm,
            pose_cfg.sakura_left_fork_retracted,
        ),
        *_build_sakura_hand(
            "right",
            pose_cfg.sakura_right_slide_mm,
            pose_cfg.sakura_right_lift_mm,
            pose_cfg.sakura_right_fork_retracted,
        ),
        *_build_dice_rotator(pose_cfg),
    ]
    return RobotAssembly(pose=pose_cfg, parts=tuple(parts))


def compute_shape_intersection_volume_mm3(shape_a: b3d.Shape, shape_b: b3d.Shape) -> float:
    """Compute exact 3D Boolean intersection volume (mm^3) between two shapes."""
    if not _bboxes_overlap(shape_a.bounding_box(), shape_b.bounding_box()):
        return 0.0
    return _shape_solids_volume(shape_a.intersect(shape_b))


def compute_sakura_fork_cap_xy_overlap_mm2(
    fork_shape: b3d.Shape,
    bottle_cx_mm: float,
    bottle_cy_mm: float,
) -> float:
    """Compute XY projected overlap area (mm^2) between a U-fork and the Ø34 mm bottle cap.

    Extrudes the cap circle across the fork's Z span and divides the resulting
    Boolean intersection volume by the fork's Z thickness to get exact XY overlap area.
    """
    bb = fork_shape.bounding_box()
    z_min = float(bb.min.Z)
    z_max = float(bb.max.Z)
    z_thickness = z_max - z_min
    if z_thickness <= 0.0:
        return 0.0
    cap_prism = b3d.Cylinder(
        radius=spec.SAKURA_BOTTLE_CAP_DIAMETER_MM / 2.0,
        height=z_thickness,
    ).move(b3d.Location((bottle_cx_mm, bottle_cy_mm, 0.5 * (z_min + z_max))))
    vol = compute_shape_intersection_volume_mm3(fork_shape, cap_prism)
    return vol / z_thickness


# =============================================================================
# Geometric & Physical Verification Functions
# =============================================================================
def check_interferences(
    assembly: RobotAssembly,
    tolerance_mm3: float = spec.INTERFERENCE_TOLERANCE_MM3,
) -> list[InterferenceResult]:
    """Check Boolean 3D intersection volume across all pairs of independent parts."""
    parts = assembly.parts
    bboxes = [p.shape.bounding_box() for p in parts]
    interferences: list[InterferenceResult] = []
    n = len(parts)
    for i in range(n):
        for j in range(i + 1, n):
            if not _bboxes_overlap(bboxes[i], bboxes[j]):
                continue
            inter = parts[i].shape.intersect(parts[j].shape)
            vol = _shape_solids_volume(inter)
            if vol >= tolerance_mm3:
                interferences.append(
                    InterferenceResult(
                        part_a=parts[i].name,
                        part_b=parts[j].name,
                        volume_mm3=vol,
                    )
                )
    return interferences


def compute_lower_tier_xy_bbox(
    assembly: RobotAssembly,
    z_cut_mm: float = spec.LOWER_TIER_Z_MAX_MM,
) -> BoundingBoxMM:
    """Compute exact XY bounding box of all geometry intersecting z in [0, z_cut_mm]."""
    slab = _box_from_bounds(-1000.0, 1000.0, -1000.0, 1000.0, -1.0, z_cut_mm)
    slab_bb = slab.bounding_box()
    sliced_shapes: list[b3d.Shape] = []
    for part in assembly.parts:
        if not _bboxes_overlap(part.shape.bounding_box(), slab_bb):
            continue
        inter = part.shape.intersect(slab)
        if _shape_solids_volume(inter) > 1e-3:
            if hasattr(inter, "solids"):
                sliced_shapes.extend(inter.solids())
            elif isinstance(inter, Iterable):
                for s in inter:
                    if hasattr(s, "solids"):
                        sliced_shapes.extend(s.solids())
    return compute_bounding_box(sliced_shapes)


def compute_part_mass_properties(part: PartItem) -> MassProperties:
    """Compute mass (kg), CoG (m), and inertia tensor (kg*m^2) about CoG for one PartItem."""
    rho = part.effective_density_kg_m3
    solids = list(part.shape.solids())
    if not solids:
        raise ValueError(f"Part {part.name!r} contains no solids")

    masses: list[float] = []
    cogs: list[tuple[float, float, float]] = []
    inertias: list[list[list[float]]] = []

    for s in solids:
        vol_mm3 = float(s.volume)
        m_kg = vol_mm3 * MM3_TO_M3 * rho
        c = s.center(b3d.CenterOf.MASS)
        cx, cy, cz = float(c.X) * MM_TO_M, float(c.Y) * MM_TO_M, float(c.Z) * MM_TO_M
        moi = s.matrix_of_inertia  # 3x3 list in mm^5 for unit density
        scale = MM5_TO_M5 * rho
        i_mat = [[float(moi[r][col]) * scale for col in range(3)] for r in range(3)]
        masses.append(m_kg)
        cogs.append((cx, cy, cz))
        inertias.append(i_mat)

    return _combine_mass_properties(masses, cogs, inertias)


def _combine_mass_properties(
    masses: list[float],
    cogs: list[tuple[float, float, float]],
    inertias: list[list[list[float]]],
) -> MassProperties:
    """Combine multiple rigid bodies using the parallel-axis theorem."""
    total_mass = sum(masses)
    if total_mass <= 0.0:
        raise ValueError("Total mass must be positive")

    cx = sum(m * c[0] for m, c in zip(masses, cogs)) / total_mass
    cy = sum(m * c[1] for m, c in zip(masses, cogs)) / total_mass
    cz = sum(m * c[2] for m, c in zip(masses, cogs)) / total_mass

    I = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    for m, (x, y, z), i_local in zip(masses, cogs, inertias):
        dx, dy, dz = x - cx, y - cy, z - cz
        r2 = dx * dx + dy * dy + dz * dz
        d = (dx, dy, dz)
        for r in range(3):
            for col in range(3):
                shift = m * ((r2 if r == col else 0.0) - d[r] * d[col])
                I[r][col] += i_local[r][col] + shift

    return MassProperties(
        mass_kg=total_mass,
        cog_m=(cx, cy, cz),
        ixx=I[0][0],
        iyy=I[1][1],
        izz=I[2][2],
        ixy=0.5 * (I[0][1] + I[1][0]),
        ixz=0.5 * (I[0][2] + I[2][0]),
        iyz=0.5 * (I[1][2] + I[2][1]),
    )


def compute_mass_properties(parts: Iterable[PartItem]) -> MassProperties:
    """Compute combined mass, CoG (m), and inertia tensor (kg*m^2) for a set of parts."""
    masses: list[float] = []
    cogs: list[tuple[float, float, float]] = []
    inertias: list[list[list[float]]] = []
    for p in parts:
        mp = compute_part_mass_properties(p)
        masses.append(mp.mass_kg)
        cogs.append(mp.cog_m)
        inertias.append([list(row) for row in mp.as_matrix()])
    return _combine_mass_properties(masses, cogs, inertias)


def compute_link_mass_properties(assembly: RobotAssembly) -> dict[str, MassProperties]:
    """Compute mass properties grouped by URDF link name."""
    links: dict[str, list[PartItem]] = {}
    for p in assembly.parts:
        links.setdefault(p.urdf_link, []).append(p)
    return {link_name: compute_mass_properties(items) for link_name, items in links.items()}


def is_cog_within_support_polygon(
    cog_m: tuple[float, float, float],
    margin_mm: float = spec.COG_STABILITY_MARGIN_MM,
) -> bool:
    """Check if XY CoG lies inside the 4-wheel contact square with safety margin."""
    limit_mm = spec.WHEEL_XY_OFFSET_MM - margin_mm
    x_mm = cog_m[0] * 1000.0
    y_mm = cog_m[1] * 1000.0
    return abs(x_mm) <= limit_mm and abs(y_mm) <= limit_mm
