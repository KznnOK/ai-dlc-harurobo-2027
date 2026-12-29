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

    # 4 vertical end bulkheads at the tips of the cross arms (clear of electronics bay [-90, 90]).
    # The +X and -X bulkheads leave an open 150 mm central window (|y| <= 75 mm) for dual 2D LiDARs.
    w = spec.LOWER_FRAME_WALL_THICKNESS_MM
    win_y = spec.LOWER_FRAME_LIDAR_WINDOW_HALF_Y_MM
    end_posts = [
        # +X left/right corner posts
        _box_from_bounds(half_len - w, half_len, win_y, arm_half_w, z_bot_max, z_top_min),
        _box_from_bounds(half_len - w, half_len, -arm_half_w, -win_y, z_bot_max, z_top_min),
        # -X left/right corner posts
        _box_from_bounds(-half_len, -half_len + w, win_y, arm_half_w, z_bot_max, z_top_min),
        _box_from_bounds(-half_len, -half_len + w, -arm_half_w, -win_y, z_bot_max, z_top_min),
        # +Y and -Y solid end bulkheads
        _box_from_bounds(-arm_half_w, arm_half_w, half_len - w, half_len, z_bot_max, z_top_min),
        _box_from_bounds(-arm_half_w, arm_half_w, -half_len, -half_len + w, z_bot_max, z_top_min),
    ]

    frame = _fuse_all([bot_x, bot_y, top_x, top_y, *end_posts])

    # Clean bottom-plate cutouts for the two orthogonal Ø38 mm measuring wheels
    ox_x, ox_y, _ = spec.ODOM_WHEEL_X_POS_MM
    oy_x, oy_y, _ = spec.ODOM_WHEEL_Y_POS_MM
    hl = spec.ODOM_POD_CUTOUT_HALF_LONG_MM
    hw = spec.ODOM_POD_CUTOUT_HALF_WIDE_MM
    cut_odom_x = _box_from_bounds(ox_x - hl, ox_x + hl, ox_y - hw, ox_y + hw, z_bot_min - 1.0, z_bot_max + 1.0)
    cut_odom_y = _box_from_bounds(oy_x - hw, oy_x + hw, oy_y - hl, oy_y + hl, z_bot_min - 1.0, z_bot_max + 1.0)
    frame = frame.cut(cut_odom_x).cut(cut_odom_y)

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


def _build_localization_sensors() -> list[PartItem]:
    """Build orthogonal measuring wheels, IMU, and front/rear 2D LiDARs in lower tier."""
    items: list[PartItem] = []

    # 1. X-axis measuring wheel pod (rolls along robot +X, axle along +Y)
    ox_x, ox_y, ox_z = spec.ODOM_WHEEL_X_POS_MM
    wheel_x = (
        b3d.Cylinder(radius=spec.ODOM_WHEEL_RADIUS_MM, height=spec.ODOM_WHEEL_WIDTH_MM)
        .rotate(b3d.Axis.X, 90.0)
        .move(b3d.Location((ox_x, ox_y, ox_z)))
    )
    enc_x = _box_from_bounds(ox_x - 15.0, ox_x + 15.0, ox_y + 12.0, ox_y + 34.0, 30.0, 54.0)
    items.append(
        PartItem(
            name="odom_wheel_x",
            group="sensors",
            urdf_link="odom_wheel_x_link",
            shape=b3d.Compound(children=[wheel_x, enc_x]),
            density_kg_m3=spec.DENSITY_POM_KG_M3,
            target_mass_kg=spec.MASS_ODOM_WHEEL_POD_KG,
            rgba=(0.95, 0.72, 0.12, 1.0),
        )
    )

    # 2. Y-axis measuring wheel pod (rolls along robot +Y, axle along +X)
    oy_x, oy_y, oy_z = spec.ODOM_WHEEL_Y_POS_MM
    wheel_y = (
        b3d.Cylinder(radius=spec.ODOM_WHEEL_RADIUS_MM, height=spec.ODOM_WHEEL_WIDTH_MM)
        .rotate(b3d.Axis.Y, 90.0)
        .move(b3d.Location((oy_x, oy_y, oy_z)))
    )
    enc_y = _box_from_bounds(oy_x + 12.0, oy_x + 34.0, oy_y - 15.0, oy_y + 15.0, 30.0, 54.0)
    items.append(
        PartItem(
            name="odom_wheel_y",
            group="sensors",
            urdf_link="odom_wheel_y_link",
            shape=b3d.Compound(children=[wheel_y, enc_y]),
            density_kg_m3=spec.DENSITY_POM_KG_M3,
            target_mass_kg=spec.MASS_ODOM_WHEEL_POD_KG,
            rgba=(0.95, 0.72, 0.12, 1.0),
        )
    )

    # 3. 6-DoF IMU module in -X arm cavity
    ix, iy, iz = spec.IMU_POS_MM
    isx, isy, isz = spec.IMU_SIZE_XYZ_MM
    imu_box = _box_from_bounds(
        ix - 0.5 * isx, ix + 0.5 * isx,
        iy - 0.5 * isy, iy + 0.5 * isy,
        iz - 0.5 * isz, iz + 0.5 * isz,
    )
    items.append(
        PartItem(
            name="imu_sensor",
            group="sensors",
            urdf_link="imu_link",
            shape=imu_box,
            density_kg_m3=spec.DENSITY_PETG_KG_M3,
            target_mass_kg=spec.MASS_IMU_KG,
            rgba=(0.18, 0.78, 0.90, 1.0),
        )
    )

    # 4. Dual 2D LiDARs (+X front & -X rear) at laser plane z = 70 mm
    for name, link_name, pos in (
        ("lidar_front", "lidar_front_link", spec.LIDAR_FRONT_POS_MM),
        ("lidar_rear", "lidar_rear_link", spec.LIDAR_REAR_POS_MM),
    ):
        lidar_cyl = b3d.Cylinder(
            radius=spec.LIDAR_RADIUS_MM,
            height=spec.LIDAR_HEIGHT_MM,
        ).move(b3d.Location(pos))
        items.append(
            PartItem(
                name=name,
                group="sensors",
                urdf_link=link_name,
                shape=lidar_cyl,
                density_kg_m3=spec.DENSITY_PETG_KG_M3,
                target_mass_kg=spec.MASS_LIDAR_KG,
                rgba=(0.12, 0.22, 0.36, 1.0),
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


def herbicide_bottle_hold_z_mm() -> float:
    """Return Z height (mm) on an upright floor bottle aligned with arm radius R at pickup."""
    return spec.HERBICIDE_PIVOT_Z_MM + spec.HERBICIDE_ARM_RADIUS_MM * math.sin(
        math.radians(spec.HERBICIDE_PICKUP_ANGLE_DEG)
    )


def herbicide_clamp_hinge_arm_local(side: str = "left") -> tuple[float, float, float]:
    """Return clamp jaw hinge position (x, y, z) in `herbicide_arm_link` local frame (mm)."""
    if side not in ("left", "right"):
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    sign = 1.0 if side == "left" else -1.0
    theta_p = math.radians(spec.HERBICIDE_PICKUP_ANGLE_DEG)
    dx = spec.HERBICIDE_CLAMP_HINGE_X_REL_MM
    z_mid = 0.5 * (spec.HERBICIDE_CLAMP_Z_MIN_MM + spec.HERBICIDE_CLAMP_Z_MAX_MM)
    dz = z_mid - herbicide_bottle_hold_z_mm()
    # Bottle-frame to arm-local rotation is R_y(+theta_p):
    #   u = R + dx*cos(theta_p) + dz*sin(theta_p)
    #   w = -dx*sin(theta_p) + dz*cos(theta_p)
    hx = spec.HERBICIDE_ARM_RADIUS_MM + dx * math.cos(theta_p) + dz * math.sin(theta_p)
    hy = sign * spec.HERBICIDE_CLAMP_HINGE_Y_MM
    hz = -dx * math.sin(theta_p) + dz * math.cos(theta_p)
    return (hx, hy, hz)


def _bottle_frame_to_arm_local(shape: b3d.Shape) -> b3d.Shape:
    """Transform a shape from upright bottle frame (origin at floor bottle center) to arm local."""
    z_hold = herbicide_bottle_hold_z_mm()
    return (
        shape.move(b3d.Location((0.0, 0.0, -z_hold)))
        .rotate(b3d.Axis.Y, spec.HERBICIDE_PICKUP_ANGLE_DEG)
        .move(b3d.Location((spec.HERBICIDE_ARM_RADIUS_MM, 0.0, 0.0)))
    )


def _arm_local_to_world(shape: b3d.Shape, elevation_deg: float) -> b3d.Shape:
    """Transform a shape from `herbicide_arm_link` local frame to robot world frame."""
    # Right-hand rule around +Y: rotating by -elevation_deg lifts +X toward +Z.
    return shape.rotate(b3d.Axis.Y, -elevation_deg).move(
        b3d.Location(
            (spec.HERBICIDE_PIVOT_X_MM, spec.HERBICIDE_PIVOT_Y_MM, spec.HERBICIDE_PIVOT_Z_MM)
        )
    )


def build_herbicide_bottle_solid(
    elevation_deg: float = spec.HERBICIDE_PICKUP_ANGLE_DEG,
    tangent_release_mm: float = 0.0,
) -> b3d.Shape:
    """Build the 3-tier 500 ml herbicide bottle solid seated in the cradle at `elevation_deg`.

    At `elevation_deg == HERBICIDE_PICKUP_ANGLE_DEG` and `tangent_release_mm == 0`,
    the bottle stands strictly upright with its base on the floor plane (z = 0 mm).
    Positive `tangent_release_mm` translates the bottle out along the open release
    direction (-X in the bottle frame) to verify interference-free exit.
    """
    body_r = spec.HERBICIDE_BOTTLE_BODY_DIAMETER_MM / 2.0
    body_h = spec.HERBICIDE_BOTTLE_BODY_HEIGHT_MM
    neck_r = spec.HERBICIDE_BOTTLE_NECK_DIAMETER_MM / 2.0
    neck_h = spec.HERBICIDE_BOTTLE_NECK_HEIGHT_MM
    cap_r = spec.HERBICIDE_BOTTLE_CAP_DIAMETER_MM / 2.0
    cap_h = spec.HERBICIDE_BOTTLE_CAP_HEIGHT_MM

    body = b3d.Cylinder(radius=body_r, height=body_h).move(
        b3d.Location((-tangent_release_mm, 0.0, body_h / 2.0))
    )
    neck = b3d.Cylinder(radius=neck_r, height=neck_h).move(
        b3d.Location((-tangent_release_mm, 0.0, body_h + neck_h / 2.0))
    )
    cap = b3d.Cylinder(radius=cap_r, height=cap_h).move(
        b3d.Location((-tangent_release_mm, 0.0, body_h + neck_h + cap_h / 2.0))
    )
    bottle_upright = _fuse_all([body, neck, cap])
    bottle_arm = _bottle_frame_to_arm_local(bottle_upright)
    return _arm_local_to_world(bottle_arm, elevation_deg)


def compute_herbicide_neck_hook_cap_overlap_mm2(
    cradle_shape: b3d.Shape,
    elevation_deg: float = spec.HERBICIDE_PICKUP_ANGLE_DEG,
) -> float:
    """Compute projected overlap area (mm^2) between the neck-hook U-groove and Ø34 mm cap.

    Projects the Ø34 mm cap cylinder along the bottle axis across the neck-hook plate
    thickness (z = 186..194 mm) and divides the exact 3D Boolean intersection volume
    by the plate thickness. Positive area proves centrifugal retention against pull-out.
    """
    z0 = spec.HERBICIDE_CRADLE_NECK_HOOK_Z_MIN_MM
    z1 = spec.HERBICIDE_CRADLE_NECK_HOOK_Z_MAX_MM
    thickness = z1 - z0
    if thickness <= 0.0:
        return 0.0
    cap_prism_bottle = b3d.Cylinder(
        radius=spec.HERBICIDE_BOTTLE_CAP_DIAMETER_MM / 2.0,
        height=thickness,
    ).move(b3d.Location((0.0, 0.0, 0.5 * (z0 + z1))))
    cap_prism_world = _arm_local_to_world(_bottle_frame_to_arm_local(cap_prism_bottle), elevation_deg)
    vol = compute_shape_intersection_volume_mm3(cradle_shape, cap_prism_world)
    return vol / thickness


def transform_shape_to_link_frame(
    shape: b3d.Shape,
    urdf_link: str,
    pose: spec.RobotPoseConfig,
) -> b3d.Shape:
    """Transform a world-frame part shape into its URDF link local coordinate frame.

    Fixed and prismatic links use the robot body frame directly. Revolute links of the
    herbicide mechanism are expressed in their joint-centered local frames so URDF
    revolute joints rotate cleanly about their physical pivot axes.
    Uses non-mutating `.moved()` so caller-owned shapes in `RobotAssembly` are never modified.
    """
    if urdf_link == "herbicide_arm_link":
        return shape.moved(
            b3d.Location(
                (-spec.HERBICIDE_PIVOT_X_MM, -spec.HERBICIDE_PIVOT_Y_MM, -spec.HERBICIDE_PIVOT_Z_MM)
            )
        ).rotate(b3d.Axis.Y, pose.herbicide_angle_deg)

    if urdf_link in ("herbicide_clamp_left_link", "herbicide_clamp_right_link"):
        side = "left" if urdf_link.endswith("_left_link") else "right"
        arm_shape = transform_shape_to_link_frame(shape, "herbicide_arm_link", pose)
        hx, hy, hz = herbicide_clamp_hinge_arm_local(side)
        # Inverse of R_y(+theta_p) followed by Z-axis jaw opening rotation
        local = (
            arm_shape.moved(b3d.Location((-hx, -hy, -hz)))
            .rotate(b3d.Axis.Y, -spec.HERBICIDE_PICKUP_ANGLE_DEG)
        )
        if pose.herbicide_clamp_open_deg != 0.0:
            sign = 1.0 if side == "left" else -1.0
            local = local.rotate(b3d.Axis.Z, sign * pose.herbicide_clamp_open_deg)
        return local

    if urdf_link == "dice_camera_link":
        return (
            shape.moved(
                b3d.Location(
                    (-spec.DICE_CAMERA_X_MM, -spec.DICE_CAMERA_Y_MM, -spec.DICE_CAMERA_Z_MM)
                )
            )
            .rotate(b3d.Axis.Z, -180.0)
            .rotate(b3d.Axis.Y, -spec.DICE_CAMERA_PITCH_DOWN_DEG)
        )

    if urdf_link == "odom_wheel_x_link":
        x, y, z = spec.ODOM_WHEEL_X_POS_MM
        return shape.moved(b3d.Location((-x, -y, -z)))

    if urdf_link == "odom_wheel_y_link":
        x, y, z = spec.ODOM_WHEEL_Y_POS_MM
        return shape.moved(b3d.Location((-x, -y, -z)))

    if urdf_link == "imu_link":
        x, y, z = spec.IMU_POS_MM
        return shape.moved(b3d.Location((-x, -y, -z)))

    if urdf_link == "lidar_front_link":
        x, y, z = spec.LIDAR_FRONT_POS_MM
        return shape.moved(b3d.Location((-x, -y, -z)))

    if urdf_link == "lidar_rear_link":
        x, y, z = spec.LIDAR_REAR_POS_MM
        return shape.moved(b3d.Location((-x, -y, -z))).rotate(b3d.Axis.Z, -180.0)

    if urdf_link == "dice_lift_link":
        if pose.dice_lift_mm != 0.0:
            return shape.moved(b3d.Location((0.0, 0.0, pose.dice_lift_mm)))
        return shape

    if urdf_link == "dice_wrist_link":
        pivot_z = spec.DICE_STOWED_PIVOT_Z_MM - pose.dice_lift_mm
        local = shape.moved(b3d.Location((-spec.DICE_WRIST_OFFSET_X_MM, 0.0, -pivot_z)))
        if pose.dice_wrist_roll_deg != 0.0:
            local = local.rotate(b3d.Axis.X, -pose.dice_wrist_roll_deg)
        return local

    if urdf_link in ("dice_clamp_left_link", "dice_clamp_right_link"):
        side = "left" if urdf_link.endswith("_left_link") else "right"
        sign = 1.0 if side == "left" else -1.0
        local = transform_shape_to_link_frame(shape, "dice_wrist_link", pose)
        if pose.dice_clamp_open_mm != 0.0:
            local = local.moved(b3d.Location((0.0, -sign * pose.dice_clamp_open_mm, 0.0)))
        return local

    return shape


def _build_herbicide_mechanism(pose: spec.RobotPoseConfig) -> list[PartItem]:
    """Build +X front-center 2-axis herbicide overhand swing-arm + L-cradle + clamp jaws.

    Kinematic chain (zero floating parts):
    1. `herbicide_mount_link` (fixed on upper deck): hollow-aluminum support tower,
       3D-printed bearing housings, and lumped swing drive motor + gearbox.
    2. `herbicide_arm_link` (revolute about +Y at pivot): twin hollow-aluminum arm bars
       straddling the bottle cap (clear of Ø34 mm cap), 3D-printed L-cradle pocket
       (outer centrifugal wall + slotted shoulder push wall, open on release side),
       and lumped clamp servo.
    3. `herbicide_clamp_left_link` / `herbicide_clamp_right_link` (symmetric revolute jaws):
       3D-printed clamp fingers pivoted on the cradle ears (closed at pickup, pre-opened at windup).
    """
    px = spec.HERBICIDE_PIVOT_X_MM
    pz = spec.HERBICIDE_PIVOT_Z_MM
    z_base = spec.HERBICIDE_MOUNT_BASE_Z_MM  # 138 mm (flush on upper deck)

    # 1. Fixed support tower mounted on upper deck (+X perimeter & central cross beam)
    base_plate = _box_from_bounds(
        spec.HERBICIDE_MOUNT_X_MIN_MM,
        spec.HERBICIDE_MOUNT_X_MAX_MM,
        -spec.HERBICIDE_MOUNT_Y_HALF_MM,
        spec.HERBICIDE_MOUNT_Y_HALF_MM,
        z_base,
        z_base + 12.0,
    )
    cheek_l = _box_from_bounds(
        px - 18.0,
        px + 18.0,
        spec.HERBICIDE_CHEEK_Y_INNER_MM,
        spec.HERBICIDE_CHEEK_Y_OUTER_MM,
        z_base + 12.0,
        pz + 20.0,
    )
    cheek_r = _box_from_bounds(
        px - 18.0,
        px + 18.0,
        -spec.HERBICIDE_CHEEK_Y_OUTER_MM,
        -spec.HERBICIDE_CHEEK_Y_INNER_MM,
        z_base + 12.0,
        pz + 20.0,
    )
    lower_brace = _box_from_bounds(
        px - 16.0,
        px + 16.0,
        -spec.HERBICIDE_CHEEK_Y_INNER_MM,
        spec.HERBICIDE_CHEEK_Y_INNER_MM,
        z_base + 12.0,
        z_base + 48.0,
    )
    mount_tower = _fuse_all([base_plate, cheek_l, cheek_r, lower_brace])

    # 3D-printed bearing housings on outer faces of pivot cheeks (|y| = 58..68 mm)
    bearing_l = (
        b3d.Cylinder(radius=16.0, height=10.0)
        .rotate(b3d.Axis.X, 90.0)
        .move(b3d.Location((px, spec.HERBICIDE_CHEEK_Y_OUTER_MM + 5.0, pz)))
    )
    bearing_r = (
        b3d.Cylinder(radius=16.0, height=10.0)
        .rotate(b3d.Axis.X, 90.0)
        .move(b3d.Location((px, -(spec.HERBICIDE_CHEEK_Y_OUTER_MM + 5.0), pz)))
    )
    mount_bearings = b3d.Compound(children=[bearing_l, bearing_r])

    # Lumped swing drive motor + gearbox nestled cleanly between cheeks below arm sweep
    swing_motor = (
        b3d.Cylinder(radius=24.0, height=76.0)
        .rotate(b3d.Axis.X, 90.0)
        .move(b3d.Location((px, 0.0, z_base + 78.0)))
    )

    # 2a. L-cradle built in upright bottle frame (origin = floor bottle center)
    r_body = spec.HERBICIDE_BOTTLE_BODY_DIAMETER_MM / 2.0  # 33.5 mm
    r_clear = r_body + spec.HERBICIDE_CRADLE_CLEARANCE_MM  # 35.0 mm
    t_wall = spec.HERBICIDE_CRADLE_WALL_THICKNESS_MM  # 8.0 mm
    half_y = spec.HERBICIDE_CRADLE_HALF_WIDTH_Y_MM  # 39.0 mm
    z_wall_min = spec.HERBICIDE_CRADLE_OUTER_WALL_Z_MIN_MM  # 118.0 mm
    z_wall_max = spec.HERBICIDE_CRADLE_OUTER_WALL_Z_MAX_MM  # 194.0 mm
    z_hook_min = spec.HERBICIDE_CRADLE_NECK_HOOK_Z_MIN_MM  # 186.0 mm
    z_hook_max = spec.HERBICIDE_CRADLE_NECK_HOOK_Z_MAX_MM  # 194.0 mm

    # Rear acceleration push wall (+X side of bottle body, extends up to neck-hook top)
    outer_wall = _box_from_bounds(r_clear, r_clear + t_wall, -half_y, half_y, z_wall_min, z_wall_max)
    # Slim lower back-plate support rib (z = 54..112 mm, t = 5 mm) extending below bottle CoM (65 mm)
    # so the bottle rests stably in the L-cradle at +185 deg windup with 55 deg pre-opened clamp jaws.
    lower_rib = _box_from_bounds(
        r_clear,
        r_clear + spec.HERBICIDE_CRADLE_LOWER_RIB_THICKNESS_MM,
        -spec.HERBICIDE_CRADLE_LOWER_RIB_HALF_WIDTH_Y_MM,
        spec.HERBICIDE_CRADLE_LOWER_RIB_HALF_WIDTH_Y_MM,
        spec.HERBICIDE_CRADLE_LOWER_RIB_Z_MIN_MM,
        z_wall_min,
    )
    # 29 mm neck-hook U-groove (z = 186..194 mm): clears Ø28 mm neck by 0.5 mm/side, hooks Ø34 mm cap
    # by 2.5 mm/side against centrifugal pull-out, and opens cleanly toward -X (tangent-forward release).
    hook_outer_y = spec.HERBICIDE_CRADLE_NECK_HOOK_OUTER_HALF_Y_MM  # 28.0 mm
    neck_slot_r = spec.HERBICIDE_CRADLE_NECK_SLOT_HALF_Y_MM  # 14.5 mm (29 mm width)
    neck_hook_raw = _box_from_bounds(
        spec.HERBICIDE_CRADLE_NECK_HOOK_BACK_X_MM,
        r_clear + t_wall,
        -hook_outer_y,
        hook_outer_y,
        z_hook_min,
        z_hook_max,
    )
    neck_slot_cyl = b3d.Cylinder(radius=neck_slot_r, height=z_hook_max - z_hook_min + 4.0).move(
        b3d.Location((0.0, 0.0, 0.5 * (z_hook_min + z_hook_max)))
    )
    neck_slot_open = _box_from_bounds(
        spec.HERBICIDE_CRADLE_NECK_HOOK_BACK_X_MM - 5.0,
        0.0,
        -neck_slot_r,
        neck_slot_r,
        z_hook_min - 2.0,
        z_hook_max + 2.0,
    )
    neck_hook_wall = neck_hook_raw.cut(neck_slot_cyl).cut(neck_slot_open)

    # Upper & lower hinge clevis ears on left/right of outer wall (clear clamp Z = 118..164)
    hinge_x = spec.HERBICIDE_CLAMP_HINGE_X_REL_MM  # 29.5 mm (clears outer wall x = 35.0 mm)
    hinge_y = spec.HERBICIDE_CLAMP_HINGE_Y_MM  # 44.0 mm
    ear_shapes: list[b3d.Shape] = []
    for sign in (-1.0, 1.0):
        ey0, ey1 = _y_bounds(sign, half_y - 2.0, hinge_y + 5.0)
        ear_shapes.append(
            _box_from_bounds(hinge_x - 5.0, r_clear + t_wall, ey0, ey1, z_wall_min, spec.HERBICIDE_CLAMP_Z_MIN_MM - 1.0)
        )
        ear_shapes.append(
            _box_from_bounds(hinge_x - 5.0, r_clear + t_wall, ey0, ey1, spec.HERBICIDE_CLAMP_Z_MAX_MM + 1.0, spec.HERBICIDE_CLAMP_Z_MAX_MM + 6.0)
        )

    cradle_bottle = _fuse_all([outer_wall, lower_rib, neck_hook_wall, *ear_shapes])
    cradle_arm_raw = _bottle_frame_to_arm_local(cradle_bottle)

    # Lumped clamp servo mounted on back of cradle outer wall (centered between twin arm bars)
    servo_bottle = _box_from_bounds(
        r_clear + t_wall + 1.0,
        r_clear + t_wall + 19.0,
        -18.0,
        18.0,
        130.0,
        162.0,
    )
    servo_arm = _bottle_frame_to_arm_local(servo_bottle)

    # 2b. Twin hollow-aluminum arm bars (straddling bottle cap, connected to cradle outer wall)
    y_bar_in = spec.HERBICIDE_ARM_BAR_Y_INNER_MM  # 23.0 mm
    y_bar_out = spec.HERBICIDE_ARM_BAR_Y_OUTER_MM  # 35.0 mm
    bar_h = spec.HERBICIDE_ARM_BAR_HEIGHT_MM  # 16.0 mm

    # Pivot hub spanning between left/right cheeks (|y| <= 42 mm < cheek inner 44 mm)
    pivot_hub = (
        b3d.Cylinder(radius=12.0, height=84.0)
        .rotate(b3d.Axis.X, 90.0)
    )
    # Offset riser near hub so twin bars travel along w = +30..+46 mm (above bottle cap!)
    # Check cradle outer-wall anchor point in arm-local coordinates:
    theta_p = math.radians(spec.HERBICIDE_PICKUP_ANGLE_DEG)
    anchor_dx = r_clear + t_wall - 2.0  # 41.0 mm (embeds cleanly into outer wall, trimmed below)
    anchor_dz = 166.0 - herbicide_bottle_hold_z_mm()
    anchor_u = spec.HERBICIDE_ARM_RADIUS_MM + anchor_dx * math.cos(theta_p) + anchor_dz * math.sin(theta_p)
    anchor_w = -anchor_dx * math.sin(theta_p) + anchor_dz * math.cos(theta_p)
    w_bar_min = anchor_w - bar_h / 2.0
    w_bar_max = anchor_w + bar_h / 2.0

    arm_solids: list[b3d.Shape] = [pivot_hub]
    for sign in (-1.0, 1.0):
        by0, by1 = _y_bounds(sign, y_bar_in, y_bar_out)
        # Short vertical riser from pivot hub (u = -8..+10, w = 0..w_bar_max)
        riser = _box_from_bounds(-8.0, 10.0, by0, by1, 0.0, w_bar_max)
        # Main longitudinal bar running out to cradle outer wall (clear of Ø34 mm bottle cap)
        beam = _box_from_bounds(0.0, anchor_u + 4.0, by0, by1, w_bar_min, w_bar_max)
        arm_solids.extend([riser, beam])

    # Cross tie behind bottle cap near hub (u = 8..22, clears bottle completely)
    cross_tie = _box_from_bounds(8.0, 22.0, -y_bar_in, y_bar_in, w_bar_min, w_bar_max)
    arm_solids.append(cross_tie)
    arm_local = _fuse_all(arm_solids)

    # Trim cradle against aluminum arm so the two separate material solids mate with 0 mm^3 overlap
    cradle_arm = cradle_arm_raw.cut(arm_local)

    arm_world = _arm_local_to_world(arm_local, pose.herbicide_angle_deg)
    cradle_world = _arm_local_to_world(cradle_arm, pose.herbicide_angle_deg)
    servo_world = _arm_local_to_world(servo_arm, pose.herbicide_angle_deg)

    # 3. Symmetric left/right curved clamp jaws (3D-printed resin + high-friction rubber pad in URDF)
    clamp_z_min = spec.HERBICIDE_CLAMP_Z_MIN_MM  # 118.0 mm
    clamp_z_max = spec.HERBICIDE_CLAMP_Z_MAX_MM  # 164.0 mm
    clamp_h = clamp_z_max - clamp_z_min  # 46.0 mm
    clamp_z_mid = 0.5 * (clamp_z_min + clamp_z_max)
    jaw_t = spec.HERBICIDE_CLAMP_JAW_THICKNESS_MM  # 6.0 mm
    jaw_tip_x = spec.HERBICIDE_CLAMP_JAW_TIP_X_REL_MM  # -25.0 mm
    r_clamp_in = r_body + spec.HERBICIDE_CLAMP_CLEARANCE_MM  # 33.9 mm (0.4 mm nominal clearance)
    r_clamp_out = r_clamp_in + jaw_t  # 39.9 mm

    # Tight clearance cylinder around Ø67 mm bottle body (guarantees 0 mm^3 penetration at nominal 0 deg)
    bottle_clear_cyl = b3d.Cylinder(radius=r_clamp_in, height=clamp_h + 10.0).move(
        b3d.Location((0.0, 0.0, clamp_z_mid))
    )
    jaw_outer_cyl = b3d.Cylinder(radius=r_clamp_out, height=clamp_h).move(
        b3d.Location((0.0, 0.0, clamp_z_mid))
    )

    clamp_items: list[PartItem] = []
    for side in ("left", "right"):
        sign = 1.0 if side == "left" else -1.0
        # Hinge barrel centered at (hinge_x=29.5, sign * 44.0) with r=4.0 -> x_max=33.5 < 35.0
        hinge_cyl = b3d.Cylinder(radius=4.0, height=clamp_h).move(
            b3d.Location((hinge_x, sign * hinge_y, clamp_z_mid))
        )
        # Curved arc shell hugging bottle body from x = jaw_tip_x (-25 mm) to x = +20 mm
        # All points lie strictly behind hinge_x (29.5 mm) so opening sweeps cleanly outward (+Y / -Y).
        # Built with `.cut()` rather than `.intersect()` so build123d always returns a single Solid.
        cut_x_neg = _box_from_bounds(-50.0, jaw_tip_x, -50.0, 50.0, clamp_z_min - 5.0, clamp_z_max + 5.0)
        cut_x_pos = _box_from_bounds(20.0, 50.0, -50.0, 50.0, clamp_z_min - 5.0, clamp_z_max + 5.0)
        oy0, oy1 = _y_bounds(-sign, 0.0, 50.0)
        cut_other_y = _box_from_bounds(-50.0, 50.0, oy0, oy1, clamp_z_min - 5.0, clamp_z_max + 5.0)
        curved_arc = (
            jaw_outer_cyl.cut(bottle_clear_cyl)
            .cut(cut_x_neg)
            .cut(cut_x_pos)
            .cut(cut_other_y)
        )
        # Bridge connecting curved arc (x in [14, 20]) to hinge barrel (strictly x <= 31.5 < outer_wall 35.0)
        by0, by1 = _y_bounds(sign, r_body, hinge_y + 1.0)
        bridge = _box_from_bounds(14.0, hinge_x + 2.0, by0, by1, clamp_z_min, clamp_z_max)

        jaw_closed_bottle = _fuse_all([hinge_cyl, bridge, curved_arc]).cut(bottle_clear_cyl)

        # Open jaw outward around its hinge axis (Z in bottle frame):
        # Left (+Y) rotates by -open_deg so -X tip swings toward +Y; Right (-Y) rotates by +open_deg.
        if pose.herbicide_clamp_open_deg != 0.0:
            jaw_bottle = (
                jaw_closed_bottle.move(b3d.Location((-hinge_x, -sign * hinge_y, -clamp_z_mid)))
                .rotate(b3d.Axis.Z, -sign * pose.herbicide_clamp_open_deg)
                .move(b3d.Location((hinge_x, sign * hinge_y, clamp_z_mid)))
            )
        else:
            jaw_bottle = jaw_closed_bottle

        jaw_world = _arm_local_to_world(_bottle_frame_to_arm_local(jaw_bottle), pose.herbicide_angle_deg)
        clamp_items.append(
            PartItem(
                name=f"herbicide_clamp_{side}",
                group="herbicide",
                urdf_link=f"herbicide_clamp_{side}_link",
                shape=jaw_world,
                density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
                rgba=(0.98, 0.64, 0.20, 1.0),
            )
        )

    return [
        PartItem(
            name="herbicide_mount_tower",
            group="herbicide",
            urdf_link="herbicide_mount_link",
            shape=mount_tower,
            density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
            rgba=(0.74, 0.36, 0.10, 1.0),
        ),
        PartItem(
            name="herbicide_mount_bearings",
            group="herbicide",
            urdf_link="herbicide_mount_link",
            shape=mount_bearings,
            density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
            rgba=(0.88, 0.48, 0.16, 1.0),
        ),
        PartItem(
            name="herbicide_swing_motor",
            group="herbicide",
            urdf_link="herbicide_mount_link",
            shape=swing_motor,
            density_kg_m3=spec.DENSITY_STEEL_KG_M3,
            target_mass_kg=spec.MASS_HERBICIDE_SWING_MOTOR_KG,
            rgba=(0.45, 0.48, 0.52, 1.0),
        ),
        PartItem(
            name="herbicide_swing_arm",
            group="herbicide",
            urdf_link="herbicide_arm_link",
            shape=arm_world,
            density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
            rgba=(0.86, 0.42, 0.12, 1.0),
        ),
        PartItem(
            name="herbicide_cradle",
            group="herbicide",
            urdf_link="herbicide_arm_link",
            shape=cradle_world,
            density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
            rgba=(0.96, 0.54, 0.16, 1.0),
        ),
        PartItem(
            name="herbicide_clamp_servo",
            group="herbicide",
            urdf_link="herbicide_arm_link",
            shape=servo_world,
            density_kg_m3=spec.DENSITY_PETG_KG_M3,
            target_mass_kg=spec.MASS_HERBICIDE_CLAMP_SERVO_KG,
            rgba=(0.30, 0.32, 0.36, 1.0),
        ),
        *clamp_items,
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


def build_dice_cube_solid(
    lift_mm: float = spec.DICE_GRASP_LIFT_MM,
    wrist_roll_deg: float = 0.0,
) -> b3d.Shape:
    """Build the 150 mm sponge dice cube aligned with the rear dice wrist-roll axis.

    At `lift_mm == DICE_GRASP_LIFT_MM` and `wrist_roll_deg == 0.0`, the cube rests
    flat on the floor plane (z = 0..150 mm) centered at (DICE_CUBE_CENTER_X_MM, 0, 75).
    """
    side = spec.DICE_SIDE_MM
    pivot_z = spec.DICE_STOWED_PIVOT_Z_MM - lift_mm
    cube = b3d.Box(side, side, side)
    if wrist_roll_deg != 0.0:
        cube = cube.rotate(b3d.Axis.X, wrist_roll_deg)
    return cube.move(b3d.Location((spec.DICE_CUBE_CENTER_X_MM, 0.0, pivot_z)))


def _build_dice_rotator(pose: spec.RobotPoseConfig) -> list[PartItem]:
    """Build -X rear 3-axis wrist-roll dice rotation mechanism + fixed rear camera mount.

    Kinematic chain (zero floating parts):
    1. `dice_tower_link` (fixed on upper deck rear beam): hollow-aluminum Z-lift tower,
       top camera bracket arm, and lumped Z-lift drive motor.
    2. `dice_camera_link` (fixed on tower top): rear-facing pre-approach camera module
       pitched downward along -X.
    3. `dice_lift_link` (prismatic along +Z, stowed=0, grasp=-110 mm, rotate=-40 mm):
       3D-printed Z-lift carriage and lumped X-axis wrist roll motor.
    4. `dice_wrist_link` (revolute about +X, [-185, +185] deg): wrist roll hub,
       parallel clamp linear guide bar, and lumped clamp servo.
    5. `dice_clamp_left_link` / `dice_clamp_right_link` (symmetric prismatic along +/-Y):
       flat 3D-printed grasping paddles with outward lead-in taper at the -X entry tip.
    """
    # 1. Fixed hollow-aluminum Z-lift tower on upper deck rear perimeter beam (x in [-228, -196])
    x_in = spec.DICE_TOWER_X_INNER_MM  # -196 mm
    x_out = x_in - spec.DICE_TOWER_DEPTH_X_MM  # -228 mm
    half_y = spec.DICE_TOWER_WIDTH_Y_MM / 2.0  # 95 mm
    z_base = spec.DICE_BASE_Z_MM  # 138 mm
    z_top = z_base + spec.DICE_TOWER_HEIGHT_MM  # 338 mm

    post_l = _box_from_bounds(x_out, x_in, half_y - 18.0, half_y, z_base, z_top)
    post_r = _box_from_bounds(x_out, x_in, -half_y, -half_y + 18.0, z_base, z_top)
    tie_b = _box_from_bounds(x_out, x_in, -half_y, half_y, z_base, z_base + 16.0)
    tie_t = _box_from_bounds(x_out, x_in, -half_y, half_y, z_top - 16.0, z_top)
    # Camera mounting bracket arm extending rearward from top crossbar (clears camera housing)
    cam_bracket = _box_from_bounds(x_out - 5.0, x_out, -16.0, 16.0, z_top - 14.0, z_top - 2.0)
    tower = _fuse_all([post_l, post_r, tie_b, tie_t, cam_bracket])

    # Lumped Z-lift drive motor mounted inside lower tower window (z = 160..192 mm)
    lift_motor = (
        b3d.Cylinder(radius=15.0, height=56.0)
        .rotate(b3d.Axis.X, 90.0)
        .move(b3d.Location((0.5 * (x_out + x_in), 0.0, z_base + 38.0)))
    )

    # 2. Rear-facing camera module (optical +X local axis -> -X pitched downward by 30 deg)
    cam_body_local = _box_from_bounds(-9.0, 9.0, -20.0, 20.0, -9.0, 9.0)
    cam_lens_local = (
        b3d.Cylinder(radius=6.0, height=4.0)
        .rotate(b3d.Axis.Y, 90.0)
        .move(b3d.Location((11.0, 0.0, 0.0)))
    )
    cam_local = _fuse_all([cam_body_local, cam_lens_local])
    cam_world = (
        cam_local.rotate(b3d.Axis.Y, spec.DICE_CAMERA_PITCH_DOWN_DEG)
        .rotate(b3d.Axis.Z, 180.0)
        .move(b3d.Location((spec.DICE_CAMERA_X_MM, spec.DICE_CAMERA_Y_MM, spec.DICE_CAMERA_Z_MM)))
    )

    # 3. Moving Z-lift carriage (strictly rearward of upper deck x=-230 mm) + wrist roll motor
    pivot_x = spec.DICE_WRIST_OFFSET_X_MM  # -242 mm
    pivot_z = spec.DICE_STOWED_PIVOT_Z_MM - pose.dice_lift_mm

    carriage = _box_from_bounds(
        spec.DICE_CARRIAGE_X_MIN_MM,
        spec.DICE_CARRIAGE_X_MAX_MM,
        -90.0,
        90.0,
        pivot_z - 26.0,
        pivot_z + 26.0,
    )
    roll_motor = _box_from_bounds(
        spec.DICE_CARRIAGE_X_MIN_MM - 4.0,
        spec.DICE_CARRIAGE_X_MAX_MM,
        -18.0,
        18.0,
        pivot_z + 27.0,
        pivot_z + 51.0,
    )

    # 4. X-axis wrist roll link (built in wrist local frame centered at (pivot_x, 0, pivot_z))
    guide_x_max_rel = spec.DICE_CLAMP_GUIDE_X_MAX_MM - pivot_x  # -4.0 mm
    guide_x_min_rel = spec.DICE_CLAMP_BACK_X_MM - pivot_x  # -13.0 mm
    guide_half_y = 0.5 * spec.DICE_CLAMP_OPEN_WIDTH_MM + spec.DICE_CLAMP_PADDLE_THICKNESS_MM + 2.0  # 112.5 mm

    wrist_hub = (
        b3d.Cylinder(radius=16.0, height=abs(guide_x_max_rel))
        .rotate(b3d.Axis.Y, 90.0)
        .move(b3d.Location((0.5 * guide_x_max_rel, 0.0, 0.0)))
    )
    guide_bar = _box_from_bounds(
        guide_x_min_rel, guide_x_max_rel, -guide_half_y, guide_half_y, -18.0, 18.0
    )
    wrist_local = _fuse_all([wrist_hub, guide_bar])

    clamp_servo_local = _box_from_bounds(
        guide_x_min_rel, guide_x_max_rel, -18.0, 18.0, 19.0, 39.0
    )

    wrist_world = wrist_local.rotate(b3d.Axis.X, pose.dice_wrist_roll_deg).move(
        b3d.Location((pivot_x, 0.0, pivot_z))
    )
    clamp_servo_world = clamp_servo_local.rotate(b3d.Axis.X, pose.dice_wrist_roll_deg).move(
        b3d.Location((pivot_x, 0.0, pivot_z))
    )

    # 5. Symmetric left (+Y) and right (-Y) parallel clamp paddles with -X lead-in taper
    half_inner = 0.5 * spec.DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM + pose.dice_clamp_open_mm
    t_pad = spec.DICE_CLAMP_PADDLE_THICKNESS_MM
    h_pad = spec.DICE_CLAMP_PADDLE_HEIGHT_MM
    half_h = 0.5 * h_pad
    x_root = guide_x_min_rel  # -13.0 mm (mates flush with guide bar rear face)
    x_taper_start = x_root - spec.DICE_CLAMP_PADDLE_FLAT_LENGTH_MM  # -97.0 mm
    x_tip = x_taper_start - spec.DICE_CLAMP_PADDLE_TAPER_LENGTH_MM  # -105.0 mm
    flare = spec.DICE_CLAMP_PADDLE_TAPER_FLARE_MM  # 6.0 mm

    clamp_items: list[PartItem] = []
    for side in ("left", "right"):
        sign = 1.0 if side == "left" else -1.0
        py0, py1 = _y_bounds(sign, half_inner, half_inner + t_pad)
        flat_pad = _box_from_bounds(x_taper_start, x_root, py0, py1, -half_h, half_h)

        # Outward-flared lead-in guide at -X entry tip
        taper_pts = [
            (x_taper_start, sign * half_inner, -half_h),
            (x_taper_start, sign * (half_inner + t_pad), -half_h),
            (x_tip, sign * (half_inner + t_pad + flare), -half_h),
            (x_tip, sign * (half_inner + flare), -half_h),
        ]
        taper_face = b3d.Face(b3d.Wire.make_polygon(taper_pts))
        taper_solid = b3d.extrude(taper_face, amount=h_pad, dir=(0.0, 0.0, 1.0))

        paddle_local = _fuse_all([flat_pad, taper_solid])
        paddle_world = paddle_local.rotate(b3d.Axis.X, pose.dice_wrist_roll_deg).move(
            b3d.Location((pivot_x, 0.0, pivot_z))
        )
        clamp_items.append(
            PartItem(
                name=f"dice_clamp_{side}",
                group="dice_rotator",
                urdf_link=f"dice_clamp_{side}_link",
                shape=paddle_world,
                density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
                rgba=(0.24, 0.72, 0.52, 1.0),
            )
        )

    return [
        PartItem(
            name="dice_tower",
            group="dice_rotator",
            urdf_link="dice_tower_link",
            shape=tower,
            density_kg_m3=spec.DENSITY_HOLLOW_ALUMINUM_KG_M3,
            rgba=(0.16, 0.50, 0.36, 1.0),
        ),
        PartItem(
            name="dice_lift_motor",
            group="dice_rotator",
            urdf_link="dice_tower_link",
            shape=lift_motor,
            density_kg_m3=spec.DENSITY_STEEL_KG_M3,
            target_mass_kg=spec.MASS_DICE_LIFT_MOTOR_KG,
            rgba=(0.42, 0.46, 0.50, 1.0),
        ),
        PartItem(
            name="dice_camera_mount",
            group="dice_rotator",
            urdf_link="dice_camera_link",
            shape=cam_world,
            density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
            rgba=(0.18, 0.22, 0.28, 1.0),
        ),
        PartItem(
            name="dice_lift_carriage",
            group="dice_rotator",
            urdf_link="dice_lift_link",
            shape=carriage,
            density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
            rgba=(0.20, 0.62, 0.44, 1.0),
        ),
        PartItem(
            name="dice_roll_motor",
            group="dice_rotator",
            urdf_link="dice_lift_link",
            shape=roll_motor,
            density_kg_m3=spec.DENSITY_STEEL_KG_M3,
            target_mass_kg=spec.MASS_DICE_ROLL_MOTOR_KG,
            rgba=(0.42, 0.46, 0.50, 1.0),
        ),
        PartItem(
            name="dice_wrist_bar",
            group="dice_rotator",
            urdf_link="dice_wrist_link",
            shape=wrist_world,
            density_kg_m3=spec.DENSITY_3D_PRINT_RESIN_KG_M3,
            rgba=(0.22, 0.68, 0.48, 1.0),
        ),
        PartItem(
            name="dice_clamp_servo",
            group="dice_rotator",
            urdf_link="dice_wrist_link",
            shape=clamp_servo_world,
            density_kg_m3=spec.DENSITY_PETG_KG_M3,
            target_mass_kg=spec.MASS_DICE_CLAMP_SERVO_KG,
            rgba=(0.30, 0.34, 0.38, 1.0),
        ),
        *clamp_items,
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
        *_build_localization_sensors(),
        _build_upper_frame(),
        *_build_herbicide_mechanism(pose_cfg),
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


def compute_link_mass_properties(
    assembly: RobotAssembly,
    in_link_frame: bool = True,
) -> dict[str, MassProperties]:
    """Compute mass properties grouped by URDF link name (in each link's local frame)."""
    links: dict[str, list[PartItem]] = {}
    for p in assembly.parts:
        item = p
        if in_link_frame:
            local_shape = transform_shape_to_link_frame(p.shape, p.urdf_link, assembly.pose)
            if local_shape is not p.shape:
                item = PartItem(
                    name=p.name,
                    group=p.group,
                    urdf_link=p.urdf_link,
                    shape=local_shape,
                    density_kg_m3=p.density_kg_m3,
                    rgba=p.rgba,
                    target_mass_kg=p.target_mass_kg,
                )
        links.setdefault(p.urdf_link, []).append(item)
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
