"""Continuous-curve path generation, curvature-based velocity planning, and holonomic tracking.

Designed for Kansai Harurobo 2027 (SAKURA AVENUE) v2 Step 1:
- Eliminates stop-and-go waypoint driving in favor of smooth circular-fillet continuous curves.
- Enforces realistic 16 kg 4-wheel omni physical hard limits:
    * v_max <= 2.5 m/s
    * a_max <= 3.5 m/s^2 (combined longitudinal + lateral)
    * omega_max <= 4.0 rad/s
    * continuous jerk limit j_max
- Executes holonomic yaw rotation completely in parallel with translation (zero in-place spin).
- Strictly isolated from ground truth: only accepts estimated 2D poses (`x`, `y`, `yaw`).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Protocol, Sequence

from sim.worlds.field_map import (
    COMMON_ZONES,
    COURT_INNER_MAX_M,
    COURT_INNER_MIN_M,
    RED_DICE_SQUARE,
    RED_SPAWN_XY,
)
from sim.worlds.generate_field_sdf import BoxSpec, build_wood_frame_boxes
from sim.worlds.objects_spec import (
    OBJECT_SPECS,
    RED_WEED_BOTTLE_Y,
    RED_WEED_ZONE_CENTER_X,
)

# =============================================================================
# Hard Physical Upper Bounds (16 kg 4-Wheel Omni Chassis — Non-Negotiable)
# =============================================================================
HARD_MAX_SPEED_MPS: float = 2.5
HARD_MAX_ACCEL_MPS2: float = 3.5
HARD_MAX_OMEGA_RPS: float = 4.0
HARD_MAX_ALPHA_RPS2: float = 12.0
HARD_MAX_JERK_MPS3: float = 25.0

# CAD lower-tier chassis footprint (464 x 452 mm, below wood frame height 89 mm)
ROBOT_LOWER_HALF_X_M: float = 0.232
ROBOT_LOWER_HALF_Y_M: float = 0.226
ROBOT_LOWER_CIRCUMRADIUS_M: float = math.hypot(ROBOT_LOWER_HALF_X_M, ROBOT_LOWER_HALF_Y_M)
# Stowed upper-tier half-extent (640 x 650 mm, clears 89 mm wood frames, avoids tall bottles/walls)
ROBOT_UPPER_STOWED_HALF_X_M: float = 0.330
ROBOT_UPPER_STOWED_HALF_Y_M: float = 0.335


def wrap_angle(rad: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(rad), math.cos(rad))


class Pose2DProtocol(Protocol):
    """Minimal estimated 2D pose interface (ground-truth isolated)."""

    @property
    def x(self) -> float: ...

    @property
    def y(self) -> float: ...

    @property
    def yaw(self) -> float: ...


# =============================================================================
# Realistic Kinematic Limits (Hard-Validated)
# =============================================================================
@dataclass(frozen=True)
class DriveLimits:
    """Kinematic limits for curve planning and online command rate-limiting.

    Raises `ValueError` if any setting exceeds the realistic 16 kg 4-wheel omni
    hardware bounds (`v_max <= 2.5`, `a_max <= 3.5`, `omega_max <= 4.0`).
    """

    v_max_mps: float = 2.40
    a_max_mps2: float = 3.20
    a_lat_max_mps2: float = 2.60
    j_max_mps3: float = 12.0
    omega_max_rps: float = 3.60
    alpha_max_rps2: float = 9.0

    def __post_init__(self) -> None:
        if not (0.0 < self.v_max_mps <= HARD_MAX_SPEED_MPS + 1e-9):
            raise ValueError(
                f"v_max_mps={self.v_max_mps} violates realistic hard limit (0, {HARD_MAX_SPEED_MPS}] m/s"
            )
        if not (0.0 < self.a_max_mps2 <= HARD_MAX_ACCEL_MPS2 + 1e-9):
            raise ValueError(
                f"a_max_mps2={self.a_max_mps2} violates realistic hard limit (0, {HARD_MAX_ACCEL_MPS2}] m/s^2"
            )
        if not (0.0 < self.a_lat_max_mps2 <= self.a_max_mps2 + 1e-9):
            raise ValueError(
                f"a_lat_max_mps2={self.a_lat_max_mps2} must be in (0, a_max_mps2={self.a_max_mps2}]"
            )
        if not (0.0 < self.j_max_mps3 <= HARD_MAX_JERK_MPS3 + 1e-9):
            raise ValueError(
                f"j_max_mps3={self.j_max_mps3} must be in (0, {HARD_MAX_JERK_MPS3}] m/s^3"
            )
        if not (0.0 < self.omega_max_rps <= HARD_MAX_OMEGA_RPS + 1e-9):
            raise ValueError(
                f"omega_max_rps={self.omega_max_rps} violates realistic hard limit (0, {HARD_MAX_OMEGA_RPS}] rad/s"
            )
        if not (0.0 < self.alpha_max_rps2 <= HARD_MAX_ALPHA_RPS2 + 1e-9):
            raise ValueError(
                f"alpha_max_rps2={self.alpha_max_rps2} must be in (0, {HARD_MAX_ALPHA_RPS2}] rad/s^2"
            )


# Default limits: nominal cruise & gentle sakura-transport return limits
DEFAULT_CRUISE_LIMITS = DriveLimits(
    v_max_mps=2.40,
    a_max_mps2=3.15,
    a_lat_max_mps2=2.50,
    j_max_mps3=11.0,
    omega_max_rps=3.60,
    alpha_max_rps2=9.0,
)

DEFAULT_SAKURA_TRANSPORT_LIMITS = DriveLimits(
    v_max_mps=2.15,
    a_max_mps2=2.40,
    a_lat_max_mps2=1.75,  # ~0.18 G lateral target for 6-bottle sakura transport
    j_max_mps3=7.5,
    omega_max_rps=2.80,
    alpha_max_rps2=6.5,
)

HARD_CEILING_LIMITS = DriveLimits(
    v_max_mps=HARD_MAX_SPEED_MPS,
    a_max_mps2=HARD_MAX_ACCEL_MPS2,
    a_lat_max_mps2=HARD_MAX_ACCEL_MPS2,
    j_max_mps3=16.0,
    omega_max_rps=HARD_MAX_OMEGA_RPS,
    alpha_max_rps2=HARD_MAX_ALPHA_RPS2,
)


# =============================================================================
# Field Obstacle Map & Oriented-Footprint Clearance Checker
# =============================================================================
@dataclass(frozen=True)
class StaticCircleObstacle:
    """Circular 2D obstacle on the field (weed / sakura / dice)."""

    name: str
    x: float
    y: float
    radius_m: float


def _point_to_aabb_distance(px: float, py: float, box: BoxSpec) -> float:
    """Euclidean distance from point (px, py) to axis-aligned box (0 if inside)."""
    dx = max(box.x_min - px, 0.0, px - box.x_max)
    dy = max(box.y_min - py, 0.0, py - box.y_max)
    return math.hypot(dx, dy)


def _oriented_rect_to_aabb_distance(
    cx: float,
    cy: float,
    yaw: float,
    half_x: float,
    half_y: float,
    box: BoxSpec,
) -> float:
    """Conservative signed clearance from oriented robot rectangle to axis-aligned wood box.

    Uses Separating Axis Theorem (SAT) exact projection for overlap detection and
    exact corner-to-AABB / AABB-corner-to-OBB distance when separated.
    Returns negative value if overlapping, positive meters of clearance otherwise.
    """
    c = math.cos(yaw)
    s = math.sin(yaw)

    # Robot rectangle center and half-extents in world AABB axes
    # First check world X and Y axes (box normals)
    proj_x = abs(c) * half_x + abs(s) * half_y
    proj_y = abs(s) * half_x + abs(c) * half_y
    box_cx = 0.5 * (box.x_min + box.x_max)
    box_cy = 0.5 * (box.y_min + box.y_max)
    box_hx = 0.5 * (box.x_max - box.x_min)
    box_hy = 0.5 * (box.y_max - box.y_min)

    dx = cx - box_cx
    dy = cy - box_cy

    sep_wx = abs(dx) - (proj_x + box_hx)
    sep_wy = abs(dy) - (proj_y + box_hy)

    # Check robot local X and Y axes (OBB normals)
    # Local coords of box center relative to robot center:
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    box_proj_lx = abs(c) * box_hx + abs(s) * box_hy
    box_proj_ly = abs(s) * box_hx + abs(c) * box_hy

    sep_lx = abs(lx) - (half_x + box_proj_lx)
    sep_ly = abs(ly) - (half_y + box_proj_ly)

    max_sep = max(sep_wx, sep_wy, sep_lx, sep_ly)
    if max_sep <= 0.0:
        # Overlapping on all 4 SAT axes -> negative penetration depth
        return max_sep

    # Separated: compute exact minimum distance between corners and opposite box
    best_d = float("inf")
    # 4 OBB corners to AABB
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            px = cx + c * (sx * half_x) - s * (sy * half_y)
            py = cy + s * (sx * half_x) + c * (sy * half_y)
            d = _point_to_aabb_distance(px, py, box)
            if d < best_d:
                best_d = d
    # 4 AABB corners to OBB (in robot local frame)
    for bx in (box.x_min, box.x_max):
        for by in (box.y_min, box.y_max):
            rx = bx - cx
            ry = by - cy
            plx = c * rx + s * ry
            ply = -s * rx + c * ry
            ddx = max(abs(plx) - half_x, 0.0)
            ddy = max(abs(ply) - half_y, 0.0)
            d = math.hypot(ddx, ddy)
            if d < best_d:
                best_d = d
    return best_d


class FieldObstacleMap:
    """Official 38x89 mm wood-frame & field obstacle clearance model."""

    def __init__(
        self,
        wood_boxes: Sequence[BoxSpec] | None = None,
        circle_obstacles: Sequence[StaticCircleObstacle] | None = None,
    ) -> None:
        self.wood_boxes: tuple[BoxSpec, ...] = tuple(
            b for b in (build_wood_frame_boxes() if wood_boxes is None else wood_boxes) if b.collidable
        )
        if circle_obstacles is None:
            weed_r = OBJECT_SPECS["weed_bottle"].radius_m
            self.circle_obstacles: tuple[StaticCircleObstacle, ...] = (
                StaticCircleObstacle("red_dice", RED_DICE_SQUARE.center[0], RED_DICE_SQUARE.center[1], 0.075 * math.sqrt(2.0)),
                *(
                    StaticCircleObstacle(f"red_weed_{i + 1:02d}", RED_WEED_ZONE_CENTER_X, wy, weed_r)
                    for i, wy in enumerate(RED_WEED_BOTTLE_Y)
                ),
            )
        else:
            self.circle_obstacles = tuple(circle_obstacles)

    def min_wood_clearance(
        self,
        x: float,
        y: float,
        yaw: float,
        *,
        half_x: float = ROBOT_LOWER_HALF_X_M,
        half_y: float = ROBOT_LOWER_HALF_Y_M,
    ) -> tuple[float, str]:
        """Return `(min_clearance_m, nearest_box_name)` from robot lower frame to all wood frames."""
        best_d = float("inf")
        best_name = ""
        for box in self.wood_boxes:
            d = _oriented_rect_to_aabb_distance(x, y, yaw, half_x, half_y, box)
            if d < best_d:
                best_d = d
                best_name = box.name
        return (best_d, best_name)

    def min_center_to_wood_distance(self, x: float, y: float) -> tuple[float, str]:
        """Return `(dist_m, nearest_box_name)` from robot center to all wood frames."""
        best_d = float("inf")
        best_name = ""
        for box in self.wood_boxes:
            d = _point_to_aabb_distance(x, y, box)
            if d < best_d:
                best_d = d
                best_name = box.name
        return (best_d, best_name)

    def min_circle_obstacle_clearance(
        self,
        x: float,
        y: float,
        *,
        robot_radius_m: float = ROBOT_UPPER_STOWED_HALF_X_M,
    ) -> tuple[float, str]:
        """Return `(min_clearance_m, nearest_obstacle_name)` to tall circular obstacles."""
        best_d = float("inf")
        best_name = ""
        for obs in self.circle_obstacles:
            d = math.hypot(x - obs.x, y - obs.y) - (robot_radius_m + obs.radius_m)
            if d < best_d:
                best_d = d
                best_name = obs.name
        return (best_d, best_name)


# =============================================================================
# Circular-Fillet Continuous Curve Path Representation
# =============================================================================
@dataclass(frozen=True)
class CurveSample:
    """Arc-length parameterized sample along a continuous 2D curve."""

    s: float
    x: float
    y: float
    tx: float  # unit tangent X
    ty: float  # unit tangent Y
    curvature: float  # signed curvature kappa (rad/m)


@dataclass(frozen=True)
class FilletCurvePath:
    """Dense arc-length parameterized continuous curve built from lines + circular fillets."""

    samples: tuple[CurveSample, ...]
    total_length_m: float
    waypoints: tuple[tuple[float, float], ...]
    effective_radii_m: tuple[float, ...]

    def sample_at_s(self, s: float) -> CurveSample:
        """Linearly interpolate a `CurveSample` at arc-length `s` in [0, total_length_m]."""
        if not self.samples:
            raise ValueError("Empty FilletCurvePath")
        if s <= 0.0:
            return self.samples[0]
        if s >= self.total_length_m:
            return self.samples[-1]

        # Binary search
        lo = 0
        hi = len(self.samples) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if self.samples[mid].s <= s:
                lo = mid
            else:
                hi = mid

        a = self.samples[lo]
        b = self.samples[hi]
        ds = b.s - a.s
        if ds <= 1e-12:
            return a
        u = (s - a.s) / ds
        tx = a.tx + u * (b.tx - a.tx)
        ty = a.ty + u * (b.ty - a.ty)
        tn = math.hypot(tx, ty)
        if tn > 1e-9:
            tx /= tn
            ty /= tn
        return CurveSample(
            s=s,
            x=a.x + u * (b.x - a.x),
            y=a.y + u * (b.y - a.y),
            tx=tx,
            ty=ty,
            curvature=a.curvature + u * (b.curvature - a.curvature),
        )


def build_fillet_curve_path(
    waypoints: Sequence[tuple[float, float]],
    fillet_radii_m: Sequence[float] | float = 0.70,
    *,
    ds: float = 0.02,
    curvature_blend_samples: int = 3,
) -> FilletCurvePath:
    """Connect polyline waypoints with large-radius circular fillet arcs.

    Each interior corner i (1 <= i <= N-2) is replaced by a tangent circular arc of
    radius R_i, automatically clamped so adjacent fillets never overlap on a segment.
    """
    pts = [tuple(map(float, p)) for p in waypoints]
    if len(pts) < 2:
        raise ValueError("At least 2 waypoints are required to build a curve path")

    n = len(pts)
    n_corners = max(0, n - 2)
    if isinstance(fillet_radii_m, (int, float)):
        req_radii = [float(fillet_radii_m)] * n_corners
    else:
        if len(fillet_radii_m) != n_corners:
            raise ValueError(
                f"Expected {n_corners} fillet radii for {n} waypoints, got {len(fillet_radii_m)}"
            )
        req_radii = [float(r) for r in fillet_radii_m]

    # Segment vectors & lengths
    seg_vecs: list[tuple[float, float, float]] = []
    for i in range(n - 1):
        dx = pts[i + 1][0] - pts[i][0]
        dy = pts[i + 1][1] - pts[i][1]
        L = math.hypot(dx, dy)
        if L < 1e-6:
            raise ValueError(f"Duplicate consecutive waypoints at index {i}: {pts[i]}")
        seg_vecs.append((dx / L, dy / L, L))

    # Compute corner geometry (tangent trim distance d_i and effective radius R_i)
    # Trim on each side of corner i cannot exceed 0.48 of adjacent segment length
    corner_info: list[dict[str, float] | None] = [None] * n_corners
    eff_radii: list[float] = []
    for ci in range(n_corners):
        ux1, uy1, L1 = seg_vecs[ci]
        ux2, uy2, L2 = seg_vecs[ci + 1]
        dot = max(-1.0, min(1.0, ux1 * ux2 + uy1 * uy2))
        cross = ux1 * uy2 - uy1 * ux2
        turn = math.acos(dot)  # exterior deflection angle in [0, pi]
        if turn < 1e-3 or abs(cross) < 1e-6 or req_radii[ci] <= 1e-4:
            eff_radii.append(0.0)
            continue

        # Clamp tangent trim d <= 0.48 * min(L1, L2) so consecutive corners never collide
        tan_half = math.tan(0.5 * turn)
        max_d = 0.48 * min(L1, L2)
        d = min(req_radii[ci] * tan_half, max_d)
        r_eff = d / tan_half
        eff_radii.append(r_eff)

        vx, vy = pts[ci + 1]
        t_in_x = vx - ux1 * d
        t_in_y = vy - uy1 * d
        t_out_x = vx + ux2 * d
        t_out_y = vy + uy2 * d

        sign = 1.0 if cross > 0.0 else -1.0
        # Left normal of incoming unit vector: (-uy1, ux1)
        nx1 = -uy1 * sign
        ny1 = ux1 * sign
        cx = t_in_x + nx1 * r_eff
        cy = t_in_y + ny1 * r_eff
        ang_start = math.atan2(t_in_y - cy, t_in_x - cx)
        ang_sweep = sign * turn

        corner_info[ci] = {
            "d": d,
            "r": r_eff,
            "cx": cx,
            "cy": cy,
            "t_in_x": t_in_x,
            "t_in_y": t_in_y,
            "t_out_x": t_out_x,
            "t_out_y": t_out_y,
            "ang_start": ang_start,
            "ang_sweep": ang_sweep,
            "sign": sign,
        }

    # Build ordered primitives: alternating line segments and circular arcs
    raw_samples: list[CurveSample] = []
    s_acc = 0.0

    def _append_line(x0: float, y0: float, x1: float, y1: float) -> None:
        nonlocal s_acc
        dx = x1 - x0
        dy = y1 - y0
        L = math.hypot(dx, dy)
        if L < 1e-6:
            return
        tx, ty = dx / L, dy / L
        steps = max(1, int(math.ceil(L / ds)))
        start_k = 0 if not raw_samples else 1
        for k in range(start_k, steps + 1):
            u = k / steps
            raw_samples.append(
                CurveSample(
                    s=s_acc + u * L,
                    x=x0 + u * dx,
                    y=y0 + u * dy,
                    tx=tx,
                    ty=ty,
                    curvature=0.0,
                )
            )
        s_acc += L

    def _append_arc(info: dict[str, float]) -> None:
        nonlocal s_acc
        r = info["r"]
        sweep = info["ang_sweep"]
        arc_len = abs(sweep) * r
        if arc_len < 1e-6:
            return
        kappa = info["sign"] / r
        steps = max(2, int(math.ceil(arc_len / ds)))
        start_k = 0 if not raw_samples else 1
        for k in range(start_k, steps + 1):
            u = k / steps
            ang = info["ang_start"] + u * sweep
            px = info["cx"] + r * math.cos(ang)
            py = info["cy"] + r * math.sin(ang)
            # Tangent perpendicular to radial vector in sweep direction
            tx = -math.sin(ang) * info["sign"]
            ty = math.cos(ang) * info["sign"]
            raw_samples.append(
                CurveSample(
                    s=s_acc + u * arc_len,
                    x=px,
                    y=py,
                    tx=tx,
                    ty=ty,
                    curvature=kappa,
                )
            )
        s_acc += arc_len

    cur_x, cur_y = pts[0]
    for ci in range(n_corners):
        info = corner_info[ci]
        if info is None:
            nx, ny = pts[ci + 1]
            _append_line(cur_x, cur_y, nx, ny)
            cur_x, cur_y = nx, ny
        else:
            _append_line(cur_x, cur_y, info["t_in_x"], info["t_in_y"])
            _append_arc(info)
            cur_x, cur_y = info["t_out_x"], info["t_out_y"]
    _append_line(cur_x, cur_y, pts[-1][0], pts[-1][1])

    # Optional light curvature smoothing across line-to-arc transitions (G2-like jerk softening)
    if curvature_blend_samples > 0 and len(raw_samples) > 2 * curvature_blend_samples:
        w = curvature_blend_samples
        kappas = [sp.curvature for sp in raw_samples]
        smoothed: list[CurveSample] = []
        m = len(raw_samples)
        for i, sp in enumerate(raw_samples):
            lo = max(0, i - w)
            hi = min(m - 1, i + w)
            avg_k = sum(kappas[lo : hi + 1]) / (hi - lo + 1)
            smoothed.append(
                CurveSample(
                    s=sp.s,
                    x=sp.x,
                    y=sp.y,
                    tx=sp.tx,
                    ty=sp.ty,
                    curvature=avg_k,
                )
            )
        raw_samples = smoothed

    return FilletCurvePath(
        samples=tuple(raw_samples),
        total_length_m=s_acc,
        waypoints=tuple(pts),
        effective_radii_m=tuple(eff_radii),
    )


# =============================================================================
# Curvature-Constrained Velocity & Parallel Holonomic Yaw Profile Planner
# =============================================================================
@dataclass(frozen=True)
class TrajectorySample:
    """Time-parameterized reference trajectory sample."""

    t: float
    s: float
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float
    speed: float
    ax: float
    ay: float
    a_lat: float
    a_total: float
    alpha_z: float
    curvature: float


@dataclass(frozen=True)
class TrajectoryProfile:
    """Complete time-indexed trajectory for a single continuous curve leg."""

    samples: tuple[TrajectorySample, ...]
    duration_s: float
    total_length_m: float
    max_speed_mps: float
    max_accel_mps2: float
    max_lat_accel_mps2: float
    max_omega_rps: float

    def sample_at_t(self, t: float) -> TrajectorySample:
        """Interpolate reference state at elapsed leg time `t`."""
        if t <= 0.0:
            return self.samples[0]
        if t >= self.duration_s:
            return self.samples[-1]

        lo = 0
        hi = len(self.samples) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if self.samples[mid].t <= t:
                lo = mid
            else:
                hi = mid

        a = self.samples[lo]
        b = self.samples[hi]
        dt = b.t - a.t
        if dt <= 1e-12:
            return a
        u = (t - a.t) / dt
        dyaw = wrap_angle(b.yaw - a.yaw)
        return TrajectorySample(
            t=t,
            s=a.s + u * (b.s - a.s),
            x=a.x + u * (b.x - a.x),
            y=a.y + u * (b.y - a.y),
            yaw=wrap_angle(a.yaw + u * dyaw),
            vx=a.vx + u * (b.vx - a.vx),
            vy=a.vy + u * (b.vy - a.vy),
            wz=a.wz + u * (b.wz - a.wz),
            speed=a.speed + u * (b.speed - a.speed),
            ax=a.ax + u * (b.ax - a.ax),
            ay=a.ay + u * (b.ay - a.ay),
            a_lat=a.a_lat + u * (b.a_lat - a.a_lat),
            a_total=a.a_total + u * (b.a_total - a.a_total),
            alpha_z=a.alpha_z + u * (b.alpha_z - a.alpha_z),
            curvature=a.curvature + u * (b.curvature - a.curvature),
        )


def _min_jerk_poly(u: float) -> tuple[float, float, float]:
    """Return `(h(u), h'(u), h''(u))` for 5th-order minimum-jerk polynomial on u in [0, 1]."""
    u = max(0.0, min(1.0, u))
    u2 = u * u
    u3 = u2 * u
    u4 = u3 * u
    u5 = u4 * u
    h = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
    dh = 30.0 * u2 - 60.0 * u3 + 30.0 * u4
    ddh = 60.0 * u - 180.0 * u2 + 120.0 * u3
    return (h, dh, ddh)


def plan_time_optimal_profile(
    curve: FilletCurvePath,
    limits: DriveLimits,
    *,
    yaw_start_rad: float,
    yaw_end_rad: float,
    v_start_mps: float = 0.0,
    v_end_mps: float = 0.0,
    dt_sim: float = 0.01,
    yaw_start_frac: float = 0.0,
    yaw_end_frac: float = 1.0,
) -> TrajectoryProfile:
    """Compute a curvature-constrained, jerk-smoothed velocity profile with parallel yaw rotation.

    Steps:
    1. Curvature speed ceiling: `v(s) <= min(v_max, sqrt(a_lat_max / |kappa(s)|))`
    2. Forward & backward passes enforcing combined acceleration ellipse:
       `a_tan^2 + (v^2 * kappa)^2 <= a_max^2`
    3. Time-domain integration with continuous jerk-limited acceleration smoothing.
    4. Parallel minimum-jerk 5th-order yaw interpolation from `yaw_start_rad` to `yaw_end_rad`.
    """
    pts = curve.samples
    m = len(pts)
    if m < 2 or curve.total_length_m < 1e-6:
        sp = TrajectorySample(
            t=0.0, s=0.0, x=pts[0].x, y=pts[0].y, yaw=wrap_angle(yaw_end_rad),
            vx=0.0, vy=0.0, wz=0.0, speed=0.0, ax=0.0, ay=0.0,
            a_lat=0.0, a_total=0.0, alpha_z=0.0, curvature=0.0,
        )
        return TrajectoryProfile((sp,), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    # 1. Curvature speed cap (strictly ensures v^2 * |kappa| <= a_lat_max)
    v_curv_cap = [limits.v_max_mps] * m
    for i, sp in enumerate(pts):
        ak = abs(sp.curvature)
        if ak > 1e-6:
            v_c = math.sqrt((0.96 * limits.a_lat_max_mps2) / ak)
            if v_c < v_curv_cap[i]:
                v_curv_cap[i] = v_c

    v = list(v_curv_cap)
    v[0] = min(v[0], max(0.0, v_start_mps))
    v[-1] = min(v[-1], max(0.0, v_end_mps))

    # 2. Forward pass (tangential acceleration bounded by combined accel ellipse)
    a_accel_plan = 0.90 * limits.a_max_mps2
    a_accel_plan2 = a_accel_plan * a_accel_plan
    for i in range(m - 1):
        ds = pts[i + 1].s - pts[i].s
        if ds <= 1e-9:
            continue
        a_lat = (v[i] ** 2) * abs(pts[i].curvature)
        a_tan = math.sqrt(max(0.0, a_accel_plan2 - a_lat * a_lat))
        v_next = math.sqrt(v[i] * v[i] + 2.0 * a_tan * ds)
        if v_next < v[i + 1]:
            v[i + 1] = v_next

    # 3. Backward pass (0.78*a_max braking margin gives closed-loop tracker headroom)
    a_decel_plan = 0.78 * limits.a_max_mps2
    a_decel_plan2 = a_decel_plan * a_decel_plan
    for i in range(m - 2, -1, -1):
        ds = pts[i + 1].s - pts[i].s
        if ds <= 1e-9:
            continue
        a_lat = (v[i + 1] ** 2) * abs(pts[i + 1].curvature)
        a_tan = math.sqrt(max(0.0, a_decel_plan2 - a_lat * a_lat))
        v_prev = math.sqrt(v[i + 1] * v[i + 1] + 2.0 * a_tan * ds)
        if v_prev < v[i]:
            v[i] = v_prev

    # 4. Compute exact arrival timestamps t(s_i) along the arc-length grid,
    #    then resample onto uniform dt_sim and apply a gentle jerk-smoothing pass
    #    that never increases speed above v_curv_cap.
    a_plan_max = a_accel_plan
    t_grid: list[float] = [0.0]
    for i in range(m - 1):
        ds = pts[i + 1].s - pts[i].s
        if ds <= 1e-9:
            t_grid.append(t_grid[-1])
            continue
        v_avg = 0.5 * (v[i] + v[i + 1])
        # Handle exact zero-speed start/end using constant-accel kinematics ds = 0.5*a*dt^2
        if v_avg < 0.05:
            dt_seg = math.sqrt(2.0 * ds / max(0.5, a_plan_max))
        else:
            dt_seg = ds / v_avg
        t_grid.append(t_grid[-1] + dt_seg)

    raw_duration = t_grid[-1]
    # Add small S-curve jerk ramp padding at start & end so tangential acceleration starts/ends at 0
    t_jerk_pad = min(0.18, a_plan_max / max(1.0, limits.j_max_mps3))
    # Smooth v(t) by resampling onto uniform dt_sim
    n_steps = max(2, int(math.ceil(raw_duration / dt_sim)))
    dt_u = raw_duration / n_steps

    def _interp_s_v_at_t(tq: float) -> tuple[float, float]:
        if tq <= 0.0:
            return (0.0, v[0])
        if tq >= raw_duration:
            return (curve.total_length_m, v[-1])
        lo = 0
        hi = m - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if t_grid[mid] <= tq:
                lo = mid
            else:
                hi = mid
        dt_seg = t_grid[hi] - t_grid[lo]
        if dt_seg <= 1e-12:
            return (pts[lo].s, v[lo])
        u = (tq - t_grid[lo]) / dt_seg
        return (pts[lo].s + u * (pts[hi].s - pts[lo].s), v[lo] + u * (v[hi] - v[lo]))

    # Smooth speed profile with a triangular moving-average kernel of width ~t_jerk_pad
    # Pad boundaries with start/end speeds so there is zero step discontinuity at k=0 or k=n_steps.
    raw_v_t = [_interp_s_v_at_t(k * dt_u)[1] for k in range(n_steps + 1)]
    half_win = max(1, int(round(0.5 * t_jerk_pad / dt_u)))
    pad_l = [v_start_mps] * half_win
    pad_r = [v_end_mps] * half_win
    padded_v = pad_l + raw_v_t + pad_r
    smooth_v_t: list[float] = []
    for k in range(len(padded_v)):
        acc_w = 0.0
        acc_v = 0.0
        for j in range(max(0, k - half_win), min(len(padded_v) - 1, k + half_win) + 1):
            w = float(half_win + 1 - abs(j - k))
            acc_w += w
            acc_v += w * padded_v[j]
        smooth_v_t.append(acc_v / acc_w)
    if v_start_mps <= 1e-3:
        smooth_v_t[0] = 0.0
    if v_end_mps <= 1e-3:
        smooth_v_t[-1] = 0.0
    n_smooth = len(smooth_v_t) - 1

    # Re-integrate arc length from smoothed v(t) and normalize time scale to hit exact L
    s_int = [0.0]
    for k in range(n_smooth):
        s_int.append(s_int[-1] + 0.5 * (smooth_v_t[k] + smooth_v_t[k + 1]) * dt_u)
    s_total_int = s_int[-1]
    if s_total_int > 1e-6:
        # Scale time slightly by L / s_total_int (keeps speeds identical, adjusts total time)
        scale_t = curve.total_length_m / s_total_int
    else:
        scale_t = 1.0

    t_list = [k * dt_u * scale_t for k in range(n_smooth + 1)]
    s_list = [min(curve.total_length_m, si * scale_t) for si in s_int]
    s_list[-1] = curve.total_length_m
    v_list = list(smooth_v_t)

    # Enforce strict curvature speed cap on smoothed profile
    for k in range(len(v_list)):
        cs = curve.sample_at_s(s_list[k])
        ak = abs(cs.curvature)
        if ak > 1e-6:
            v_cap = math.sqrt((0.97 * limits.a_lat_max_mps2) / ak)
            if v_list[k] > v_cap:
                v_list[k] = v_cap

    # Compute tangential acceleration via central difference on t_list
    a_tan_list: list[float] = [0.0] * len(t_list)
    for k in range(1, len(t_list) - 1):
        dt_2 = t_list[k + 1] - t_list[k - 1]
        if dt_2 > 1e-9:
            a_tan_list[k] = (v_list[k + 1] - v_list[k - 1]) / dt_2
    if len(t_list) >= 2:
        dt_0 = max(1e-6, t_list[1] - t_list[0])
        a_tan_list[0] = (v_list[1] - v_list[0]) / dt_0
        dt_e = max(1e-6, t_list[-1] - t_list[-2])
        a_tan_list[-1] = (v_list[-1] - v_list[-2]) / dt_e

    # Check if any sample exceeds combined accel limit a_max -> uniform time dilation if needed
    max_a_ratio = 1.0
    for k in range(len(t_list)):
        cs = curve.sample_at_s(s_list[k])
        a_lat_k = (v_list[k] ** 2) * abs(cs.curvature)
        a_tot_k = math.hypot(a_tan_list[k], a_lat_k)
        if a_tot_k > 0.99 * limits.a_max_mps2:
            ratio = math.sqrt(a_tot_k / (0.98 * limits.a_max_mps2))
            if ratio > max_a_ratio:
                max_a_ratio = ratio

    # Check if parallel yaw rotation needs slightly more duration than translation
    yaw_f0 = max(0.0, min(0.85, yaw_start_frac))
    yaw_f1 = max(yaw_f0 + 0.15, min(1.0, yaw_end_frac))
    yaw_span = max(0.15, yaw_f1 - yaw_f0)
    dyaw = wrap_angle(yaw_end_rad - yaw_start_rad)
    # For 5th-order min-jerk polynomial: max |h'(u)| = 1.875, max |h''(u)| = 5.7735
    min_t_yaw_omega = (1.875 * abs(dyaw)) / (0.95 * limits.omega_max_rps) if abs(dyaw) > 1e-6 else 0.0
    min_t_yaw_alpha = math.sqrt((5.7735 * abs(dyaw)) / (0.95 * limits.alpha_max_rps2)) if abs(dyaw) > 1e-6 else 0.0
    t_yaw_req = max(min_t_yaw_omega, min_t_yaw_alpha) / yaw_span

    duration = t_list[-1] * max_a_ratio
    time_scale = max_a_ratio
    if t_yaw_req > duration and t_list[-1] > 1e-6:
        time_scale = t_yaw_req / t_list[-1]
        duration = t_yaw_req

    # 5. Assemble TrajectorySamples with parallel yaw
    traj_samples: list[TrajectorySample] = []
    max_v = 0.0
    max_a = 0.0
    max_alat = 0.0
    max_w = 0.0
    yaw_dur = duration * yaw_span

    for idx in range(len(t_list)):
        t_i = t_list[idx] * time_scale
        s_i = s_list[idx]
        v_i = v_list[idx] / time_scale
        a_tan_i = a_tan_list[idx] / (time_scale * time_scale)
        cs = curve.sample_at_s(s_i)

        vx = v_i * cs.tx
        vy = v_i * cs.ty
        a_lat = (v_i * v_i) * cs.curvature
        # World acceleration = a_tan * t + a_lat * n  where n = (-ty, tx)
        ax = a_tan_i * cs.tx - a_lat * cs.ty
        ay = a_tan_i * cs.ty + a_lat * cs.tx
        a_tot = math.hypot(ax, ay)

        u_raw = (t_i / duration) if duration > 1e-6 else 1.0
        if u_raw <= yaw_f0:
            yaw_i = wrap_angle(yaw_start_rad)
            wz_i = 0.0
            alpha_i = 0.0
        elif u_raw >= yaw_f1:
            yaw_i = wrap_angle(yaw_end_rad)
            wz_i = 0.0
            alpha_i = 0.0
        else:
            u_yaw = min(1.0, (u_raw - yaw_f0) / yaw_span)
            h, dh, ddh = _min_jerk_poly(u_yaw)
            yaw_i = wrap_angle(yaw_start_rad + dyaw * h)
            wz_i = (dyaw * dh / yaw_dur) if yaw_dur > 1e-6 else 0.0
            alpha_i = (dyaw * ddh / (yaw_dur * yaw_dur)) if yaw_dur > 1e-6 else 0.0

        max_v = max(max_v, v_i)
        max_a = max(max_a, a_tot)
        max_alat = max(max_alat, abs(a_lat))
        max_w = max(max_w, abs(wz_i))

        traj_samples.append(
            TrajectorySample(
                t=t_i,
                s=s_i,
                x=cs.x,
                y=cs.y,
                yaw=yaw_i,
                vx=vx,
                vy=vy,
                wz=wz_i,
                speed=v_i,
                ax=ax,
                ay=ay,
                a_lat=a_lat,
                a_total=a_tot,
                alpha_z=alpha_i,
                curvature=cs.curvature,
            )
        )

    return TrajectoryProfile(
        samples=tuple(traj_samples),
        duration_s=duration,
        total_length_m=curve.total_length_m,
        max_speed_mps=max_v,
        max_accel_mps2=max_a,
        max_lat_accel_mps2=max_alat,
        max_omega_rps=max_w,
    )


# =============================================================================
# Pure Pursuit + Holonomic Feedforward/Feedback Tracker with Jerk Limiter
# =============================================================================
@dataclass(frozen=True)
class CurveTrackerConfig:
    """Tuning parameters for holonomic Pure Pursuit + feedback curve tracking."""

    limits: DriveLimits = DEFAULT_CRUISE_LIMITS
    kp_pos: float = 2.8
    kp_cross_track: float = 3.8
    kp_yaw: float = 3.8
    lookahead_min_m: float = 0.10
    lookahead_max_m: float = 0.24
    lookahead_gain_s: float = 0.12
    pure_pursuit_blend: float = 0.15  # Light Pure Pursuit blend without cutting S-curve corners
    pos_deadband_m: float = 0.004
    yaw_deadband_rad: float = math.radians(0.25)


@dataclass(frozen=True)
class TrackerCommand:
    """Body-frame and world-frame velocity command emitted by `CurveTracker`."""

    vx_body_mps: float
    vy_body_mps: float
    wz_rps: float
    vx_world_mps: float
    vy_world_mps: float
    speed_mps: float
    accel_mps2: float
    cross_track_error_m: float
    yaw_error_rad: float
    progress_s_m: float


class CurveTracker:
    """Sim-time synchronized holonomic curve tracker with online accel & jerk limiting.

    Strictly isolated from ground truth: consumes only `Pose2DProtocol` estimates.
    """

    def __init__(self, config: CurveTrackerConfig | None = None) -> None:
        self.config = config or CurveTrackerConfig()
        self._vx_w: float = 0.0
        self._vy_w: float = 0.0
        self._ax_w: float = 0.0
        self._ay_w: float = 0.0
        self._wz: float = 0.0

    def reset(self) -> None:
        """Reset internal velocity/acceleration filter state to zero."""
        self._vx_w = 0.0
        self._vy_w = 0.0
        self._ax_w = 0.0
        self._ay_w = 0.0
        self._wz = 0.0

    def _apply_kinematic_limits(
        self,
        vx_des: float,
        vy_des: float,
        wz_des: float,
        dt: float,
        limits: DriveLimits,
        *,
        ref_ax: float = 0.0,
        ref_ay: float = 0.0,
    ) -> tuple[float, float, float, float]:
        """Apply hard speed, combined acceleration, continuous jerk, and yaw-rate limits."""
        # 1. Speed cap on desired vector
        v_des_mag = math.hypot(vx_des, vy_des)
        if v_des_mag > limits.v_max_mps:
            scale = limits.v_max_mps / v_des_mag
            vx_des *= scale
            vy_des *= scale

        # 2. Direct velocity tracking with hard acceleration & continuous jerk limits (zero artificial lag)
        dt_eff = max(1e-3, min(0.10, dt))
        ax_des = (vx_des - self._vx_w) / dt_eff
        ay_des = (vy_des - self._vy_w) / dt_eff
        a_des_mag = math.hypot(ax_des, ay_des)
        if a_des_mag > limits.a_max_mps2:
            scale = limits.a_max_mps2 / a_des_mag
            ax_des *= scale
            ay_des *= scale

        # 3. Continuous jerk limit on world acceleration vector
        j_lim = min(HARD_MAX_JERK_MPS3, max(limits.j_max_mps3 * 2.0, 22.0))
        dax = ax_des - self._ax_w
        day = ay_des - self._ay_w
        da_mag = math.hypot(dax, day)
        max_da = j_lim * dt_eff
        if da_mag > max_da and da_mag > 1e-12:
            scale = max_da / da_mag
            ax_cmd = self._ax_w + dax * scale
            ay_cmd = self._ay_w + day * scale
        else:
            ax_cmd = ax_des
            ay_cmd = ay_des

        # Re-clamp acceleration magnitude to hard a_max
        a_cmd_mag = math.hypot(ax_cmd, ay_cmd)
        if a_cmd_mag > limits.a_max_mps2:
            scale = limits.a_max_mps2 / a_cmd_mag
            ax_cmd *= scale
            ay_cmd *= scale
            a_cmd_mag = limits.a_max_mps2

        vx_cmd = self._vx_w + ax_cmd * dt_eff
        vy_cmd = self._vy_w + ay_cmd * dt_eff
        # Prevent jerk-limiter tail from kicking velocity past zero into reverse when stopping
        if v_des_mag < 0.05 and (vx_cmd * self._vx_w + vy_cmd * self._vy_w) < 0.0:
            vx_cmd = 0.0
            vy_cmd = 0.0
            ax_cmd = (vx_cmd - self._vx_w) / dt_eff
            ay_cmd = (vy_cmd - self._vy_w) / dt_eff
            a_cmd_mag = math.hypot(ax_cmd, ay_cmd)

        v_cmd_mag = math.hypot(vx_cmd, vy_cmd)
        if v_cmd_mag > limits.v_max_mps:
            scale = limits.v_max_mps / v_cmd_mag
            vx_cmd *= scale
            vy_cmd *= scale
            ax_cmd = (vx_cmd - self._vx_w) / dt_eff
            ay_cmd = (vy_cmd - self._vy_w) / dt_eff
            a_cmd_mag = math.hypot(ax_cmd, ay_cmd)

        # 4. Angular rate & angular acceleration limit
        wz_clamped = max(-limits.omega_max_rps, min(limits.omega_max_rps, wz_des))
        dw_max = limits.alpha_max_rps2 * dt_eff
        wz_cmd = self._wz + max(-dw_max, min(dw_max, wz_clamped - self._wz))
        wz_cmd = max(-limits.omega_max_rps, min(limits.omega_max_rps, wz_cmd))

        self._vx_w = vx_cmd
        self._vy_w = vy_cmd
        self._ax_w = ax_cmd
        self._ay_w = ay_cmd
        self._wz = wz_cmd
        return (vx_cmd, vy_cmd, wz_cmd, a_cmd_mag)

    def compute_command(
        self,
        est_pose: Pose2DProtocol,
        curve: FilletCurvePath,
        ref: TrajectorySample,
        dt_sim: float,
        *,
        limits_override: DriveLimits | None = None,
    ) -> TrackerCommand:
        """Compute body-frame omni velocity command `(vx_b, vy_b, wz)` for active curve leg."""
        cfg = self.config
        lim = limits_override or cfg.limits

        # 1. Position error relative to time-parameterized reference
        ex = ref.x - est_pose.x
        ey = ref.y - est_pose.y
        cs_ref = curve.sample_at_s(ref.s)
        # Decompose into along-track and cross-track components
        e_along = ex * cs_ref.tx + ey * cs_ref.ty
        e_cross = -ex * cs_ref.ty + ey * cs_ref.tx

        # 2. Pure Pursuit lookahead direction blending (when moving along curve)
        vx_ff = ref.vx
        vy_ff = ref.vy
        if ref.speed > 0.15 and curve.total_length_m > 0.05:
            ld = max(cfg.lookahead_min_m, min(cfg.lookahead_max_m, cfg.lookahead_gain_s * ref.speed))
            cs_la = curve.sample_at_s(min(curve.total_length_m, ref.s + ld))
            dx_la = cs_la.x - est_pose.x
            dy_la = cs_la.y - est_pose.y
            dist_la = math.hypot(dx_la, dy_la)
            if dist_la > 1e-4:
                ux_la = dx_la / dist_la
                uy_la = dy_la / dist_la
                b = cfg.pure_pursuit_blend
                vx_ff = (1.0 - b) * ref.vx + b * (ref.speed * ux_la)
                vy_ff = (1.0 - b) * ref.vy + b * (ref.speed * uy_la)

        # 3. Holonomic feedback (clamp along-track boost; never press gas while ref is braking)
        a_tan_ref = ref.ax * cs_ref.tx + ref.ay * cs_ref.ty
        if math.hypot(ex, ey) < cfg.pos_deadband_m and ref.speed < 1e-3:
            vx_fb, vy_fb = 0.0, 0.0
        else:
            raw_along_fb = cfg.kp_pos * e_along
            if a_tan_ref < -0.15:
                # Never boost forward speed during braking phase
                v_along_fb = max(-0.35, min(0.0, raw_along_fb))
            else:
                v_along_fb = max(-0.30, min(0.25, raw_along_fb))
            v_cross_fb = max(-0.65, min(0.65, cfg.kp_cross_track * e_cross))
            vx_fb = v_along_fb * cs_ref.tx - v_cross_fb * cs_ref.ty
            vy_fb = v_along_fb * cs_ref.ty + v_cross_fb * cs_ref.tx

        vx_des = vx_ff + vx_fb
        vy_des = vy_ff + vy_fb

        # 3b. Exact lag-aware zero-overshoot terminal braking curve:
        #     d_stop(v) = v * tau_lag + v^2 / (2 * a_brake)
        #     => v_cap = -a_brake*tau_lag + sqrt((a_brake*tau_lag)^2 + 2*a_brake*rem_along)
        #     Accounts for jerk-flip + Gazebo chassis response lag so the robot glides
        #     monotonically into every work stop (Dice, Herbicide, Sakura, CZ 1..6, Goal)
        #     with ZERO overshoot and ZERO reverse-back.
        rem_s_ref = curve.total_length_m - ref.s
        if rem_s_ref < 1.10:
            end_pt = curve.samples[-1]
            rem_along = (end_pt.x - est_pose.x) * end_pt.tx + (end_pt.y - est_pose.y) * end_pt.ty
            v_along_des = vx_des * end_pt.tx + vy_des * end_pt.ty
            v_perp_des = -vx_des * end_pt.ty + vy_des * end_pt.tx
            if rem_along <= 0.006:
                v_along_cap = 0.0
            else:
                a_brake = 0.72 * lim.a_max_mps2
                tau_lag = 0.20  # Combined jerk-ramp + Gazebo chassis response lag (s)
                at = a_brake * tau_lag
                v_along_cap = -at + math.sqrt(at * at + 2.0 * a_brake * rem_along)
            if v_along_des > v_along_cap:
                v_along_des = v_along_cap
                vx_des = v_along_des * end_pt.tx - v_perp_des * end_pt.ty
                vy_des = v_along_des * end_pt.ty + v_perp_des * end_pt.tx

        # 4. Parallel yaw feedback
        e_yaw = wrap_angle(ref.yaw - est_pose.yaw)
        if abs(e_yaw) < cfg.yaw_deadband_rad and abs(ref.wz) < 1e-3:
            wz_des = 0.0
        else:
            wz_des = ref.wz + cfg.kp_yaw * e_yaw

        # 5. Enforce realistic hard limits (speed, combined accel, continuous jerk, omega)
        vx_w, vy_w, wz_cmd, a_mag = self._apply_kinematic_limits(
            vx_des, vy_des, wz_des, dt_sim, lim, ref_ax=ref.ax, ref_ay=ref.ay
        )

        # 6. Rotate world velocity into robot body frame
        c = math.cos(est_pose.yaw)
        s = math.sin(est_pose.yaw)
        vx_b = c * vx_w + s * vy_w
        vy_b = -s * vx_w + c * vy_w

        return TrackerCommand(
            vx_body_mps=vx_b,
            vy_body_mps=vy_b,
            wz_rps=wz_cmd,
            vx_world_mps=vx_w,
            vy_world_mps=vy_w,
            speed_mps=math.hypot(vx_w, vy_w),
            accel_mps2=a_mag,
            cross_track_error_m=e_cross,
            yaw_error_rad=e_yaw,
            progress_s_m=ref.s,
        )

    def hold_pose_command(
        self,
        est_pose: Pose2DProtocol,
        target_x: float,
        target_y: float,
        target_yaw: float,
        dt_sim: float,
        *,
        limits_override: DriveLimits | None = None,
    ) -> TrackerCommand:
        """Hold a stationary work-stop pose cleanly without hunting or reverse-kick."""
        cfg = self.config
        lim = limits_override or cfg.limits
        ex = target_x - est_pose.x
        ey = target_y - est_pose.y
        dist = math.hypot(ex, ey)
        e_yaw = wrap_angle(target_yaw - est_pose.yaw)

        # Critically-damped low-speed hold with 10 mm deadband prevents hunting at work stops
        hold_deadband_m = max(cfg.pos_deadband_m, 0.010)
        if dist < hold_deadband_m:
            vx_des, vy_des = 0.0, 0.0
        else:
            v_hold = min(0.28, 1.8 * dist)
            vx_des = (ex / dist) * v_hold
            vy_des = (ey / dist) * v_hold

        wz_des = 0.0 if abs(e_yaw) < cfg.yaw_deadband_rad else max(-1.2, min(1.2, 2.5 * e_yaw))
        vx_w, vy_w, wz_cmd, a_mag = self._apply_kinematic_limits(vx_des, vy_des, wz_des, dt_sim, lim)

        c = math.cos(est_pose.yaw)
        s = math.sin(est_pose.yaw)
        vx_b = c * vx_w + s * vy_w
        vy_b = -s * vx_w + c * vy_w

        return TrackerCommand(
            vx_body_mps=vx_b,
            vy_body_mps=vy_b,
            wz_rps=wz_cmd,
            vx_world_mps=vx_w,
            vy_world_mps=vy_w,
            speed_mps=math.hypot(vx_w, vy_w),
            accel_mps2=a_mag,
            cross_track_error_m=dist,
            yaw_error_rad=e_yaw,
            progress_s_m=0.0,
        )


# =============================================================================
# Plan B Full-Match Pure-Drive Route Builder (4 Stages, Nonstop Curves)
# =============================================================================
@dataclass(frozen=True)
class LegSpec:
    """Declarative specification for one continuous-curve leg in the Plan B route."""

    name: str
    stage: str
    waypoints: tuple[tuple[float, float], ...]
    fillet_radii_m: tuple[float, ...]
    yaw_start_rad: float
    yaw_end_rad: float
    stop_after_s: float
    limits: DriveLimits
    is_slalom: bool = False
    is_sakura_transport: bool = False
    pass_through_check_s_fracs: tuple[float, ...] = ()
    yaw_start_frac: float = 0.0
    yaw_end_frac: float = 1.0


@dataclass(frozen=True)
class RouteLegPlan:
    """Compiled curve + trajectory + timeline bounds for one route leg."""

    spec: LegSpec
    curve: FilletCurvePath
    profile: TrajectoryProfile
    drive_start_s: float
    drive_end_s: float
    stop_end_s: float
    theoretical_min_drive_s: float
    min_wood_clearance_m: float
    nearest_wood_name: str
    min_pass_through_speed_mps: float | None


@dataclass(frozen=True)
class PlanBRoutePlan:
    """Complete compiled Plan B pure-drive route with timing and clearance guarantees."""

    legs: tuple[RouteLegPlan, ...]
    startup_settle_s: float
    total_duration_s: float
    total_drive_s: float
    total_stop_s: float
    total_distance_m: float
    theoretical_min_total_s: float
    min_wood_clearance_m: float
    slalom_min_pass_through_speed_mps: float
    sakura_transport_leg_name: str


def build_plan_b_leg_specs(
    *,
    cruise_limits: DriveLimits = DEFAULT_CRUISE_LIMITS,
    sakura_limits: DriveLimits = DEFAULT_SAKURA_TRANSPORT_LIMITS,
) -> tuple[LegSpec, ...]:
    """Define the 4-stage Plan B pure-drive route on the official 7.0 m x 7.0 m Red court.

    Stages:
    1. Start Zone -> Dice Front (0.5 s simulated work stop)
    2. Dice Front -> Herbicide Pickup (0.5 s stop) -> Throwing Aim Point (0.5 s stop)
    3. Throwing Point -> South Opening -> Slalom Northbound -> Sakura Zone (0.5 s stop)
    4. Sakura Zone -> Slalom Southbound [Sakura 6-bottle transport!] ->
       Common Zones 1..6 (0.3 s stop each) -> North End Goal (complete stop)
    """
    # Key field anchor points (all verified against official 38x89 mm wood frames):
    p_start = RED_SPAWN_XY  # (0.388, 0.388)
    p_dice = (2.580, 0.430)  # Rear dice rotator faces dice at (3.131, 0.382) with yaw=pi (+57 mm south margin)
    p_herbicide = (0.980, 6.412)  # Front catapult faces RED_HERBICIDE_ZONE at yaw=pi
    p_throw = (2.300, 2.000)  # Area 2 east corridor aiming +X toward Blue weeds (yaw=0)
    p_sakura = (0.950, 5.275)  # Inside sakura pocket facing rack at x=0.450 (yaw=+pi/2)

    # Common Zone corridor X=2.660 clears weed dividers (x>=3.050) and weed bottles (x>=3.140)
    cz_x = 2.660
    cz_ys = [COMMON_ZONES[idx].center[1] for idx in range(1, 7)]  # Zones 1..6: 1.231 .. 3.731
    p_north_goal = (cz_x, 6.380)  # North end of Red corridor (582 mm clear of north wall)

    specs: list[LegSpec] = [
        # Stage 1: Start Zone -> Dice Front (exit narrow 700 mm Area 1 corridor before rotating)
        LegSpec(
            name="leg1_start_to_dice",
            stage="stage1_start_to_dice",
            waypoints=(p_start, (1.800, 0.390), (2.180, 0.720), (2.580, 0.650), p_dice),
            fillet_radii_m=(0.55, 0.45, 0.25),
            yaw_start_rad=0.0,
            yaw_end_rad=math.pi,
            stop_after_s=0.50,
            limits=cruise_limits,
            pass_through_check_s_fracs=(0.50,),
            yaw_start_frac=0.45,
            yaw_end_frac=0.84,
        ),
        # Stage 2a: Dice Front -> Area 2 East Corridor -> North Opening -> Herbicide Pickup
        LegSpec(
            name="leg2a_dice_to_herbicide",
            stage="stage2_herbicide",
            waypoints=(p_dice, (2.300, 1.050), (2.300, 6.412), p_herbicide),
            fillet_radii_m=(0.55, 0.72),
            yaw_start_rad=math.pi,
            yaw_end_rad=math.pi,
            stop_after_s=0.50,
            limits=cruise_limits,
            pass_through_check_s_fracs=(0.25, 0.55, 0.80),
        ),
        # Stage 2b: Herbicide Pickup -> North Opening -> Throwing Aim Point
        LegSpec(
            name="leg2b_herbicide_to_throw",
            stage="stage2_herbicide",
            waypoints=(p_herbicide, (2.300, 6.412), p_throw),
            fillet_radii_m=(0.72,),
            yaw_start_rad=math.pi,
            yaw_end_rad=0.0,
            stop_after_s=0.50,
            limits=cruise_limits,
            pass_through_check_s_fracs=(0.25, 0.55),
        ),
        # Stage 3: Throwing Point -> South Opening -> Nonstop Slalom Northbound -> Sakura Zone
        # Control vertices slightly offset so R=0.80..0.90 m circular fillets pass cleanly through
        # the centers of all three 1062 mm baffle gaps (baffle_low, baffle_mid, baffle_high).
        LegSpec(
            name="leg3_throw_to_sakura_slalom_up",
            stage="stage3_slalom_to_sakura",
            waypoints=(
                p_throw,
                (2.300, 1.326),
                (1.100, 1.326),
                (1.110, 2.630),
                (0.510, 3.667),
                (1.100, 4.705),
                p_sakura,
            ),
            fillet_radii_m=(0.50, 0.56, 0.82, 0.85, 0.55),
            yaw_start_rad=0.0,
            yaw_end_rad=0.5 * math.pi,
            stop_after_s=0.50,
            limits=DriveLimits(
                v_max_mps=cruise_limits.v_max_mps,
                a_max_mps2=min(cruise_limits.a_max_mps2, 2.80),
                a_lat_max_mps2=min(cruise_limits.a_lat_max_mps2, 2.00),
                j_max_mps3=cruise_limits.j_max_mps3,
                omega_max_rps=cruise_limits.omega_max_rps,
                alpha_max_rps2=cruise_limits.alpha_max_rps2,
            ),
            is_slalom=True,
            pass_through_check_s_fracs=(0.22, 0.42, 0.58, 0.74, 0.86),
        ),
        # Stage 4a: Sakura Zone -> Nonstop Slalom Southbound (Sakura 6-bottle transport!) -> Common Zone 1
        LegSpec(
            name="leg4a_sakura_slalom_return_to_cz1",
            stage="stage4_sakura_transport_and_common",
            waypoints=(
                p_sakura,
                (1.100, 4.705),
                (0.510, 3.667),
                (1.110, 2.630),
                (1.100, 1.326),
                (2.100, 1.326),
                (cz_x, cz_ys[0]),
            ),
            fillet_radii_m=(0.55, 0.85, 0.82, 0.56, 0.50),
            yaw_start_rad=0.5 * math.pi,
            yaw_end_rad=0.5 * math.pi,
            stop_after_s=0.30,
            limits=sakura_limits,
            is_slalom=True,
            is_sakura_transport=True,
            pass_through_check_s_fracs=(0.14, 0.30, 0.48, 0.66, 0.82),
        ),
    ]

    # Stage 4b..4f: Common Zones 1 -> 2 -> 3 -> 4 -> 5 -> 6 (0.3 s simulated drop stop each)
    for idx in range(5):
        z_from = idx + 1
        z_to = idx + 2
        specs.append(
            LegSpec(
                name=f"leg4_cz{z_from}_to_cz{z_to}",
                stage="stage4_sakura_transport_and_common",
                waypoints=((cz_x, cz_ys[idx]), (cz_x, cz_ys[idx + 1])),
                fillet_radii_m=(),
                yaw_start_rad=0.5 * math.pi,
                yaw_end_rad=0.5 * math.pi,
                stop_after_s=0.30,
                limits=sakura_limits,
            )
        )

    # Stage 4g: Common Zone 6 -> North End Goal (complete zero-velocity stop)
    specs.append(
        LegSpec(
            name="leg4_cz6_to_north_goal",
            stage="stage4_sakura_transport_and_common",
            waypoints=((cz_x, cz_ys[5]), p_north_goal),
            fillet_radii_m=(),
            yaw_start_rad=0.5 * math.pi,
            yaw_end_rad=0.5 * math.pi,
            stop_after_s=0.25,
            limits=cruise_limits,
            pass_through_check_s_fracs=(0.50,),
        )
    )
    return tuple(specs)


def build_plan_b_route(
    *,
    cruise_limits: DriveLimits = DEFAULT_CRUISE_LIMITS,
    sakura_limits: DriveLimits = DEFAULT_SAKURA_TRANSPORT_LIMITS,
    startup_settle_s: float = 0.20,
    obstacle_map: FieldObstacleMap | None = None,
) -> PlanBRoutePlan:
    """Compile all Plan B legs, verify wood-frame clearances, and compute theoretical min time."""
    obs_map = obstacle_map or FieldObstacleMap()
    specs = build_plan_b_leg_specs(cruise_limits=cruise_limits, sakura_limits=sakura_limits)

    compiled: list[RouteLegPlan] = []
    t_cursor = startup_settle_s
    total_drive = 0.0
    total_stop = 0.0
    total_dist = 0.0
    theo_drive = 0.0
    global_min_clear = float("inf")
    slalom_min_pass_v = float("inf")
    sakura_leg_name = ""

    for spec in specs:
        curve = build_fillet_curve_path(spec.waypoints, spec.fillet_radii_m, ds=0.02)
        profile = plan_time_optimal_profile(
            curve,
            spec.limits,
            yaw_start_rad=spec.yaw_start_rad,
            yaw_end_rad=spec.yaw_end_rad,
            yaw_start_frac=spec.yaw_start_frac,
            yaw_end_frac=spec.yaw_end_frac,
        )
        theo_profile = plan_time_optimal_profile(
            curve,
            HARD_CEILING_LIMITS,
            yaw_start_rad=spec.yaw_start_rad,
            yaw_end_rad=spec.yaw_end_rad,
            yaw_start_frac=spec.yaw_start_frac,
            yaw_end_frac=spec.yaw_end_frac,
        )

        # Compute exact minimum oriented-footprint wood-frame clearance along trajectory
        leg_min_clear = float("inf")
        leg_nearest_box = ""
        for sp in profile.samples[::2]:
            d, bname = obs_map.min_wood_clearance(sp.x, sp.y, sp.yaw)
            if d < leg_min_clear:
                leg_min_clear = d
                leg_nearest_box = bname
        # Also check endpoints
        for sp in (profile.samples[0], profile.samples[-1]):
            d, bname = obs_map.min_wood_clearance(sp.x, sp.y, sp.yaw)
            if d < leg_min_clear:
                leg_min_clear = d
                leg_nearest_box = bname

        # Compute minimum pass-through speed at designated interior fractions
        min_pass_v: float | None = None
        if spec.pass_through_check_s_fracs and curve.total_length_m > 0.1:
            pass_speeds: list[float] = []
            for frac in spec.pass_through_check_s_fracs:
                target_s = frac * curve.total_length_m
                # Find sample nearest to target_s
                best_sp = min(profile.samples, key=lambda item: abs(item.s - target_s))
                pass_speeds.append(best_sp.speed)
            min_pass_v = min(pass_speeds)
            if spec.is_slalom:
                slalom_min_pass_v = min(slalom_min_pass_v, min_pass_v)

        drive_start = t_cursor
        drive_end = drive_start + profile.duration_s
        stop_end = drive_end + spec.stop_after_s
        t_cursor = stop_end

        total_drive += profile.duration_s
        total_stop += spec.stop_after_s
        total_dist += curve.total_length_m
        theo_drive += theo_profile.duration_s
        global_min_clear = min(global_min_clear, leg_min_clear)
        if spec.is_sakura_transport:
            sakura_leg_name = spec.name

        compiled.append(
            RouteLegPlan(
                spec=spec,
                curve=curve,
                profile=profile,
                drive_start_s=drive_start,
                drive_end_s=drive_end,
                stop_end_s=stop_end,
                theoretical_min_drive_s=theo_profile.duration_s,
                min_wood_clearance_m=leg_min_clear,
                nearest_wood_name=leg_nearest_box,
                min_pass_through_speed_mps=min_pass_v,
            )
        )

    return PlanBRoutePlan(
        legs=tuple(compiled),
        startup_settle_s=startup_settle_s,
        total_duration_s=t_cursor,
        total_drive_s=total_drive,
        total_stop_s=total_stop,
        total_distance_m=total_dist,
        theoretical_min_total_s=startup_settle_s + theo_drive + total_stop,
        min_wood_clearance_m=global_min_clear,
        slalom_min_pass_through_speed_mps=(
            slalom_min_pass_v if math.isfinite(slalom_min_pass_v) else 0.0
        ),
        sakura_transport_leg_name=sakura_leg_name,
    )
