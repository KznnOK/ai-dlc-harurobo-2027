"""2D wall-segment map extracted from official SAKURA AVENUE 38 x 89 mm wood frames.

Used both by the 2D LiDAR raycast simulator (plant side) and by the robot's
scan-to-map EKF localizer (using only the static known field map).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal, Sequence

from sim.worlds.generate_field_sdf import BoxSpec, build_wood_frame_boxes


@dataclass(frozen=True)
class WallSegment2D:
    """Axis-aligned 2D wall face of an official wood frame (height 89 mm)."""

    x0: float
    y0: float
    x1: float
    y1: float
    nx: float
    ny: float
    axis: Literal["x", "y"]  # "x": vertical wall x=const; "y": horizontal wall y=const


@dataclass(frozen=True)
class CircleObstacle2D:
    """Dynamic circular obstacle at LiDAR laser plane (bottles / dice) for raycast realism."""

    x: float
    y: float
    radius_m: float


def build_field_wall_segments(
    boxes: Sequence[BoxSpec] | None = None,
    *,
    laser_z_m: float = 0.070,
) -> tuple[WallSegment2D, ...]:
    """Convert all collidable wood-frame boxes intersecting `laser_z_m` into 2D segments."""
    src = build_wood_frame_boxes() if boxes is None else boxes
    segs: list[WallSegment2D] = []
    for box in src:
        if not box.collidable:
            continue
        if not (box.z_min <= laser_z_m <= box.z_max):
            continue
        # 4 outward-facing faces of the axis-aligned rectangle
        segs.append(WallSegment2D(box.x_min, box.y_min, box.x_min, box.y_max, -1.0, 0.0, "x"))
        segs.append(WallSegment2D(box.x_max, box.y_min, box.x_max, box.y_max, 1.0, 0.0, "x"))
        segs.append(WallSegment2D(box.x_min, box.y_min, box.x_max, box.y_min, 0.0, -1.0, "y"))
        segs.append(WallSegment2D(box.x_min, box.y_max, box.x_max, box.y_max, 0.0, 1.0, "y"))
    return tuple(segs)


def raycast_2d(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    segments: Sequence[WallSegment2D],
    *,
    obstacles: Sequence[CircleObstacle2D] = (),
    min_range_m: float = 0.08,
    max_range_m: float = 8.0,
) -> float:
    """Return nearest hit distance along unit ray `(ox, oy) + t * (dx, dy)`, or `math.inf`."""
    best_t = max_range_m + 1.0

    # 1. Axis-aligned wood-frame segments
    for seg in segments:
        if seg.axis == "x":
            if abs(dx) < 1e-9:
                continue
            t = (seg.x0 - ox) / dx
            if t < min_range_m or t >= best_t:
                continue
            hy = oy + t * dy
            if seg.y0 <= hy <= seg.y1:
                best_t = t
        else:
            if abs(dy) < 1e-9:
                continue
            t = (seg.y0 - oy) / dy
            if t < min_range_m or t >= best_t:
                continue
            hx = ox + t * dx
            if seg.x0 <= hx <= seg.x1:
                best_t = t

    # 2. Optional dynamic circular obstacles (bottles / dice at laser plane z=70 mm)
    for obs in obstacles:
        fx = ox - obs.x
        fy = oy - obs.y
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - obs.radius_m * obs.radius_m
        disc = b * b - c
        if disc < 0.0:
            continue
        t = -b - math.sqrt(disc)
        if min_range_m <= t < best_t:
            best_t = t

    return best_t if best_t <= max_range_m else math.inf


def nearest_wall_match(
    wx: float,
    wy: float,
    segments: Sequence[WallSegment2D],
    *,
    max_dist_m: float = 0.14,
) -> tuple[float, float, float, float] | None:
    """Find nearest static wood-frame segment to world point `(wx, wy)`.

    Returns `(signed_error_m, nx, ny, abs_dist_m)` where `signed_error_m` is the
    signed distance along outward normal `(nx, ny)`, or `None` if no segment lies
    within `max_dist_m`.
    """
    best_d2 = max_dist_m * max_dist_m
    best_match: tuple[float, float, float, float] | None = None

    for seg in segments:
        if seg.axis == "x":
            # Clamp Y to segment span
            if wy < seg.y0:
                cy = seg.y0
            elif wy > seg.y1:
                cy = seg.y1
            else:
                cy = wy
            dx = wx - seg.x0
            dy = wy - cy
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                # Prefer interior face matches (avoid corner-tangential pull)
                if abs(dy) > 0.015:
                    continue
                best_d2 = d2
                signed = seg.nx * dx
                best_match = (signed, seg.nx, 0.0, math.sqrt(d2))
        else:
            if wx < seg.x0:
                cx = seg.x0
            elif wx > seg.x1:
                cx = seg.x1
            else:
                cx = wx
            dx = wx - cx
            dy = wy - seg.y0
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                if abs(dx) > 0.015:
                    continue
                best_d2 = d2
                signed = seg.ny * dy
                best_match = (signed, 0.0, seg.ny, math.sqrt(d2))

    return best_match
