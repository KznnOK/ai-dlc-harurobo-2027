"""Pure-Python proportional waypoint controller with Red-court safety clamping."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class VelocityCommand:
    """Body-frame velocity command (m/s, rad/s) and arrival flag."""

    vx: float
    vy: float
    wz: float
    arrived: bool


@dataclass(frozen=True)
class WaypointController:
    """Holonomic P-controller driving an omnidirectional robot to (target_x, target_y)."""

    target_x: float = 1.40
    target_y: float = 1.40
    kp_linear: float = 1.2
    kp_yaw: float = 1.5
    max_speed_mps: float = 0.6
    max_yaw_rad_s: float = 1.0
    arrival_tolerance_m: float = 0.05
    # Hard safety limit keeping robot (500mm wide) strictly inside Red court (Blue starts at X=3.519m)
    max_safe_x_m: float = 3.00

    def compute(self, x: float, y: float, yaw: float) -> VelocityCommand:
        """Compute body-frame (vx, vy, wz) command from current world pose (x, y, yaw)."""
        clamped_tx = min(self.target_x, self.max_safe_x_m)
        dx = clamped_tx - x
        dy = self.target_y - y
        dist = math.hypot(dx, dy)

        if dist <= self.arrival_tolerance_m:
            return VelocityCommand(vx=0.0, vy=0.0, wz=0.0, arrived=True)

        # World-frame proportional velocity
        vx_w = self.kp_linear * dx
        vy_w = self.kp_linear * dy
        speed = math.hypot(vx_w, vy_w)
        if speed > self.max_speed_mps:
            scale = self.max_speed_mps / speed
            vx_w *= scale
            vy_w *= scale

        # Never command +X velocity if already at/past the Red-court safety line
        if x >= self.max_safe_x_m and vx_w > 0.0:
            vx_w = 0.0

        # Transform world velocity to robot body frame
        c = math.cos(yaw)
        s = math.sin(yaw)
        vx_b = c * vx_w + s * vy_w
        vy_b = -s * vx_w + c * vy_w

        # Hold yaw near 0 rad
        yaw_err = math.atan2(math.sin(-yaw), math.cos(-yaw))
        wz = max(-self.max_yaw_rad_s, min(self.max_yaw_rad_s, self.kp_yaw * yaw_err))
        return VelocityCommand(vx=vx_b, vy=vy_b, wz=wz, arrived=False)


class WaypointSequenceController:
    """Sequential multi-waypoint holonomic controller (e.g., clear Area 1 fence then enter Area 2)."""

    def __init__(
        self,
        waypoints: tuple[tuple[float, float], ...],
        *,
        max_speed_mps: float = 0.6,
        arrival_tolerance_m: float = 0.06,
        max_safe_x_m: float = 3.00,
    ) -> None:
        if not waypoints:
            raise ValueError("waypoints must not be empty")
        self._waypoints = tuple(waypoints)
        self._max_speed_mps = max_speed_mps
        self._arrival_tolerance_m = arrival_tolerance_m
        self._max_safe_x_m = max_safe_x_m
        self._index = 0

    @property
    def current_index(self) -> int:
        return self._index

    def compute(self, x: float, y: float, yaw: float) -> VelocityCommand:
        while self._index < len(self._waypoints):
            tx, ty = self._waypoints[self._index]
            ctrl = WaypointController(
                target_x=tx,
                target_y=ty,
                max_speed_mps=self._max_speed_mps,
                arrival_tolerance_m=self._arrival_tolerance_m,
                max_safe_x_m=self._max_safe_x_m,
            )
            cmd = ctrl.compute(x, y, yaw)
            if not cmd.arrived:
                return cmd
            self._index += 1
        return VelocityCommand(vx=0.0, vy=0.0, wz=0.0, arrived=True)
