"""4-wheel 45-deg X-configuration omnidirectional kinematics (Ø125mm wheels default).

Wheel layout in robot body frame (+X forward, +Y left, +Z up):
- FL (front-left):  alpha = +45 deg  (+pi/4)
- FR (front-right): alpha = -45 deg  (-pi/4)
- RL (rear-left):   alpha = +135 deg (+3*pi/4)
- RR (rear-right):  alpha = -135 deg (-3*pi/4)

Each wheel's positive rotation drives tangentially along (-sin(alpha), cos(alpha))
(counter-clockwise around robot +Z), giving:
    omega_i = (-sin(alpha_i) * vx + cos(alpha_i) * vy + L * wz) / R_w
"""

from __future__ import annotations

from dataclasses import dataclass
import math

DEFAULT_WHEEL_DIAMETER_M: float = 0.125
DEFAULT_WHEEL_RADIAL_OFFSET_M: float = 0.240
DEFAULT_MAX_WHEEL_RAD_S: float = 25.0

WHEEL_ANGLES_RAD: tuple[float, float, float, float] = (
    math.pi * 0.25,   # FL (+45 deg)
    -math.pi * 0.25,  # FR (-45 deg)
    math.pi * 0.75,   # RL (+135 deg)
    -math.pi * 0.75,  # RR (-135 deg)
)


@dataclass(frozen=True)
class WheelSpeeds:
    """Target or measured angular velocities [rad/s] for the 4 omni wheels."""

    fl: float
    fr: float
    rl: float
    rr: float

    def as_tuple(self) -> tuple[float, float, float, float]:
        return (self.fl, self.fr, self.rl, self.rr)


@dataclass(frozen=True)
class Omni4XKinematics:
    """Inverse and forward kinematics for a symmetric 4-wheel 45-deg X-omni base."""

    wheel_diameter_m: float = DEFAULT_WHEEL_DIAMETER_M
    wheel_radial_offset_m: float = DEFAULT_WHEEL_RADIAL_OFFSET_M
    max_wheel_rad_s: float = DEFAULT_MAX_WHEEL_RAD_S

    def __post_init__(self) -> None:
        if self.wheel_diameter_m <= 0.0:
            raise ValueError("wheel_diameter_m must be > 0")
        if self.wheel_radial_offset_m <= 0.0:
            raise ValueError("wheel_radial_offset_m must be > 0")
        if self.max_wheel_rad_s <= 0.0:
            raise ValueError("max_wheel_rad_s must be > 0")

    @property
    def wheel_radius_m(self) -> float:
        return self.wheel_diameter_m / 2.0

    def inverse(self, vx: float, vy: float, wz: float, clamp: bool = True) -> WheelSpeeds:
        """Compute 4-wheel angular speeds [rad/s] from body velocity (vx, vy [m/s], wz [rad/s])."""
        r_w = self.wheel_radius_m
        L = self.wheel_radial_offset_m
        raw = [
            (-math.sin(a) * vx + math.cos(a) * vy + L * wz) / r_w
            for a in WHEEL_ANGLES_RAD
        ]
        if clamp:
            peak = max(abs(w) for w in raw)
            if peak > self.max_wheel_rad_s:
                scale = self.max_wheel_rad_s / peak
                raw = [w * scale for w in raw]
        return WheelSpeeds(fl=raw[0], fr=raw[1], rl=raw[2], rr=raw[3])

    def forward(self, wheels: WheelSpeeds) -> tuple[float, float, float]:
        """Estimate body velocity (vx, vy [m/s], wz [rad/s]) from 4-wheel angular speeds."""
        r_w = self.wheel_radius_m
        L = self.wheel_radial_offset_m
        ws = wheels.as_tuple()
        vx = (r_w / 2.0) * sum(-math.sin(a) * w for a, w in zip(WHEEL_ANGLES_RAD, ws))
        vy = (r_w / 2.0) * sum(math.cos(a) * w for a, w in zip(WHEEL_ANGLES_RAD, ws))
        wz = (r_w / (4.0 * L)) * sum(ws)
        return (vx, vy, wz)
