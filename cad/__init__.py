"""Python CAD (build123d) package for Kansai Harurobo 2027 (SAKURA AVENUE).

Single source of truth for the two-tier spatial layout:
- Lower tier (z = 0..110 mm, <= 480x480 mm): 4-wheel 45-deg X-omni chassis,
  drive motors, lower frame, and electronics keep-out bay.
- Upper tier (z = 110..650 mm, <= 660x670 mm): herbicide swing-arm + L-cradle (+X),
  dual 3-bottle sakura hands (+/-Y), and dice rotation mechanism (-X).
"""

from cad.spec import PRESET_POSES, RobotPoseConfig

__all__ = ["PRESET_POSES", "RobotPoseConfig"]
