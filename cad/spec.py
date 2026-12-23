"""Parametric CAD specifications, material densities, and pose presets.

All linear dimensions in this module are in millimeters (mm) unless suffixed
with `_M`, `_KG`, `_DEG`, or `_KG_M3`.

Coordinate frame (robot body frame):
- Origin (0, 0, 0): robot XY center on the floor plane (z = 0 mm)
- +X: front (herbicide catapult side)
- +Y: left (left 3-bottle sakura hand side)
- -Y: right (right 3-bottle sakura hand side)
- -X: rear (dice rotation mechanism side)
- +Z: upward
"""

from __future__ import annotations

from dataclasses import dataclass
import math

# =============================================================================
# Rulebook & Two-Tier Spatial Budget Limits (nominal dimensions)
# =============================================================================
STOWED_LIMIT_XY_MM: float = 700.0
STOWED_LIMIT_Z_MM: float = 700.0
DEPLOYED_LIMIT_XYZ_MM: float = 1000.0
MAX_ROBOT_MASS_KG: float = 20.0

LOWER_TIER_Z_MAX_MM: float = 110.0  # Wood fence height is 89 mm -> 21 mm clearance
LOWER_TIER_LIMIT_XY_MM: float = 480.0  # 110 mm clearance per side in 700x700 start zone

UPPER_TIER_Z_MIN_MM: float = 110.0
UPPER_TIER_Z_MAX_MM: float = 650.0
UPPER_TIER_LIMIT_X_MM: float = 660.0
UPPER_TIER_LIMIT_Y_MM: float = 670.0

# Minimum stability margin inside the 4-wheel support polygon (mm)
COG_STABILITY_MARGIN_MM: float = 40.0

# Maximum allowed Boolean intersection volume between independent parts (mm^3)
INTERFERENCE_TOLERANCE_MM3: float = 1.0

# =============================================================================
# Material Densities (kg/m^3) & Component Reference Masses (kg)
# =============================================================================
DENSITY_ALUMINUM_6063_KG_M3: float = 2700.0
DENSITY_PETG_KG_M3: float = 1270.0
DENSITY_POM_KG_M3: float = 1410.0
DENSITY_RUBBER_KG_M3: float = 1200.0
DENSITY_STEEL_KG_M3: float = 7850.0

# Target masses for lumped electromechanical assemblies (kg)
MASS_ELECTRONICS_BAY_KG: float = 3.20  # <= 24V LiPo + MCU + motor drivers + wiring
MASS_OMNI_WHEEL_KG: float = 0.50  # Matches harurobo.urdf.xacro (4 x 0.50 = 2.00 kg)
MASS_DRIVE_MOTOR_KG: float = 0.35  # 4 x 0.35 = 1.40 kg

# =============================================================================
# Lower Tier: 4-Wheel 45-deg X-Omni Chassis & Electronics Bay (mm)
# =============================================================================
WHEEL_DIAMETER_MM: float = 125.0
WHEEL_RADIUS_MM: float = WHEEL_DIAMETER_MM / 2.0  # 62.5 mm
WHEEL_WIDTH_MM: float = 36.0
WHEEL_RADIAL_OFFSET_MM: float = 240.0  # Matches harurobo.urdf.xacro (0.240 m)
WHEEL_XY_OFFSET_MM: float = WHEEL_RADIAL_OFFSET_MM * math.sqrt(0.5)  # 169.706 mm

# Wheel mounting angles (deg): +45 (FL), -45 (FR), +135 (RL), -135 (RR)
WHEEL_ANGLES_DEG: dict[str, float] = {
    "wheel_fl": 45.0,
    "wheel_fr": -45.0,
    "wheel_rl": 135.0,
    "wheel_rr": -135.0,
}

# Drive motor cylindrical envelope (placed radially inward from each wheel)
MOTOR_DIAMETER_MM: float = 42.0
MOTOR_LENGTH_MM: float = 60.0
MOTOR_RADIAL_CENTER_MM: float = 185.0  # Wheel inner face at 240 - 18 = 222 mm -> 7 mm gap

# Lower frame (z = 24..108 mm, chamfered octagon <= 452x452 mm, avoids wheels)
LOWER_FRAME_Z_MIN_MM: float = 24.0
LOWER_FRAME_Z_MAX_MM: float = 108.0
LOWER_FRAME_OUTER_XY_MM: float = 452.0
LOWER_FRAME_CHAMFER_MM: float = 125.0  # Corner cutouts clear the 4 omni wheels
LOWER_FRAME_PLATE_THICKNESS_MM: float = 4.0
LOWER_FRAME_WALL_THICKNESS_MM: float = 10.0

# Electronics keep-out bay (center of lower frame, strictly inside z = 34..100 mm)
ELECTRONICS_BAY_X_MM: float = 180.0
ELECTRONICS_BAY_Y_MM: float = 180.0
ELECTRONICS_BAY_Z_MM: float = 64.0
ELECTRONICS_BAY_Z_MIN_MM: float = 34.0  # 4 mm clearance above bottom plate (z=28)

# =============================================================================
# Upper Tier Deck & Support Columns (z >= 110 mm)
# =============================================================================
UPPER_COLUMN_Z_MIN_MM: float = 110.0
UPPER_COLUMN_Z_MAX_MM: float = 130.0
UPPER_COLUMN_SIZE_MM: float = 20.0
UPPER_COLUMN_OFFSETS_XY_MM: tuple[tuple[float, float], ...] = (
    (180.0, 0.0),
    (-180.0, 0.0),
    (0.0, 180.0),
    (0.0, -180.0),
)

UPPER_DECK_Z_MIN_MM: float = 132.0  # Clears wheel tops (z=125 mm) by 7 mm
UPPER_DECK_THICKNESS_MM: float = 6.0
UPPER_DECK_Z_MAX_MM: float = UPPER_DECK_Z_MIN_MM + UPPER_DECK_THICKNESS_MM  # 138.0 mm
UPPER_DECK_X_MM: float = 460.0
UPPER_DECK_Y_MM: float = 460.0

# =============================================================================
# Mechanism 1 (+X Front-Center): Herbicide Bottle Throwing Catapult
# =============================================================================
# 500 ml PET herbicide bottle nominal: diameter 66 mm, height 205 mm
CATAPULT_PIVOT_X_MM: float = 110.0
CATAPULT_PIVOT_Y_MM: float = 0.0
CATAPULT_PIVOT_Z_MM: float = 180.0
CATAPULT_MOUNT_BASE_Z_MM: float = 144.0  # 2 mm clearance above upper deck (142 mm)
CATAPULT_MOUNT_WIDTH_X_MM: float = 110.0
CATAPULT_MOUNT_WIDTH_Y_MM: float = 120.0

CATAPULT_ARM_LENGTH_MM: float = 430.0  # Nominal ~450 mm including C-holder
CATAPULT_ARM_WIDTH_Y_MM: float = 28.0
CATAPULT_ARM_DEPTH_MM: float = 22.0

# Side-entry C-holder + bottom support at arm tip (for Ø66 mm bottle)
CATAPULT_HOLDER_INNER_RADIUS_MM: float = 36.0
CATAPULT_HOLDER_OUTER_RADIUS_MM: float = 43.0
CATAPULT_HOLDER_HEIGHT_MM: float = 75.0
CATAPULT_HOLDER_BOTTOM_THICKNESS_MM: float = 8.0

# =============================================================================
# Mechanism 2 (+/-Y Left & Right): Dual 3-Bottle Sakura Hands (max 6 bottles)
# =============================================================================
# Z-lift stroke 130 mm + lateral slide stroke 150 mm + 3 individual clamps
SAKURA_BASE_Z_MM: float = 144.0  # 2 mm clearance above upper deck
SAKURA_RAIL_HEIGHT_MM: float = 220.0
SAKURA_RAIL_Y_INNER_MM: float = 175.0  # Clears catapult (+/-60 mm) and dice (+/-130 mm)
SAKURA_RAIL_DEPTH_Y_MM: float = 24.0
SAKURA_RAIL_WIDTH_X_MM: float = 210.0

SAKURA_Z_STROKE_MAX_MM: float = 130.0
SAKURA_SLIDE_STROKE_MAX_MM: float = 150.0

SAKURA_CARRIAGE_X_MM: float = 240.0
SAKURA_CARRIAGE_Y_MM: float = 34.0
SAKURA_CARRIAGE_Z_MM: float = 44.0
SAKURA_CLAMP_PITCH_X_MM: float = 82.0  # 3 bottles at x = -82, 0, +82 mm
SAKURA_CLAMP_DEPTH_Y_MM: float = 74.0  # Holds Ø66 mm PET bottle
SAKURA_CLAMP_HEIGHT_MM: float = 54.0
SAKURA_CLAMP_WALL_MM: float = 7.0
SAKURA_STOWED_CARRIAGE_Z_MM: float = 285.0  # Z center of carriage when stowed

# =============================================================================
# Mechanism 3 (-X Rear): Dice Rotation Mechanism (150 mm sponge cube)
# =============================================================================
# Z-lift stroke 100 mm + parallel clamp + 1-axis wrist rotation
DICE_BASE_Z_MM: float = 144.0  # 2 mm clearance above upper deck
DICE_TOWER_X_INNER_MM: float = -160.0  # Rear side, well clear of catapult (+55..+165)
DICE_TOWER_DEPTH_X_MM: float = 28.0
DICE_TOWER_WIDTH_Y_MM: float = 200.0
DICE_TOWER_HEIGHT_MM: float = 210.0

DICE_Z_STROKE_MAX_MM: float = 100.0
DICE_STOWED_PIVOT_Z_MM: float = 240.0
DICE_WRIST_OFFSET_X_MM: float = -210.0

# Parallel clamp sized for 150 mm cube (inner opening 160 mm)
DICE_CLAMP_OPENING_MM: float = 160.0
DICE_CLAMP_JAW_LENGTH_MM: float = 145.0
DICE_CLAMP_JAW_THICKNESS_MM: float = 14.0
DICE_CLAMP_JAW_HEIGHT_MM: float = 65.0
DICE_CLAMP_BACK_THICKNESS_MM: float = 18.0


@dataclass(frozen=True)
class RobotPoseConfig:
    """Kinematic joint configuration for building a robot assembly pose.

    Attributes:
        name: Identifier for this pose preset.
        catapult_angle_deg: Arm elevation angle from +X horizontal (deg).
            85 deg = near-vertical stowed; 8 deg = forward pickup; 45 deg = throw.
        sakura_left_slide_mm: Lateral outward extension of left (+Y) hand [0..150].
        sakura_left_lift_mm: Downward Z travel of left hand from stowed [0..130].
        sakura_right_slide_mm: Lateral outward extension of right (-Y) hand [0..150].
        sakura_right_lift_mm: Downward Z travel of right hand from stowed [0..130].
        dice_deploy_angle_deg: Clamp pitch from -X horizontal (deg).
            90 deg = stowed pointing upward; 0 deg = deployed horizontally rearward.
        dice_lift_mm: Downward Z travel of dice unit from stowed [0..100].
        dice_wrist_roll_deg: 1-axis dice rotation wrist angle about clamp axis (deg).
    """

    name: str
    catapult_angle_deg: float = 85.0
    sakura_left_slide_mm: float = 0.0
    sakura_left_lift_mm: float = 0.0
    sakura_right_slide_mm: float = 0.0
    sakura_right_lift_mm: float = 0.0
    dice_deploy_angle_deg: float = 90.0
    dice_lift_mm: float = 0.0
    dice_wrist_roll_deg: float = 0.0


PRESET_POSES: dict[str, RobotPoseConfig] = {
    "stowed": RobotPoseConfig(
        name="stowed",
        catapult_angle_deg=85.0,
        sakura_left_slide_mm=0.0,
        sakura_left_lift_mm=0.0,
        sakura_right_slide_mm=0.0,
        sakura_right_lift_mm=0.0,
        dice_deploy_angle_deg=90.0,
        dice_lift_mm=0.0,
        dice_wrist_roll_deg=0.0,
    ),
    "sakura_deployed": RobotPoseConfig(
        name="sakura_deployed",
        catapult_angle_deg=85.0,
        sakura_left_slide_mm=SAKURA_SLIDE_STROKE_MAX_MM,
        sakura_left_lift_mm=110.0,
        sakura_right_slide_mm=SAKURA_SLIDE_STROKE_MAX_MM,
        sakura_right_lift_mm=110.0,
        dice_deploy_angle_deg=90.0,
        dice_lift_mm=0.0,
        dice_wrist_roll_deg=0.0,
    ),
    "dice_deployed": RobotPoseConfig(
        name="dice_deployed",
        catapult_angle_deg=85.0,
        sakura_left_slide_mm=0.0,
        sakura_left_lift_mm=0.0,
        sakura_right_slide_mm=0.0,
        sakura_right_lift_mm=0.0,
        dice_deploy_angle_deg=0.0,
        dice_lift_mm=95.0,
        dice_wrist_roll_deg=45.0,
    ),
    "catapult_pickup": RobotPoseConfig(
        name="catapult_pickup",
        catapult_angle_deg=8.0,
        sakura_left_slide_mm=0.0,
        sakura_left_lift_mm=0.0,
        sakura_right_slide_mm=0.0,
        sakura_right_lift_mm=0.0,
        dice_deploy_angle_deg=90.0,
        dice_lift_mm=0.0,
        dice_wrist_roll_deg=0.0,
    ),
    "catapult_throw": RobotPoseConfig(
        name="catapult_throw",
        catapult_angle_deg=45.0,
        sakura_left_slide_mm=0.0,
        sakura_left_lift_mm=0.0,
        sakura_right_slide_mm=0.0,
        sakura_right_lift_mm=0.0,
        dice_deploy_angle_deg=90.0,
        dice_lift_mm=0.0,
        dice_wrist_roll_deg=0.0,
    ),
}
