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

from sim.worlds.objects_spec import (
    SAKURA_BODY_DIAMETER_M,
    SAKURA_BODY_HEIGHT_M,
    SAKURA_CAP_DIAMETER_M,
    SAKURA_CAP_HEIGHT_M,
    SAKURA_HEIGHT_M,
    SAKURA_MASS_KG,
    SAKURA_NECK_DIAMETER_M,
    SAKURA_NECK_HEIGHT_M,
)

# =============================================================================
# Rulebook & Two-Tier Spatial Budget Limits (nominal dimensions)
# =============================================================================
STOWED_LIMIT_XY_MM: float = 700.0
STOWED_LIMIT_Z_MM: float = 700.0
DEPLOYED_LIMIT_XYZ_MM: float = 1000.0
MAX_ROBOT_MASS_KG: float = 20.0
TARGET_ROBOT_MASS_MIN_KG: float = 10.0
TARGET_ROBOT_MASS_MAX_KG: float = 16.0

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
# Realistic effective densities for real robot construction:
# - Structural frames & lift columns: hollow square aluminum tubing (~800 kg/m^3)
# - End-effector parts (forks, guides, holders, clamps, brackets): 3D-printed PETG/PLA (~500 kg/m^3)
DENSITY_ALUMINUM_6063_KG_M3: float = 2700.0
DENSITY_HOLLOW_ALUMINUM_KG_M3: float = 800.0
DENSITY_3D_PRINT_RESIN_KG_M3: float = 500.0
DENSITY_PETG_KG_M3: float = 1270.0
DENSITY_POM_KG_M3: float = 1410.0
DENSITY_RUBBER_KG_M3: float = 1200.0
DENSITY_STEEL_KG_M3: float = 7850.0

# Target masses for lumped electromechanical assemblies (kg)
MASS_ELECTRONICS_BAY_KG: float = 3.00  # <= 24V LiPo + MCU + motor drivers + wiring
MASS_OMNI_WHEEL_KG: float = 0.50  # Matches harurobo.urdf.xacro (4 x 0.50 = 2.00 kg)
MASS_DRIVE_MOTOR_KG: float = 0.35  # 4 x 0.35 = 1.40 kg

# =============================================================================
# Competition Object Reference: 3-Tier Sakura Bottle (synced with objects_spec.py)
# =============================================================================
SAKURA_BOTTLE_BODY_DIAMETER_MM: float = SAKURA_BODY_DIAMETER_M * 1000.0  # 67.0 mm
SAKURA_BOTTLE_BODY_HEIGHT_MM: float = SAKURA_BODY_HEIGHT_M * 1000.0  # 170.0 mm
SAKURA_BOTTLE_NECK_DIAMETER_MM: float = SAKURA_NECK_DIAMETER_M * 1000.0  # 28.0 mm
SAKURA_BOTTLE_NECK_HEIGHT_MM: float = SAKURA_NECK_HEIGHT_M * 1000.0  # 25.0 mm
SAKURA_BOTTLE_CAP_DIAMETER_MM: float = SAKURA_CAP_DIAMETER_M * 1000.0  # 34.0 mm
SAKURA_BOTTLE_CAP_HEIGHT_MM: float = SAKURA_CAP_HEIGHT_M * 1000.0  # 20.0 mm
SAKURA_BOTTLE_TOTAL_HEIGHT_MM: float = SAKURA_HEIGHT_M * 1000.0  # 215.0 mm
SAKURA_BOTTLE_MASS_KG: float = SAKURA_MASS_KG  # 0.150 kg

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

# Electronics keep-out bay (center of lower frame, strictly inside z = 34..98 mm)
ELECTRONICS_BAY_X_MM: float = 180.0
ELECTRONICS_BAY_Y_MM: float = 180.0
ELECTRONICS_BAY_Z_MM: float = 64.0
ELECTRONICS_BAY_Z_MIN_MM: float = 34.0  # 6 mm clearance above bottom plate (z=28)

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
CATAPULT_MOUNT_BASE_Z_MM: float = 138.0  # Mounted cleanly on upper deck top (138 mm)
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
# Mechanism 2 (+/-Y Left & Right): Dual 3-Bottle Neck-Hook Sakura Hands
# =============================================================================
# Connected to upper deck via Z-lift tower -> Z-lift carriage -> lateral slide ->
# fork housing -> 3 independent sliding U-forks (neck-ring gravity hook, no clamping arm).
SAKURA_SLOT_COUNT: int = 3
SAKURA_SLOT_PITCH_X_MM: float = 82.0  # 3 bottles at x = -82, 0, +82 mm (15 mm body gap)

# Fixed Z-lift tower mounted directly on upper deck outer beam (y = 195..215, z = 138..396)
SAKURA_BASE_Z_MM: float = UPPER_DECK_Z_MAX_MM  # 138.0 mm (flush on upper deck)
SAKURA_RAIL_HEIGHT_MM: float = 258.0  # Tower top at z = 396 mm
SAKURA_RAIL_Y_INNER_MM: float = 195.0  # Sits on solid upper deck perimeter beam (195..230)
SAKURA_RAIL_DEPTH_Y_MM: float = 20.0  # y = 195..215 mm
SAKURA_RAIL_WIDTH_X_MM: float = 264.0  # x = -132..+132 mm (posts outside all 3 fork tracks)
SAKURA_RAIL_POST_X_MM: float = 18.0  # Vertical posts at |x| = 114..132 mm

# Z-lift & lateral slide strokes
SAKURA_Z_STROKE_MAX_MM: float = 130.0
SAKURA_SLIDE_STROKE_MAX_MM: float = 150.0
SAKURA_STOWED_FORK_Z_MM: float = 320.0  # Fork Z mid when stowed; at lift=130 -> z=190 mm (floor bottle neck)

# Moving Z-lift carriage & fork housing dimensions
SAKURA_LIFT_CARRIAGE_DEPTH_Y_MM: float = 12.0  # y = 215..227 mm
SAKURA_SLIDE_RAIL_MIN_Y_MM: float = 8.0  # Minimum non-degenerate rail span (y = 227..235 + slide)
SAKURA_HOUSING_DEPTH_Y_MM: float = 20.0  # y = (235..255) + slide_mm
SAKURA_BOTTLE_OFFSET_Y_FROM_HOUSING_MM: float = 42.0  # Bottle center y = 297 + slide_mm

# Independent sliding U-fork (neck-hook) geometry
SAKURA_FORK_SLOT_WIDTH_MM: float = 30.0  # Clears Ø28 mm neck by 1 mm/side; hooks Ø34 mm cap by 2 mm/side
SAKURA_FORK_TINE_WIDTH_MM: float = 12.0  # Outer fork width = 30 + 2*12 = 54 mm
SAKURA_FORK_THICKNESS_Z_MM: float = 8.0  # Fits inside 25 mm neck height (z_local = 186..194 mm)
SAKURA_FORK_NECK_Z_CENTER_MM: float = 190.0  # Fork Z mid relative to bottle bottom (cap bottom at 195 mm)
SAKURA_FORK_GROOVE_BACK_OFFSET_MM: float = 16.0  # U-groove back at y_bottle - 16 mm (2 mm clear of Ø28 neck)
SAKURA_FORK_TIP_PAST_CENTER_MM: float = 24.0  # Fork tips extend to y_bottle + 24 mm (319 mm stowed)
SAKURA_FORK_RETRACT_STROKE_MM: float = 45.0  # Retracted tip at y_bottle - 21 mm (4 mm clear of Ø34 cap)

# Lower open sway guide (non-contact rear body rest, no retaining arm)
SAKURA_SWAY_GUIDE_Z_BELOW_FORK_MM: float = 110.0  # Located at z_local = 80 mm (mid-body)
SAKURA_SWAY_GUIDE_CLEARANCE_MM: float = 2.0  # Radial clearance from Ø67 mm bottle body

# =============================================================================
# Mechanism 3 (-X Rear): Dice Rotation Mechanism (150 mm sponge cube)
# =============================================================================
# Z-lift stroke 100 mm + parallel clamp + 1-axis wrist rotation
DICE_BASE_Z_MM: float = UPPER_DECK_Z_MAX_MM  # 138.0 mm (flush on upper deck)
DICE_TOWER_X_INNER_MM: float = -160.0  # Rear side, well clear of catapult (+55..+165)
DICE_TOWER_DEPTH_X_MM: float = 28.0
DICE_TOWER_WIDTH_Y_MM: float = 200.0
DICE_TOWER_HEIGHT_MM: float = 210.0

DICE_Z_STROKE_MAX_MM: float = 100.0
DICE_STOWED_PIVOT_Z_MM: float = 240.0
DICE_WRIST_OFFSET_X_MM: float = -222.0  # Clears dice tower (x=-188) by 1.5 mm when stowed vertically

# Parallel clamp sized for 150 mm cube (inner opening 160 mm)
DICE_CLAMP_OPENING_MM: float = 160.0
DICE_CLAMP_JAW_LENGTH_MM: float = 145.0
DICE_CLAMP_JAW_THICKNESS_MM: float = 14.0
DICE_CLAMP_JAW_HEIGHT_MM: float = 65.0
DICE_CLAMP_BACK_THICKNESS_MM: float = 18.0


ForkStateTuple = tuple[bool | float, bool | float, bool | float]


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
        sakura_left_fork_retracted: Per-slot retraction for left 3 U-forks (False/0.0 = hold,
            True/1.0 = fully retracted release; floats in [0.0, 1.0] for intermediate steps).
        sakura_right_fork_retracted: Per-slot retraction for right 3 U-forks.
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
    sakura_left_fork_retracted: ForkStateTuple = (False, False, False)
    sakura_right_fork_retracted: ForkStateTuple = (False, False, False)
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
        sakura_left_fork_retracted=(False, False, False),
        sakura_right_fork_retracted=(False, False, False),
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
        sakura_left_fork_retracted=(False, False, False),
        sakura_right_fork_retracted=(False, False, False),
        dice_deploy_angle_deg=90.0,
        dice_lift_mm=0.0,
        dice_wrist_roll_deg=0.0,
    ),
    "sakura_partial_release": RobotPoseConfig(
        name="sakura_partial_release",
        catapult_angle_deg=85.0,
        sakura_left_slide_mm=SAKURA_SLIDE_STROKE_MAX_MM,
        sakura_left_lift_mm=130.0,
        sakura_right_slide_mm=SAKURA_SLIDE_STROKE_MAX_MM,
        sakura_right_lift_mm=130.0,
        sakura_left_fork_retracted=(True, False, False),
        sakura_right_fork_retracted=(False, True, False),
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
