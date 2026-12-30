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
    DICE_MASS_KG as _DICE_MASS_KG,
    DICE_SIDE_M,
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
MASS_HERBICIDE_SWING_MOTOR_KG: float = 0.55  # Swing drive motor + gearbox
MASS_HERBICIDE_CLAMP_SERVO_KG: float = 0.12  # Clamp servo + linkage
MASS_DICE_LIFT_MOTOR_KG: float = 0.25  # Dice Z-lift drive motor + leadscrew
MASS_DICE_ROLL_MOTOR_KG: float = 0.25  # Dice X-axis wrist roll motor + gearbox
MASS_DICE_CLAMP_SERVO_KG: float = 0.12  # Dice parallel clamp servo + linkage

# =============================================================================
# Competition Object Reference: Bottles (500 ml PET) & Dice (150 mm Sponge Cube)
# =============================================================================
DICE_SIDE_MM: float = DICE_SIDE_M * 1000.0  # 150.0 mm
DICE_MASS_KG: float = _DICE_MASS_KG  # 0.100 kg

SAKURA_BOTTLE_BODY_DIAMETER_MM: float = SAKURA_BODY_DIAMETER_M * 1000.0  # 67.0 mm
SAKURA_BOTTLE_BODY_HEIGHT_MM: float = SAKURA_BODY_HEIGHT_M * 1000.0  # 170.0 mm
SAKURA_BOTTLE_NECK_DIAMETER_MM: float = SAKURA_NECK_DIAMETER_M * 1000.0  # 28.0 mm
SAKURA_BOTTLE_NECK_HEIGHT_MM: float = SAKURA_NECK_HEIGHT_M * 1000.0  # 25.0 mm
SAKURA_BOTTLE_CAP_DIAMETER_MM: float = SAKURA_CAP_DIAMETER_M * 1000.0  # 34.0 mm
SAKURA_BOTTLE_CAP_HEIGHT_MM: float = SAKURA_CAP_HEIGHT_M * 1000.0  # 20.0 mm
SAKURA_BOTTLE_TOTAL_HEIGHT_MM: float = SAKURA_HEIGHT_M * 1000.0  # 215.0 mm
SAKURA_BOTTLE_MASS_KG: float = SAKURA_MASS_KG  # 0.150 kg

# 3-tier herbicide 500 ml PET bottle (Issue #22: Ø67x170 body + Ø28x25 neck + Ø34x20 cap, 150 g)
HERBICIDE_BOTTLE_BODY_DIAMETER_MM: float = 67.0
HERBICIDE_BOTTLE_BODY_HEIGHT_MM: float = 170.0
HERBICIDE_BOTTLE_NECK_DIAMETER_MM: float = 28.0
HERBICIDE_BOTTLE_NECK_HEIGHT_MM: float = 25.0
HERBICIDE_BOTTLE_CAP_DIAMETER_MM: float = 34.0
HERBICIDE_BOTTLE_CAP_HEIGHT_MM: float = 20.0
HERBICIDE_BOTTLE_TOTAL_HEIGHT_MM: float = (
    HERBICIDE_BOTTLE_BODY_HEIGHT_MM
    + HERBICIDE_BOTTLE_NECK_HEIGHT_MM
    + HERBICIDE_BOTTLE_CAP_HEIGHT_MM
)  # 215.0 mm
HERBICIDE_BOTTLE_MASS_KG: float = 0.150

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
# Lower-Tier Localization Sensors: Orthogonal Measuring Wheels, IMU, Dual 2D LiDAR
# =============================================================================
# 1. Orthogonal independent measuring wheels (Ø38 mm omni-roller pods + rotary encoders)
#    Mounted inside the +X and +Y cross-arm cavities through clean bottom-plate cutouts,
#    decoupled from the 4 drive wheels so drive slip does not corrupt dead-reckoning.
ODOM_WHEEL_DIAMETER_MM: float = 38.0
ODOM_WHEEL_RADIUS_MM: float = ODOM_WHEEL_DIAMETER_MM / 2.0  # 19.0 mm (floor contact z=0)
ODOM_WHEEL_WIDTH_MM: float = 10.0
ODOM_WHEEL_X_POS_MM: tuple[float, float, float] = (135.0, 0.0, ODOM_WHEEL_RADIUS_MM)
ODOM_WHEEL_Y_POS_MM: tuple[float, float, float] = (0.0, 135.0, ODOM_WHEEL_RADIUS_MM)
ODOM_POD_CUTOUT_HALF_LONG_MM: float = 25.0  # 50 mm cutout clears Ø38 mm wheel by 6 mm/side
ODOM_POD_CUTOUT_HALF_WIDE_MM: float = 12.0  # 24 mm cutout clears 10 mm width by 7 mm/side
MASS_ODOM_WHEEL_POD_KG: float = 0.08  # Wheel + spring arm + rotary encoder per axis

# 2. 6-DoF IMU module (mounted inside -X cross-arm cavity)
IMU_POS_MM: tuple[float, float, float] = (-135.0, 0.0, 39.0)  # z in [34, 44] mm
IMU_SIZE_XYZ_MM: tuple[float, float, float] = (24.0, 24.0, 10.0)
MASS_IMU_KG: float = 0.03

# 3. Single 2D LiDAR (+X front) at laser plane z = 70 mm (< 89 mm wood frames)
#    Mounted forward at x = +220 mm (r = 18 mm -> x_max = 238 mm <= 240 mm lower-tier limit)
#    with recessed +X corner posts so a single scanner achieves a wide 200 deg (+-100 deg) FOV.
LIDAR_LASER_PLANE_Z_MM: float = 70.0  # Scans 89 mm official wood frames with 19 mm top margin
LIDAR_RADIUS_MM: float = 18.0  # Ø36 mm compact 2D ToF scanner
LIDAR_HEIGHT_MM: float = 34.0  # z in [53, 87] mm (25 mm above bottom plate, 17 mm below top plate)
LIDAR_FRONT_POS_MM: tuple[float, float, float] = (220.0, 0.0, LIDAR_LASER_PLANE_Z_MM)
LIDAR_FOV_HALF_DEG: float = 100.0  # Wide 200 deg (+-100 deg) unobstructed forward FOV
LIDAR_NUM_RAYS: int = 201  # 1 deg angular resolution
LIDAR_MIN_RANGE_M: float = 0.08
LIDAR_MAX_RANGE_M: float = 8.0
LOWER_FRAME_LIDAR_WINDOW_HALF_Y_MM: float = 75.0  # Leaves 30 mm recessed corner posts on +X
LOWER_FRAME_FRONT_POST_X_MAX_MM: float = 206.0  # Recessed behind x=220 mm LiDAR for +-100 deg FOV
MASS_LIDAR_KG: float = 0.12  # Single 2D LiDAR unit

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
# Mechanism 1 (+X Front-Center): Herbicide Overhand Swing-Arm + L-Cradle
# =============================================================================
# 2-axis mechanism (Issue #22):
#   1. Swing pitch axis (about +Y): positive URDF revolute angle rotates +Z -> +X
#      (forward throwing sweep), i.e. elevation_deg = STOWED_ANGLE_DEG - deg(q_swing).
#   2. Symmetric left/right clamp jaws (pre-opened at windup, closed only for pickup/carry).
HERBICIDE_PIVOT_X_MM: float = 200.0
HERBICIDE_PIVOT_Y_MM: float = 0.0
HERBICIDE_PIVOT_Z_MM: float = 400.0  # Nominal pivot height (clears rear dice tower at windup)
HERBICIDE_ARM_RADIUS_MM: float = 260.0  # Pivot to bottle hold-center distance
HERBICIDE_MAX_HALF_WIDTH_Y_MM: float = 85.0  # Occupancy envelope y in [-85, +85] mm

# Support tower mounted flush on upper deck (+X perimeter & central beam, z = 138..420 mm)
HERBICIDE_MOUNT_BASE_Z_MM: float = UPPER_DECK_Z_MAX_MM  # 138.0 mm
HERBICIDE_MOUNT_X_MIN_MM: float = 164.0
HERBICIDE_MOUNT_X_MAX_MM: float = 228.0
HERBICIDE_MOUNT_Y_HALF_MM: float = 64.0  # Fits cleanly on upper deck central beam (|y| <= 70)
HERBICIDE_CHEEK_Y_INNER_MM: float = 44.0  # Clears twin arm bars (|y| <= 38) by 6 mm/side
HERBICIDE_CHEEK_Y_OUTER_MM: float = 58.0

# Key elevation angles (side-view deg: +X = 0, +Z = +90, -X = +180)
HERBICIDE_STOWED_ANGLE_DEG: float = 155.0  # Folded back so extended lower rib stays <= 650 mm Z max
HERBICIDE_PICKUP_ANGLE_DEG: float = -58.0
HERBICIDE_WINDUP_ANGLE_DEG: float = 185.0
HERBICIDE_RELEASE_ANGLE_DEG: float = 120.0
HERBICIDE_SWING_ELEV_MIN_DEG: float = -65.0  # Lower bound of elevation (forward pickup limit)
HERBICIDE_SWING_ELEV_MAX_DEG: float = 200.0  # Upper bound of elevation (windup limit)

# Twin hollow-aluminum arm bars (straddle bottle cap Ø34 mm with open center channel |y| <= 22)
HERBICIDE_ARM_BAR_Y_INNER_MM: float = 23.0  # 46 mm inner gap clears Ø34 mm cap by 6 mm/side
HERBICIDE_ARM_BAR_Y_OUTER_MM: float = 35.0  # 12 mm bar width
HERBICIDE_ARM_BAR_HEIGHT_MM: float = 16.0

# L-cradle pocket (defined in pickup-upright bottle frame; open on -X tangent-forward release side)
# Combines rear acceleration push wall (+X body side) + 30 mm neck-hook U-groove (z = 186..194 mm)
# that clears Ø28 mm neck by 1 mm/side and hooks Ø34 mm cap by 2 mm/side against centrifugal pull-out.
HERBICIDE_BOTTLE_HOLD_Z_LOCAL_MM: float = 179.5  # Reference point on bottle axis at radius R
HERBICIDE_BOTTLE_COM_Z_MM: float = 65.0  # Bottom-weighted superball CoM height above bottle base
HERBICIDE_CRADLE_CLEARANCE_MM: float = 1.5  # Radial clearance from Ø67 mm bottle body
HERBICIDE_CRADLE_WALL_THICKNESS_MM: float = 8.0
HERBICIDE_CRADLE_HALF_WIDTH_Y_MM: float = 39.0
HERBICIDE_CRADLE_OUTER_WALL_Z_MIN_MM: float = 112.0  # Upper push-plate & clevis ear lower bound
HERBICIDE_CRADLE_OUTER_WALL_Z_MAX_MM: float = 194.0  # Extends up to neck-hook U-groove top
# Slim lower back-plate support rib extending below bottle CoM (z = 65 mm) so +185 deg static
# pre-open and forward throw acceleration never cantilever-tip the bottle backward.
# Kept 5 mm thick (+6.5 mm past Ø67 body) for 89 mm wood-frame clearance and stowed z_max <= 699 mm.
HERBICIDE_CRADLE_LOWER_RIB_Z_MIN_MM: float = 54.0  # 11 mm below CoM (65 mm); stowed z_max = 698.3 mm
HERBICIDE_CRADLE_LOWER_RIB_THICKNESS_MM: float = 5.0
HERBICIDE_CRADLE_LOWER_RIB_HALF_WIDTH_Y_MM: float = 22.0  # 44 mm centered rib width
HERBICIDE_CRADLE_NECK_HOOK_Z_MIN_MM: float = 186.0  # Strictly above Ø67 mm body top (z = 170 mm)
HERBICIDE_CRADLE_NECK_HOOK_Z_MAX_MM: float = 194.0  # 1 mm below Ø34 mm cap bottom (z = 195 mm)
HERBICIDE_CRADLE_NECK_HOOK_BACK_X_MM: float = -22.0  # Extends 22 mm past bottle axis to hook Ø34 cap
HERBICIDE_CRADLE_NECK_HOOK_OUTER_HALF_Y_MM: float = 28.0  # 13.5 mm tines outside 14.5 mm half-slot
HERBICIDE_CRADLE_NECK_SLOT_HALF_Y_MM: float = 14.5  # 29 mm slot clears Ø28 mm neck by 0.5 mm/side, hooks Ø34 mm cap by 2.5 mm/side

# Symmetric left/right curved clamp jaws (pivoted on cradle outer-wall clevis ears)
HERBICIDE_CLAMP_CLEARANCE_MM: float = 0.4  # Tight radial clearance at nominal closed 0 deg (0 mm^3 penetration)
HERBICIDE_CLAMP_HINGE_X_REL_MM: float = 29.5  # Clears outer wall inner face (x = 35.0 mm) cleanly
HERBICIDE_CLAMP_HINGE_Y_MM: float = 44.0
HERBICIDE_CLAMP_Z_MIN_MM: float = 118.0  # Lowered support band (lower clevis ear z = 112..117 >= 110 mm)
HERBICIDE_CLAMP_Z_MAX_MM: float = 164.0  # Expanded 46 mm vertical grasp span
HERBICIDE_CLAMP_JAW_THICKNESS_MM: float = 6.0
HERBICIDE_CLAMP_JAW_TIP_X_REL_MM: float = -25.0  # Curved hook wraps to y=22.9 mm (10.6 mm/side wrap on Ø67 body)
HERBICIDE_CLAMP_LOWER_ANGLE_DEG: float = -7.0  # Negative squeeze stroke in Gazebo for firm compression grasp
HERBICIDE_CLAMP_CLOSED_ANGLE_DEG: float = 0.0
HERBICIDE_CLAMP_OPEN_ANGLE_DEG: float = 55.0  # Pre-opened at windup: >9 mm exit clearance, max |y| <= 85 mm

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
# Mechanism 3 (-X Rear): 3-Axis Wrist-Roll Dice Rotation Mechanism + Camera
# =============================================================================
# 3-axis mechanism (Issue #29) for 150 mm sponge dice cube:
#   1. Z-lift axis (prismatic, axis="0 0 1"): stowed (z >= 110 mm) / grasp (z=75 mm) / lift_rotate (z=145 mm)
#   2. X-axis wrist roll (revolute, axis="1 0 0"): [-185, +185] deg about dice center X-axis
#   3. Symmetric parallel clamp (prismatic, axis="0 ±1 0"):
#      nominal closed 151 mm (0 mm^3 penetration), URDF squeeze limit 138 mm, full open 201 mm
DICE_BASE_Z_MM: float = UPPER_DECK_Z_MAX_MM  # 138.0 mm (flush on upper deck rear perimeter beam)
DICE_TOWER_X_INNER_MM: float = -196.0  # Sits squarely on upper deck rear beam (x in [-230, -195])
DICE_TOWER_DEPTH_X_MM: float = 32.0  # x in [-228, -196] mm
DICE_TOWER_WIDTH_Y_MM: float = 190.0  # y in [-95, +95] mm
DICE_TOWER_HEIGHT_MM: float = 200.0  # z in [138, 338] mm (clears herbicide windup + bottle)

# Rear-facing camera mount (fixed on top of dice tower, looking along -X pitched down)
DICE_CAMERA_X_MM: float = -246.0
DICE_CAMERA_Y_MM: float = 0.0
DICE_CAMERA_Z_MM: float = 330.0  # Bracket top <= 344 mm (< prior 348 mm tower height)
DICE_CAMERA_PITCH_DOWN_DEG: float = 30.0  # R_z(pi) * R_y(+30 deg) -> -X pitched 30 deg downward

# Z-lift carriage & pivot heights (world Z of X-axis roll centerline = dice center height)
DICE_STOWED_PIVOT_Z_MM: float = 185.0  # All dice parts strictly z >= 110 mm when stowed
DICE_GRASP_PIVOT_Z_MM: float = 75.0  # Center height of 150 mm dice resting on floor (z = 0)
DICE_ROTATE_PIVOT_Z_MM: float = 145.0  # 45 deg corner z_min = 145 - 106.1 = 38.9 mm (>= 20 mm)
DICE_Z_STROKE_MAX_MM: float = 115.0  # URDF prismatic lower = -0.115 m, upper = 0.0 m
DICE_GRASP_LIFT_MM: float = DICE_STOWED_PIVOT_Z_MM - DICE_GRASP_PIVOT_Z_MM  # 110.0 mm
DICE_ROTATE_LIFT_MM: float = DICE_STOWED_PIVOT_Z_MM - DICE_ROTATE_PIVOT_Z_MM  # 40.0 mm
DICE_ROTATE_FLOOR_CLEARANCE_MIN_MM: float = 20.0

# Z-lift carriage & X-axis wrist roll geometry (strictly rearward of upper deck x=-230 mm)
DICE_CARRIAGE_X_MAX_MM: float = -231.0  # 1 mm clear of upper deck (-230), 5 mm clear of lower frame (-226)
DICE_CARRIAGE_X_MIN_MM: float = -241.0
DICE_WRIST_OFFSET_X_MM: float = -242.0  # Wrist roll joint origin X (1 mm clear of carriage)
DICE_CLAMP_GUIDE_X_MAX_MM: float = -246.0
DICE_CLAMP_BACK_X_MM: float = -255.0  # Rear face of parallel clamp guide bar
DICE_WRIST_ROLL_MIN_DEG: float = -185.0
DICE_WRIST_ROLL_MAX_DEG: float = 185.0

# Parallel clamp paddles (symmetric +/-Y prismatic jaws on wrist guide bar)
DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM: float = 151.0  # +0.5 mm/side clearance on 150 mm dice (0 mm^3 penetration)
DICE_CLAMP_SQUEEZE_MIN_WIDTH_MM: float = 138.0  # URDF lower squeeze limit (6 mm/side sponge compression)
DICE_CLAMP_OPEN_WIDTH_MM: float = 201.0  # Full open inner width (25.5 mm/side lateral tolerance)
DICE_CLAMP_STROKE_LOWER_MM: float = 0.5 * (
    DICE_CLAMP_SQUEEZE_MIN_WIDTH_MM - DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM
)  # -6.5 mm/side
DICE_CLAMP_STROKE_UPPER_MM: float = 0.5 * (
    DICE_CLAMP_OPEN_WIDTH_MM - DICE_CLAMP_NOMINAL_CLOSED_WIDTH_MM
)  # +25.0 mm/side
DICE_CLAMP_PADDLE_FLAT_LENGTH_MM: float = 84.0  # Flat grasping face: x in [-339, -255] mm
DICE_CLAMP_PADDLE_TAPER_LENGTH_MM: float = 8.0  # Lead-in outward flare at -X entry tip: x in [-347, -339] mm
DICE_CLAMP_PADDLE_LENGTH_MM: float = (
    DICE_CLAMP_PADDLE_FLAT_LENGTH_MM + DICE_CLAMP_PADDLE_TAPER_LENGTH_MM
)  # 92.0 mm total X depth (tip at x = -347 mm >= -350 mm stowed limit)
DICE_CLAMP_PADDLE_TAPER_FLARE_MM: float = 6.0  # Outward tip guide flare per side
DICE_CLAMP_PADDLE_THICKNESS_MM: float = 10.0
DICE_CLAMP_PADDLE_HEIGHT_MM: float = 90.0  # Z span +/-45 mm around roll centerline
DICE_CUBE_CENTER_X_MM: float = -332.0  # 150 mm cube spans x in [-407, -257] (2 mm clear of guide bar -255)


ForkStateTuple = tuple[bool | float, bool | float, bool | float]


@dataclass(frozen=True)
class RobotPoseConfig:
    """Kinematic joint configuration for building a robot assembly pose.

    Attributes:
        name: Identifier for this pose preset.
        herbicide_angle_deg: Swing-arm side-view elevation angle (deg):
            0 deg = +X forward, +90 deg = +Z upward, +135 deg = stowed,
            +185 deg = windup, +120 deg = release, -58 deg = floor pickup.
        herbicide_clamp_open_deg: Symmetric clamp jaw opening angle per side (deg).
            0 deg = closed (grasping bottle); 55 deg = pre-opened for throw.
        sakura_left_slide_mm: Lateral outward extension of left (+Y) hand [0..150].
        sakura_left_lift_mm: Downward Z travel of left hand from stowed [0..130].
        sakura_right_slide_mm: Lateral outward extension of right (-Y) hand [0..150].
        sakura_right_lift_mm: Downward Z travel of right hand from stowed [0..130].
        sakura_left_fork_retracted: Per-slot retraction for left 3 U-forks (False/0.0 = hold,
            True/1.0 = fully retracted release; floats in [0.0, 1.0] for intermediate steps).
        sakura_right_fork_retracted: Per-slot retraction for right 3 U-forks.
        dice_lift_mm: Downward Z travel of dice unit from stowed [0..115]
            (0 = stowed z=185, 40 = lift_rotate z=145, 110 = grasp z=75).
        dice_wrist_roll_deg: X-axis wrist roll angle (deg) in [-185, +185].
        dice_clamp_open_mm: Per-side outward opening offset from nominal closed (151 mm)
            in [0.0, 25.0] (0.0 = 151 mm nominal closed, 25.0 = 201 mm full open).
    """

    name: str
    herbicide_angle_deg: float = HERBICIDE_STOWED_ANGLE_DEG
    herbicide_clamp_open_deg: float = HERBICIDE_CLAMP_CLOSED_ANGLE_DEG
    sakura_left_slide_mm: float = 0.0
    sakura_left_lift_mm: float = 0.0
    sakura_right_slide_mm: float = 0.0
    sakura_right_lift_mm: float = 0.0
    sakura_left_fork_retracted: ForkStateTuple = (False, False, False)
    sakura_right_fork_retracted: ForkStateTuple = (False, False, False)
    dice_lift_mm: float = 0.0
    dice_wrist_roll_deg: float = 0.0
    dice_clamp_open_mm: float = 0.0


PRESET_POSES: dict[str, RobotPoseConfig] = {
    "stowed": RobotPoseConfig(
        name="stowed",
        herbicide_angle_deg=HERBICIDE_STOWED_ANGLE_DEG,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_CLOSED_ANGLE_DEG,
        sakura_left_slide_mm=0.0,
        sakura_left_lift_mm=0.0,
        sakura_right_slide_mm=0.0,
        sakura_right_lift_mm=0.0,
        sakura_left_fork_retracted=(False, False, False),
        sakura_right_fork_retracted=(False, False, False),
        dice_lift_mm=0.0,
        dice_wrist_roll_deg=0.0,
        dice_clamp_open_mm=0.0,
    ),
    "sakura_deployed": RobotPoseConfig(
        name="sakura_deployed",
        herbicide_angle_deg=HERBICIDE_STOWED_ANGLE_DEG,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_CLOSED_ANGLE_DEG,
        sakura_left_slide_mm=SAKURA_SLIDE_STROKE_MAX_MM,
        sakura_left_lift_mm=110.0,
        sakura_right_slide_mm=SAKURA_SLIDE_STROKE_MAX_MM,
        sakura_right_lift_mm=110.0,
        sakura_left_fork_retracted=(False, False, False),
        sakura_right_fork_retracted=(False, False, False),
        dice_lift_mm=0.0,
        dice_wrist_roll_deg=0.0,
        dice_clamp_open_mm=0.0,
    ),
    "sakura_partial_release": RobotPoseConfig(
        name="sakura_partial_release",
        herbicide_angle_deg=HERBICIDE_STOWED_ANGLE_DEG,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_CLOSED_ANGLE_DEG,
        sakura_left_slide_mm=SAKURA_SLIDE_STROKE_MAX_MM,
        sakura_left_lift_mm=130.0,
        sakura_right_slide_mm=SAKURA_SLIDE_STROKE_MAX_MM,
        sakura_right_lift_mm=130.0,
        sakura_left_fork_retracted=(True, False, False),
        sakura_right_fork_retracted=(False, True, False),
        dice_lift_mm=0.0,
        dice_wrist_roll_deg=0.0,
        dice_clamp_open_mm=0.0,
    ),
    "dice_deployed": RobotPoseConfig(
        name="dice_deployed",
        herbicide_angle_deg=HERBICIDE_STOWED_ANGLE_DEG,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_CLOSED_ANGLE_DEG,
        sakura_left_slide_mm=0.0,
        sakura_left_lift_mm=0.0,
        sakura_right_slide_mm=0.0,
        sakura_right_lift_mm=0.0,
        dice_lift_mm=DICE_ROTATE_LIFT_MM,
        dice_wrist_roll_deg=45.0,
        dice_clamp_open_mm=0.0,
    ),
    "dice_grasp_open": RobotPoseConfig(
        name="dice_grasp_open",
        dice_lift_mm=DICE_GRASP_LIFT_MM,
        dice_wrist_roll_deg=0.0,
        dice_clamp_open_mm=DICE_CLAMP_STROKE_UPPER_MM,
    ),
    "dice_grasp_closed": RobotPoseConfig(
        name="dice_grasp_closed",
        dice_lift_mm=DICE_GRASP_LIFT_MM,
        dice_wrist_roll_deg=0.0,
        dice_clamp_open_mm=0.0,
    ),
    "dice_rotate_0": RobotPoseConfig(
        name="dice_rotate_0",
        dice_lift_mm=DICE_ROTATE_LIFT_MM,
        dice_wrist_roll_deg=0.0,
        dice_clamp_open_mm=0.0,
    ),
    "dice_rotate_45": RobotPoseConfig(
        name="dice_rotate_45",
        dice_lift_mm=DICE_ROTATE_LIFT_MM,
        dice_wrist_roll_deg=45.0,
        dice_clamp_open_mm=0.0,
    ),
    "dice_rotate_90": RobotPoseConfig(
        name="dice_rotate_90",
        dice_lift_mm=DICE_ROTATE_LIFT_MM,
        dice_wrist_roll_deg=90.0,
        dice_clamp_open_mm=0.0,
    ),
    "dice_rotate_180": RobotPoseConfig(
        name="dice_rotate_180",
        dice_lift_mm=DICE_ROTATE_LIFT_MM,
        dice_wrist_roll_deg=180.0,
        dice_clamp_open_mm=0.0,
    ),
    "herbicide_pickup": RobotPoseConfig(
        name="herbicide_pickup",
        herbicide_angle_deg=HERBICIDE_PICKUP_ANGLE_DEG,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_CLOSED_ANGLE_DEG,
    ),
    "herbicide_windup": RobotPoseConfig(
        name="herbicide_windup",
        herbicide_angle_deg=HERBICIDE_WINDUP_ANGLE_DEG,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_OPEN_ANGLE_DEG,
    ),
    "herbicide_release": RobotPoseConfig(
        name="herbicide_release",
        herbicide_angle_deg=HERBICIDE_RELEASE_ANGLE_DEG,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_OPEN_ANGLE_DEG,
    ),
    "herbicide_front_0": RobotPoseConfig(
        name="herbicide_front_0",
        herbicide_angle_deg=0.0,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_OPEN_ANGLE_DEG,
    ),
    "herbicide_top_90": RobotPoseConfig(
        name="herbicide_top_90",
        herbicide_angle_deg=90.0,
        herbicide_clamp_open_deg=HERBICIDE_CLAMP_OPEN_ANGLE_DEG,
    ),
}
