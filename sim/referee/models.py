"""Data models for the SAKURA AVENUE automated referee module.

Pure-Python dataclasses representing world snapshots, robot/object states,
referee configuration thresholds, violations, and structured scoring results.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import Enum
import math
from typing import Any, Literal

from sim.worlds.field_map import MAX_EXPANDED_SIZE_M
from sim.worlds.objects_spec import CourtSide

BottleKind = Literal["sakura_bottle", "herbicide_bottle", "weed_bottle"]

# Official ROS 2 topic contract for Mankai declaration (std_msgs/msg/Bool, data=True)
MANKAI_DECLARATION_TOPIC: str = "/referee/mankai_declaration"
MANKAI_DECLARATION_MSG_TYPE: str = "std_msgs/msg/Bool"


class ViolationCode(str, Enum):
    """Rule violation identifiers for Kansai Harurobo 2027 (SAKURA AVENUE)."""

    GRASP_LIMIT_EXCEEDED = "grasp_limit_exceeded"
    COMMON_ZONE_OUT_OF_ORDER = "common_zone_out_of_order"
    PLACEMENT_WITH_FALLEN_WEED = "placement_with_fallen_weed"
    OPPONENT_COURT_INTRUSION = "opponent_court_intrusion"
    OUTER_FRAME_CONTACT = "outer_frame_contact"
    EXPANDED_SIZE_EXCEEDED = "expanded_size_exceeded"
    ILLEGAL_SAKURA_COURT_PLACEMENT = "illegal_sakura_court_placement"


def tilt_from_rpy(roll: float, pitch: float) -> float:
    """Compute tilt angle (radians in [0, pi]) from world Z-up using roll & pitch."""
    cos_tilt = max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))
    return math.acos(cos_tilt)


def tilt_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Compute tilt angle (radians in [0, pi]) of local +Z axis from world +Z."""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 0.0:
        return 0.0
    x, y, _z, _w = qx / norm, qy / norm, qz / norm, qw / norm
    z_up = 1.0 - 2.0 * (x * x + y * y)
    return math.acos(max(-1.0, min(1.0, z_up)))


@dataclass(frozen=True)
class RobotState:
    """Robot pose, expanded bounding dimensions, and declaration state at a timestamp."""

    x: float
    y: float
    z: float = 0.0
    yaw: float = 0.0
    size_x: float = 0.500
    size_y: float = 0.500
    size_z: float = 0.300
    bbox_min_x: float | None = None
    bbox_max_x: float | None = None
    bbox_min_y: float | None = None
    bbox_max_y: float | None = None
    bbox_min_z: float | None = None
    bbox_max_z: float | None = None
    mankai_declared: bool = False

    def aabb_xy(self) -> tuple[float, float, float, float]:
        """Return axis-aligned 2D bounding box (min_x, max_x, min_y, max_y) in meters."""
        if (
            self.bbox_min_x is not None
            and self.bbox_max_x is not None
            and self.bbox_min_y is not None
            and self.bbox_max_y is not None
        ):
            return (self.bbox_min_x, self.bbox_max_x, self.bbox_min_y, self.bbox_max_y)
        c = abs(math.cos(self.yaw))
        s = abs(math.sin(self.yaw))
        half_x = 0.5 * (self.size_x * c + self.size_y * s)
        half_y = 0.5 * (self.size_x * s + self.size_y * c)
        return (self.x - half_x, self.x + half_x, self.y - half_y, self.y + half_y)

    def expanded_dimensions(self) -> tuple[float, float, float]:
        """Return current (size_x, size_y, size_z) bounding dimensions in meters."""
        sx = (
            self.bbox_max_x - self.bbox_min_x
            if (self.bbox_min_x is not None and self.bbox_max_x is not None)
            else self.size_x
        )
        sy = (
            self.bbox_max_y - self.bbox_min_y
            if (self.bbox_min_y is not None and self.bbox_max_y is not None)
            else self.size_y
        )
        sz = (
            self.bbox_max_z - self.bbox_min_z
            if (self.bbox_min_z is not None and self.bbox_max_z is not None)
            else self.size_z
        )
        return (sx, sy, sz)


@dataclass(frozen=True)
class BottleState:
    """State of a single sakura, herbicide, or weed bottle at a timestamp."""

    name: str
    court: CourtSide
    kind: BottleKind
    x: float
    y: float
    z: float
    tilt_rad: float = 0.0
    grasped: bool = False
    grasped_by: CourtSide | None = None
    linear_speed: float = 0.0


@dataclass(frozen=True)
class DiceState:
    """State of a court's 150 mm sponge dice at a timestamp."""

    court: CourtSide
    x: float
    y: float
    z: float
    top_face: int
    tilt_rad: float = 0.0
    linear_speed: float = 0.0
    angular_speed: float = 0.0

    def __post_init__(self) -> None:
        if not (1 <= self.top_face <= 6):
            raise ValueError(f"Dice top_face must be in 1..6, got {self.top_face}")


@dataclass(frozen=True)
class WorldSnapshot:
    """Complete competition world state captured at a single simulation timestamp."""

    time_s: float
    robot: RobotState
    bottles: tuple[BottleState, ...] = ()
    dice: tuple[DiceState, ...] = ()


@dataclass(frozen=True)
class RefereeConfig:
    """Configurable physical and geometric thresholds for rule evaluation."""

    team: CourtSide = "red"
    max_expanded_size_m: float = MAX_EXPANDED_SIZE_M
    size_tolerance_m: float = 1e-4
    outer_frame_tolerance_m: float = 0.002
    bottle_upright_max_tilt_rad: float = math.radians(15.0)
    bottle_ground_z_tolerance_m: float = 0.015
    bottle_fallen_min_tilt_rad: float = math.radians(45.0)
    dice_upright_max_tilt_rad: float = math.radians(15.0)
    dice_ground_z_tolerance_m: float = 0.015
    dice_static_linear_speed_mps: float = 0.05
    dice_static_angular_speed_rps: float = 0.20
    zone_margin_m: float = 0.0
    require_full_footprint_in_zone: bool = True
    deduplicate_consecutive_violations: bool = True


@dataclass(frozen=True)
class ViolationEvent:
    """Single detected rule violation event with timestamp and context."""

    code: ViolationCode
    time_s: float
    message: str
    entity: str = ""
    details: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "code": self.code.value,
            "time_s": round(self.time_s, 4),
            "message": self.message,
            "entity": self.entity,
            "details": self.details,
        }


@dataclass(frozen=True)
class ScoreBreakdown:
    """Itemized score calculation per SAKURA AVENUE official rules."""

    area2_entry: int = 0
    dice_change: int = 0
    sakura_placement: int = 0
    gobuzaki_bonus: int = 0
    mankai_bonus: int = 0
    weed_penalty: int = 0

    @property
    def total(self) -> int:
        return (
            self.area2_entry
            + self.dice_change
            + self.sakura_placement
            + self.gobuzaki_bonus
            + self.mankai_bonus
            + self.weed_penalty
        )

    def to_dict(self) -> dict[str, int]:
        data = asdict(self)
        data["total"] = self.total
        return data


@dataclass(frozen=True)
class RefereeResult:
    """Aggregated evaluation outcome for a simulation run."""

    team: CourtSide
    duration_s: float
    snapshot_count: int
    scores: ScoreBreakdown
    area2_entered: bool
    area2_entry_time_s: float | None
    initial_dice_face: int | None
    final_dice_face: int | None
    dice_changed: bool
    dice_change_time_s: float | None
    sakura_placed_count: int
    sakura_placed_zones: tuple[int, ...]
    gobuzaki_achieved: bool
    mankai_achieved: bool
    mankai_declared: bool
    own_weeds_grounded_count: int
    own_weeds_ungrounded_count: int
    opponent_weeds_knocked_down_count: int
    opponent_weeds_knocked_down_names: tuple[str, ...]
    max_simultaneous_grasped: int
    violations: tuple[ViolationEvent, ...]
    opponent_weed_knockdown_time_s: float | None = None
    sakura_completed_time_s: float | None = None
    mankai_declared_time_s: float | None = None

    @property
    def total_score(self) -> int:
        return self.scores.total

    @property
    def passed(self) -> bool:
        """True if no rule violations were detected during the run."""
        return len(self.violations) == 0

    @property
    def task_order_valid(self) -> bool:
        """True iff dice_done < herbicide_hit < sakura_done < mankai_declared."""
        t_dice = self.dice_change_time_s
        t_herb = self.opponent_weed_knockdown_time_s
        t_sakura = self.sakura_completed_time_s
        t_mankai = self.mankai_declared_time_s
        if None in (t_dice, t_herb, t_sakura, t_mankai):
            return False
        assert t_dice is not None and t_herb is not None and t_sakura is not None and t_mankai is not None
        return t_dice < t_herb < t_sakura < t_mankai

    @property
    def violation_codes(self) -> tuple[ViolationCode, ...]:
        """Unique violation codes detected, preserving first-seen order."""
        seen: list[ViolationCode] = []
        for v in self.violations:
            if v.code not in seen:
                seen.append(v.code)
        return tuple(seen)

    def to_dict(self) -> dict[str, Any]:
        return {
            "team": self.team,
            "duration_s": round(self.duration_s, 4),
            "snapshot_count": self.snapshot_count,
            "passed": self.passed,
            "total_score": self.total_score,
            "scores": self.scores.to_dict(),
            "tasks": {
                "area2_entered": self.area2_entered,
                "area2_entry_time_s": (
                    round(self.area2_entry_time_s, 4)
                    if self.area2_entry_time_s is not None
                    else None
                ),
                "initial_dice_face": self.initial_dice_face,
                "final_dice_face": self.final_dice_face,
                "dice_changed": self.dice_changed,
                "dice_change_time_s": (
                    round(self.dice_change_time_s, 4)
                    if self.dice_change_time_s is not None
                    else None
                ),
                "opponent_weed_knockdown_time_s": (
                    round(self.opponent_weed_knockdown_time_s, 4)
                    if self.opponent_weed_knockdown_time_s is not None
                    else None
                ),
                "sakura_completed_time_s": (
                    round(self.sakura_completed_time_s, 4)
                    if self.sakura_completed_time_s is not None
                    else None
                ),
                "mankai_declared_time_s": (
                    round(self.mankai_declared_time_s, 4)
                    if self.mankai_declared_time_s is not None
                    else None
                ),
                "task_order_valid": self.task_order_valid,
                "sakura_placed_count": self.sakura_placed_count,
                "sakura_placed_zones": list(self.sakura_placed_zones),
                "gobuzaki_achieved": self.gobuzaki_achieved,
                "mankai_achieved": self.mankai_achieved,
                "mankai_declared": self.mankai_declared,
                "own_weeds_grounded_count": self.own_weeds_grounded_count,
                "own_weeds_ungrounded_count": self.own_weeds_ungrounded_count,
                "opponent_weeds_knocked_down_count": self.opponent_weeds_knocked_down_count,
                "opponent_weeds_knocked_down_names": list(
                    self.opponent_weeds_knocked_down_names
                ),
                "max_simultaneous_grasped": self.max_simultaneous_grasped,
            },
            "violation_count": len(self.violations),
            "violation_codes": [c.value for c in self.violation_codes],
            "violations": [v.to_dict() for v in self.violations],
        }
