"""Pure-Python scoring and rule-violation evaluator for SAKURA AVENUE (2027).

Evaluates a sequence of `WorldSnapshot` instances (or a single snapshot) against
the official competition rules documented in `docs/rules.md` and the field
geometry defined in `sim/worlds/field_map.py` and `sim/worlds/objects_spec.py`.
"""

from __future__ import annotations

from typing import Sequence

from sim.referee.models import (
    BottleState,
    DiceState,
    RefereeConfig,
    RefereeResult,
    RobotState,
    ScoreBreakdown,
    ViolationCode,
    ViolationEvent,
    WorldSnapshot,
)
from sim.worlds.field_map import (
    CENTER_WOOD_MAX_X,
    CENTER_WOOD_MIN_X,
    COMMON_ZONE_START_Y,
    COMMON_ZONE_X_MAX,
    COMMON_ZONE_X_MIN,
    COMMON_ZONES,
    COURT_INNER_MAX_M,
    COURT_INNER_MIN_M,
    FIELD_SIZE_M,
    RED_AREA2,
    RED_DICE_ZONE,
    WOOD_WIDTH_M,
    RectZone,
)
from sim.worlds.objects_spec import (
    DICE_SIDE_M,
    OBJECT_SPECS,
    RED_WEED_ZONE_X_MAX,
    RED_WEED_ZONE_X_MIN,
    CourtSide,
)

# === Official point values (docs/rules.md Section 4) ===
SCORE_AREA2_ENTRY: int = 10
SCORE_DICE_CHANGED: int = 20
SCORE_SAKURA_PLACEMENT: int = 30
SCORE_WEED_PENALTY: int = -15
SCORE_GOBUZAKI_BONUS: int = 90
SCORE_MANKAI_BONUS: int = 180
GOBUZAKI_REQUIRED_ZONES: int = 5
MANKAI_ZONE_INDEX: int = 12


def _mirror_zone_x(zone: RectZone, new_name: str) -> RectZone:
    """Mirror a Red-court RectZone across the field center line X=3.500 m."""
    return RectZone(
        name=new_name,
        x_min=FIELD_SIZE_M - zone.x_max,
        x_max=FIELD_SIZE_M - zone.x_min,
        y_min=zone.y_min,
        y_max=zone.y_max,
    )


# Derived symmetric zones (kept in referee so field_map.py / objects_spec.py stay untouched)
BLUE_AREA2 = _mirror_zone_x(RED_AREA2, "blue_area2")
BLUE_DICE_ZONE = _mirror_zone_x(RED_DICE_ZONE, "blue_dice_zone")

RED_WEED_ZONE = RectZone(
    name="red_weed_zone",
    x_min=RED_WEED_ZONE_X_MIN,
    x_max=RED_WEED_ZONE_X_MAX,
    y_min=COMMON_ZONE_START_Y - WOOD_WIDTH_M,  # 0.962 m
    y_max=COURT_INNER_MAX_M,  # 6.962 m
)
BLUE_WEED_ZONE = _mirror_zone_x(RED_WEED_ZONE, "blue_weed_zone")

# Opponent-only forbidden regions (opponent court excluding shared Common Zones strip)
_BLUE_FORBIDDEN_ZONES: tuple[RectZone, RectZone] = (
    RectZone(
        "blue_forbidden_south",
        x_min=CENTER_WOOD_MAX_X,
        x_max=COURT_INNER_MAX_M,
        y_min=COURT_INNER_MIN_M,
        y_max=COMMON_ZONE_START_Y,
    ),
    RectZone(
        "blue_forbidden_main",
        x_min=COMMON_ZONE_X_MAX,
        x_max=COURT_INNER_MAX_M,
        y_min=COMMON_ZONE_START_Y,
        y_max=COURT_INNER_MAX_M,
    ),
)
_RED_FORBIDDEN_ZONES: tuple[RectZone, RectZone] = (
    RectZone(
        "red_forbidden_south",
        x_min=COURT_INNER_MIN_M,
        x_max=CENTER_WOOD_MIN_X,
        y_min=COURT_INNER_MIN_M,
        y_max=COMMON_ZONE_START_Y,
    ),
    RectZone(
        "red_forbidden_main",
        x_min=COURT_INNER_MIN_M,
        x_max=COMMON_ZONE_X_MIN,
        y_min=COMMON_ZONE_START_Y,
        y_max=COURT_INNER_MAX_M,
    ),
)


def _aabb_overlaps_zone(
    min_x: float, max_x: float, min_y: float, max_y: float, zone: RectZone
) -> bool:
    """Return True if 2D AABB strictly overlaps `zone`."""
    return (
        max_x > zone.x_min
        and min_x < zone.x_max
        and max_y > zone.y_min
        and min_y < zone.y_max
    )


def _footprint_in_zone(
    x: float,
    y: float,
    half_extent: float,
    zone: RectZone,
    *,
    margin: float = 0.0,
    require_full_footprint: bool = True,
) -> bool:
    """Check whether an object's center or full footprint lies inside `zone`."""
    inset = half_extent - margin if require_full_footprint else -margin
    return (
        (zone.x_min + inset) <= x <= (zone.x_max - inset)
        and (zone.y_min + inset) <= y <= (zone.y_max - inset)
    )


def get_area2_zone(team: CourtSide) -> RectZone:
    return RED_AREA2 if team == "red" else BLUE_AREA2


def get_dice_zone(team: CourtSide) -> RectZone:
    return RED_DICE_ZONE if team == "red" else BLUE_DICE_ZONE


def get_weed_zone(team: CourtSide) -> RectZone:
    return RED_WEED_ZONE if team == "red" else BLUE_WEED_ZONE


def get_opponent_forbidden_zones(team: CourtSide) -> tuple[RectZone, RectZone]:
    return _BLUE_FORBIDDEN_ZONES if team == "red" else _RED_FORBIDDEN_ZONES


def get_own_exclusive_zones(team: CourtSide) -> tuple[RectZone, RectZone]:
    return _RED_FORBIDDEN_ZONES if team == "red" else _BLUE_FORBIDDEN_ZONES


def is_bottle_upright_grounded(bottle: BottleState, config: RefereeConfig) -> bool:
    """Return True if a bottle is ungrasped, upright, and resting on the floor."""
    if bottle.grasped:
        return False
    spec = OBJECT_SPECS[bottle.kind]
    if abs(bottle.tilt_rad) > config.bottle_upright_max_tilt_rad:
        return False
    return abs(bottle.z - spec.rest_z) <= config.bottle_ground_z_tolerance_m


def is_bottle_fallen(bottle: BottleState, config: RefereeConfig) -> bool:
    """Return True if a bottle has been knocked over (tilt >= fallen threshold)."""
    if bottle.grasped:
        return False
    return abs(bottle.tilt_rad) >= config.bottle_fallen_min_tilt_rad


def is_bottle_in_zone(
    bottle: BottleState, zone: RectZone, config: RefereeConfig
) -> bool:
    """Return True if bottle's base footprint lies within `zone`."""
    spec = OBJECT_SPECS[bottle.kind]
    return _footprint_in_zone(
        bottle.x,
        bottle.y,
        spec.radius_m,
        zone,
        margin=config.zone_margin_m,
        require_full_footprint=config.require_full_footprint_in_zone,
    )


def find_bottle_common_zone(
    bottle: BottleState, config: RefereeConfig
) -> int | None:
    """Return common zone index (1..12) if bottle is upright-grounded inside it."""
    if not is_bottle_upright_grounded(bottle, config):
        return None
    for idx, zone in COMMON_ZONES.items():
        if is_bottle_in_zone(bottle, zone, config):
            return idx
    return None


def is_dice_grounded_in_zone(
    dice: DiceState, zone: RectZone, config: RefereeConfig
) -> bool:
    """Return True if dice is upright and fully grounded inside `zone`."""
    dice_spec = OBJECT_SPECS["dice"]
    if abs(dice.tilt_rad) > config.dice_upright_max_tilt_rad:
        return False
    if abs(dice.z - dice_spec.rest_z) > config.dice_ground_z_tolerance_m:
        return False
    return _footprint_in_zone(
        dice.x,
        dice.y,
        DICE_SIDE_M / 2.0,
        zone,
        margin=config.zone_margin_m,
        require_full_footprint=config.require_full_footprint_in_zone,
    )


def is_dice_static(dice: DiceState, config: RefereeConfig) -> bool:
    """Return True if dice linear and angular velocities are within static limits."""
    return (
        dice.linear_speed <= config.dice_static_linear_speed_mps
        and dice.angular_speed <= config.dice_static_angular_speed_rps
    )


def _check_outer_frame_contact(
    robot: RobotState, config: RefereeConfig
) -> dict[str, float] | None:
    """Return overrun details if robot AABB contacts outer wood frame top/exterior."""
    min_x, max_x, min_y, max_y = robot.aabb_xy()
    tol = config.outer_frame_tolerance_m
    overruns: dict[str, float] = {}
    if min_x < COURT_INNER_MIN_M - tol:
        overruns["west_overrun_m"] = round(COURT_INNER_MIN_M - min_x, 4)
    if max_x > COURT_INNER_MAX_M + tol:
        overruns["east_overrun_m"] = round(max_x - COURT_INNER_MAX_M, 4)
    if min_y < COURT_INNER_MIN_M - tol:
        overruns["south_overrun_m"] = round(COURT_INNER_MIN_M - min_y, 4)
    if max_y > COURT_INNER_MAX_M + tol:
        overruns["north_overrun_m"] = round(max_y - COURT_INNER_MAX_M, 4)
    return overruns or None


def _check_opponent_intrusion(
    robot: RobotState, team: CourtSide
) -> str | None:
    """Return violated forbidden zone name if robot AABB enters opponent court."""
    min_x, max_x, min_y, max_y = robot.aabb_xy()
    for zone in get_opponent_forbidden_zones(team):
        if _aabb_overlaps_zone(min_x, max_x, min_y, max_y, zone):
            return zone.name
    return None


def _get_team_dice(snapshot: WorldSnapshot, team: CourtSide) -> DiceState | None:
    for d in snapshot.dice:
        if d.court == team:
            return d
    return None


def _count_grasped_bottles(snapshot: WorldSnapshot, team: CourtSide) -> int:
    """Count sakura + herbicide bottles currently grasped by `team`."""
    count = 0
    for b in snapshot.bottles:
        if b.kind not in ("sakura_bottle", "herbicide_bottle"):
            continue
        if b.grasped and (b.grasped_by is None or b.grasped_by == team):
            count += 1
    return count


def _evaluate_weeds(
    snapshot: WorldSnapshot, team: CourtSide, config: RefereeConfig
) -> tuple[int, int, tuple[str, ...]]:
    """Return (own_grounded, own_ungrounded, opponent_knocked_down_names)."""
    own_weed_zone = get_weed_zone(team)
    own_grounded = 0
    own_ungrounded = 0
    opp_fallen: list[str] = []

    for b in snapshot.bottles:
        if b.kind != "weed_bottle":
            continue
        if b.court == team:
            if is_bottle_upright_grounded(b, config) and is_bottle_in_zone(
                b, own_weed_zone, config
            ):
                own_grounded += 1
            else:
                own_ungrounded += 1
        else:
            if is_bottle_fallen(b, config):
                opp_fallen.append(b.name)

    return own_grounded, own_ungrounded, tuple(sorted(opp_fallen))


def _common_zone_occupancy(
    snapshot: WorldSnapshot, team: CourtSide, config: RefereeConfig
) -> tuple[dict[int, list[BottleState]], set[int], set[int]]:
    """Map common zones 1..12 to grounded sakura bottles (all and team-owned)."""
    by_zone: dict[int, list[BottleState]] = {idx: [] for idx in range(1, 13)}
    any_occupied: set[int] = set()
    own_occupied: set[int] = set()

    for b in snapshot.bottles:
        if b.kind != "sakura_bottle":
            continue
        zone_idx = find_bottle_common_zone(b, config)
        if zone_idx is None:
            continue
        by_zone[zone_idx].append(b)
        any_occupied.add(zone_idx)
        if b.court == team:
            own_occupied.add(zone_idx)

    return by_zone, any_occupied, own_occupied


def evaluate_run(
    snapshots: Sequence[WorldSnapshot],
    config: RefereeConfig | None = None,
) -> RefereeResult:
    """Evaluate a time-ordered sequence of `WorldSnapshot`s and compute score & violations."""
    if not snapshots:
        raise ValueError("snapshots must contain at least one WorldSnapshot")

    cfg = config or RefereeConfig()
    team = cfg.team
    area2_zone = get_area2_zone(team)
    dice_zone = get_dice_zone(team)
    own_exclusive_zones = get_own_exclusive_zones(team)
    opp_exclusive_zones = get_opponent_forbidden_zones(team)

    initial_dice = _get_team_dice(snapshots[0], team)
    initial_dice_face: int | None = initial_dice.top_face if initial_dice else None

    area2_entered = False
    area2_entry_time_s: float | None = None
    dice_changed = False
    dice_change_time_s: float | None = None
    opponent_weed_knockdown_time_s: float | None = None
    sakura_completed_time_s: float | None = None
    mankai_declared_time_s: float | None = None
    max_simultaneous_grasped = 0

    violations: list[ViolationEvent] = []
    active_violation_keys: set[tuple[ViolationCode, str]] = set()

    prev_own_zones: set[int] = set()
    prev_any_zones: set[int] = set()

    for snap_idx, snap in enumerate(snapshots):
        frame_violation_keys: set[tuple[ViolationCode, str]] = set()

        def record_violation(
            code: ViolationCode,
            message: str,
            entity: str = "",
            details: dict[str, object] | None = None,
        ) -> None:
            key = (code, entity)
            frame_violation_keys.add(key)
            if cfg.deduplicate_consecutive_violations and key in active_violation_keys:
                return
            violations.append(
                ViolationEvent(
                    code=code,
                    time_s=snap.time_s,
                    message=message,
                    entity=entity,
                    details=details or {},
                )
            )

        # 1. Area 2 entry detection
        if not area2_entered:
            min_x, max_x, min_y, max_y = snap.robot.aabb_xy()
            if area2_zone.contains(snap.robot.x, snap.robot.y) or _aabb_overlaps_zone(
                min_x, max_x, min_y, max_y, area2_zone
            ):
                area2_entered = True
                area2_entry_time_s = snap.time_s

        # 2. Dice state: grounding, static change detection, and grasp limit
        dice = _get_team_dice(snap, team)
        if dice is not None and is_dice_grounded_in_zone(dice, dice_zone, cfg):
            grasp_limit = dice.top_face
            if (
                not dice_changed
                and initial_dice_face is not None
                and dice.top_face != initial_dice_face
                and is_dice_static(dice, cfg)
            ):
                dice_changed = True
                dice_change_time_s = snap.time_s
        else:
            grasp_limit = 0

        # 3. Simultaneous grasp limit violation
        grasped_count = _count_grasped_bottles(snap, team)
        if grasped_count > max_simultaneous_grasped:
            max_simultaneous_grasped = grasped_count
        if grasped_count > grasp_limit:
            record_violation(
                ViolationCode.GRASP_LIMIT_EXCEEDED,
                f"Grasped {grasped_count} bottles exceeding dice limit {grasp_limit}",
                entity="robot",
                details={
                    "grasped_count": grasped_count,
                    "grasp_limit": grasp_limit,
                },
            )

        # 4. Expanded robot dimension limit (1000 mm)
        sx, sy, sz = snap.robot.expanded_dimensions()
        limit = cfg.max_expanded_size_m + cfg.size_tolerance_m
        if sx > limit or sy > limit or sz > limit:
            record_violation(
                ViolationCode.EXPANDED_SIZE_EXCEEDED,
                (
                    f"Robot expanded dimensions ({sx:.3f}, {sy:.3f}, {sz:.3f}) m "
                    f"exceed {cfg.max_expanded_size_m:.3f} m limit"
                ),
                entity="robot",
                details={
                    "size_x_m": round(sx, 4),
                    "size_y_m": round(sy, 4),
                    "size_z_m": round(sz, 4),
                    "limit_m": cfg.max_expanded_size_m,
                },
            )

        # 5. Opponent court intrusion (orthographic projection)
        intruded_zone = _check_opponent_intrusion(snap.robot, team)
        if intruded_zone is not None:
            record_violation(
                ViolationCode.OPPONENT_COURT_INTRUSION,
                f"Robot projection intruded into opponent court ({intruded_zone})",
                entity="robot",
                details={
                    "zone": intruded_zone,
                    "robot_xy": [round(snap.robot.x, 4), round(snap.robot.y, 4)],
                },
            )

        # 6. Outer wood frame top/exterior contact
        overruns = _check_outer_frame_contact(snap.robot, cfg)
        if overruns is not None:
            record_violation(
                ViolationCode.OUTER_FRAME_CONTACT,
                "Robot projection contacted outer wood frame top/exterior",
                entity="robot",
                details=overruns,
            )

        # 7. Weed bottle grounding & opponent weed knockdown
        _own_grounded, own_ungrounded, opp_fallen = _evaluate_weeds(snap, team, cfg)
        own_weeds_all_grounded = own_ungrounded == 0
        if opponent_weed_knockdown_time_s is None and len(opp_fallen) >= 1:
            opponent_weed_knockdown_time_s = snap.time_s

        # 8. Common zone sakura placement order & weed precondition
        _by_zone, any_occupied, own_occupied = _common_zone_occupancy(snap, team, cfg)
        own_prior_now = len(own_occupied - {MANKAI_ZONE_INDEX})
        mankai_achieved_now = (
            own_prior_now >= GOBUZAKI_REQUIRED_ZONES
            and MANKAI_ZONE_INDEX in own_occupied
        )
        if sakura_completed_time_s is None and mankai_achieved_now and len(own_occupied) >= 6:
            sakura_completed_time_s = snap.time_s
        if mankai_declared_time_s is None and snap.robot.mankai_declared and mankai_achieved_now:
            mankai_declared_time_s = snap.time_s
        newly_placed_own_zones = sorted(own_occupied - prev_own_zones)
        # On a single-snapshot run (snap_idx == 0 and len == 1), check existing placements too.
        zones_to_validate = (
            newly_placed_own_zones
            if (snap_idx > 0 or len(snapshots) == 1)
            else []
        )

        for zone_idx in zones_to_validate:
            if not own_weeds_all_grounded:
                record_violation(
                    ViolationCode.PLACEMENT_WITH_FALLEN_WEED,
                    (
                        f"Placed sakura bottle in common_zone_{zone_idx} while "
                        f"{own_ungrounded} own weed bottle(s) are not grounded"
                    ),
                    entity=f"common_zone_{zone_idx}",
                    details={
                        "zone_index": zone_idx,
                        "own_weeds_ungrounded": own_ungrounded,
                    },
                )

            if 2 <= zone_idx <= 11:
                # All smaller zones 1..(zone_idx-1) must hold a sakura bottle (either team)
                missing_prior = [
                    z
                    for z in range(1, zone_idx)
                    if (z not in any_occupied and z not in prev_any_zones)
                ]
                if missing_prior:
                    record_violation(
                        ViolationCode.COMMON_ZONE_OUT_OF_ORDER,
                        (
                            f"Placed sakura bottle in common_zone_{zone_idx} before "
                            f"prior zones {missing_prior} were occupied"
                        ),
                        entity=f"common_zone_{zone_idx}",
                        details={
                            "zone_index": zone_idx,
                            "missing_prior_zones": missing_prior,
                        },
                    )
            elif zone_idx == MANKAI_ZONE_INDEX:
                # Zone 12 requires Gobuzaki (>= 5 own sakura zones among 1..11)
                own_prior_count = len(own_occupied - {MANKAI_ZONE_INDEX})
                if own_prior_count < GOBUZAKI_REQUIRED_ZONES:
                    record_violation(
                        ViolationCode.COMMON_ZONE_OUT_OF_ORDER,
                        (
                            f"Placed sakura bottle in common_zone_12 with only "
                            f"{own_prior_count} prior own zones (Gobuzaki requires {GOBUZAKI_REQUIRED_ZONES})"
                        ),
                        entity=f"common_zone_{MANKAI_ZONE_INDEX}",
                        details={
                            "zone_index": MANKAI_ZONE_INDEX,
                            "own_prior_zones": own_prior_count,
                            "required": GOBUZAKI_REQUIRED_ZONES,
                        },
                    )

        # 9. Illegal sakura bottle placement in wrong team's exclusive court
        for b in snap.bottles:
            if b.kind != "sakura_bottle" or not is_bottle_upright_grounded(b, cfg):
                continue
            if b.court == team:
                if any(is_bottle_in_zone(b, z, cfg) for z in opp_exclusive_zones):
                    record_violation(
                        ViolationCode.ILLEGAL_SAKURA_COURT_PLACEMENT,
                        f"Own sakura bottle '{b.name}' placed inside opponent court",
                        entity=b.name,
                        details={"x": round(b.x, 4), "y": round(b.y, 4)},
                    )
            else:
                if any(is_bottle_in_zone(b, z, cfg) for z in own_exclusive_zones):
                    record_violation(
                        ViolationCode.ILLEGAL_SAKURA_COURT_PLACEMENT,
                        f"Opponent sakura bottle '{b.name}' placed inside own court",
                        entity=b.name,
                        details={"x": round(b.x, 4), "y": round(b.y, 4)},
                    )

        prev_own_zones = own_occupied
        prev_any_zones = any_occupied
        active_violation_keys = frame_violation_keys

    # === Final snapshot scoring ===
    final_snap = snapshots[-1]
    final_dice = _get_team_dice(final_snap, team)
    final_dice_face = final_dice.top_face if final_dice is not None else None

    final_by_zone, _final_any, final_own_zones = _common_zone_occupancy(
        final_snap, team, cfg
    )
    sakura_placed_count = sum(
        1
        for bottles in final_by_zone.values()
        for b in bottles
        if b.court == team
    )
    sakura_placed_zones = tuple(sorted(final_own_zones))

    gobuzaki_achieved = len(final_own_zones) >= GOBUZAKI_REQUIRED_ZONES
    own_prior_zones_for_mankai = len(final_own_zones - {MANKAI_ZONE_INDEX})
    mankai_achieved = (
        own_prior_zones_for_mankai >= GOBUZAKI_REQUIRED_ZONES
        and MANKAI_ZONE_INDEX in final_own_zones
    )

    own_grounded, own_ungrounded, opp_fallen_names = _evaluate_weeds(
        final_snap, team, cfg
    )

    scores = ScoreBreakdown(
        area2_entry=SCORE_AREA2_ENTRY if area2_entered else 0,
        dice_change=SCORE_DICE_CHANGED if dice_changed else 0,
        sakura_placement=sakura_placed_count * SCORE_SAKURA_PLACEMENT,
        gobuzaki_bonus=SCORE_GOBUZAKI_BONUS if gobuzaki_achieved else 0,
        mankai_bonus=SCORE_MANKAI_BONUS if mankai_achieved else 0,
        weed_penalty=own_ungrounded * SCORE_WEED_PENALTY,
    )

    duration_s = max(0.0, final_snap.time_s - snapshots[0].time_s)

    return RefereeResult(
        team=team,
        duration_s=duration_s,
        snapshot_count=len(snapshots),
        scores=scores,
        area2_entered=area2_entered,
        area2_entry_time_s=area2_entry_time_s,
        initial_dice_face=initial_dice_face,
        final_dice_face=final_dice_face,
        dice_changed=dice_changed,
        dice_change_time_s=dice_change_time_s,
        sakura_placed_count=sakura_placed_count,
        sakura_placed_zones=sakura_placed_zones,
        gobuzaki_achieved=gobuzaki_achieved,
        mankai_achieved=mankai_achieved,
        mankai_declared=final_snap.robot.mankai_declared and mankai_achieved,
        own_weeds_grounded_count=own_grounded,
        own_weeds_ungrounded_count=own_ungrounded,
        opponent_weeds_knocked_down_count=len(opp_fallen_names),
        opponent_weeds_knocked_down_names=opp_fallen_names,
        max_simultaneous_grasped=max_simultaneous_grasped,
        violations=tuple(violations),
        opponent_weed_knockdown_time_s=opponent_weed_knockdown_time_s,
        sakura_completed_time_s=sakura_completed_time_s,
        mankai_declared_time_s=mankai_declared_time_s,
    )


def evaluate_snapshot(
    snapshot: WorldSnapshot,
    config: RefereeConfig | None = None,
) -> RefereeResult:
    """Convenience wrapper to evaluate a single `WorldSnapshot`."""
    return evaluate_run([snapshot], config=config)
