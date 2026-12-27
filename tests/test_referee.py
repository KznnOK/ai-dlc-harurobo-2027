"""Unit tests for the SAKURA AVENUE automated referee module (`sim/referee/`)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from sim.referee import (
    BottleState,
    DiceState,
    RefereeConfig,
    RobotState,
    ViolationCode,
    WorldSnapshot,
    evaluate_run,
    evaluate_snapshot,
    find_bottle_common_zone,
    format_json,
    format_markdown,
    is_bottle_fallen,
    is_bottle_upright_grounded,
    tilt_from_quaternion,
    tilt_from_rpy,
    write_report,
)
from sim.worlds.field_map import (
    BLUE_DICE_SQUARE,
    BLUE_START_ZONE,
    COMMON_ZONES,
    FIELD_SIZE_M,
    RED_AREA2,
    RED_DICE_SQUARE,
    RED_START_ZONE,
)
from sim.worlds.objects_spec import (
    OBJECT_SPECS,
    RED_WEED_BOTTLE_Y,
    RED_WEED_ZONE_CENTER_X,
    CourtSide,
)

SAKURA_REST_Z = OBJECT_SPECS["sakura_bottle"].rest_z
WEED_REST_Z = OBJECT_SPECS["weed_bottle"].rest_z
DICE_REST_Z = OBJECT_SPECS["dice"].rest_z


def _make_default_weeds() -> list[BottleState]:
    """Create 3 upright grounded Red weeds + 3 upright grounded Blue weeds."""
    bottles: list[BottleState] = []
    for idx, wy in enumerate(RED_WEED_BOTTLE_Y, start=1):
        bottles.append(
            BottleState(
                name=f"red_weed_{idx:02d}",
                court="red",
                kind="weed_bottle",
                x=RED_WEED_ZONE_CENTER_X,
                y=wy,
                z=WEED_REST_Z,
            )
        )
        bottles.append(
            BottleState(
                name=f"blue_weed_{idx:02d}",
                court="blue",
                kind="weed_bottle",
                x=FIELD_SIZE_M - RED_WEED_ZONE_CENTER_X,
                y=wy,
                z=WEED_REST_Z,
            )
        )
    return bottles


def _make_dice(
    court: CourtSide = "red",
    top_face: int = 1,
    *,
    x: float | None = None,
    y: float | None = None,
    z: float = DICE_REST_Z,
    tilt_rad: float = 0.0,
    linear_speed: float = 0.0,
    angular_speed: float = 0.0,
) -> DiceState:
    square = RED_DICE_SQUARE if court == "red" else BLUE_DICE_SQUARE
    cx, cy = square.center
    return DiceState(
        court=court,
        x=cx if x is None else x,
        y=cy if y is None else y,
        z=z,
        top_face=top_face,
        tilt_rad=tilt_rad,
        linear_speed=linear_speed,
        angular_speed=angular_speed,
    )


def _sakura_in_common_zone(
    zone_idx: int,
    *,
    name: str | None = None,
    court: CourtSide = "red",
    dx: float = 0.0,
    dy: float = 0.0,
    z: float = SAKURA_REST_Z,
    tilt_rad: float = 0.0,
    grasped: bool = False,
) -> BottleState:
    cx, cy = COMMON_ZONES[zone_idx].center
    return BottleState(
        name=name or f"{court}_sakura_{zone_idx:02d}",
        court=court,
        kind="sakura_bottle",
        x=cx + dx,
        y=cy + dy,
        z=z,
        tilt_rad=tilt_rad,
        grasped=grasped,
    )


# =============================================================================
# 1. Normal / Happy-path Scenarios
# =============================================================================


def test_full_mankai_run_scoring_and_zero_violations() -> None:
    """Full run: dice 1->6, Area 2 entry, 6-bottle grasp, 2 opp weeds knocked, Gobuzaki + Mankai."""
    start_x, start_y = RED_START_ZONE.center
    area2_x, area2_y = RED_AREA2.center

    weeds_initial = _make_default_weeds()
    # Knock down 2 Blue opponent weeds later in the run
    weeds_after_attack = [
        (
            BottleState(
                name=b.name,
                court=b.court,
                kind=b.kind,
                x=b.x,
                y=b.y,
                z=0.041,
                tilt_rad=math.radians(85.0),
            )
            if b.name in ("blue_weed_01", "blue_weed_02")
            else b
        )
        for b in weeds_initial
    ]

    # Step 0: Start in Start Zone, dice face=1
    snap0 = WorldSnapshot(
        time_s=0.0,
        robot=RobotState(x=start_x, y=start_y),
        bottles=tuple(weeds_initial),
        dice=(_make_dice("red", top_face=1),),
    )

    # Step 1: Rotate dice to 6 (static & grounded inside dice zone)
    snap1 = WorldSnapshot(
        time_s=5.0,
        robot=RobotState(x=2.8, y=0.4),
        bottles=tuple(weeds_initial),
        dice=(_make_dice("red", top_face=6),),
    )

    # Step 2: Enter Area 2 and grasp 4 sakura + 2 herbicide = 6 bottles (within limit 6)
    grasped_six = [
        BottleState(f"red_sakura_{i:02d}", "red", "sakura_bottle", area2_x, area2_y, 0.3, grasped=True)
        for i in range(1, 5)
    ] + [
        BottleState(f"red_herbicide_{i:02d}", "red", "herbicide_bottle", area2_x, area2_y, 0.3, grasped=True)
        for i in range(1, 3)
    ]
    snap2 = WorldSnapshot(
        time_s=12.0,
        robot=RobotState(x=area2_x, y=area2_y, size_x=0.950, size_y=0.950, size_z=0.800),
        bottles=tuple(weeds_initial + grasped_six),
        dice=(_make_dice("red", top_face=6),),
    )

    # Steps 3..7: Sequentially place sakura in common zones 1..5 while knocking down 2 blue weeds
    placed: list[BottleState] = []
    snaps = [snap0, snap1, snap2]
    t = 20.0
    for z_idx in range(1, 6):
        placed.append(_sakura_in_common_zone(z_idx))
        # Robot extends partially into Common Zone (x_max <= 3.650) which is legal!
        snaps.append(
            WorldSnapshot(
                time_s=t,
                robot=RobotState(x=3.10, y=COMMON_ZONES[z_idx].center[1], size_x=0.800, size_y=0.600),
                bottles=tuple(weeds_after_attack + placed),
                dice=(_make_dice("red", top_face=6),),
            )
        )
        t += 6.0

    # Step 8: Gobuzaki achieved (zones 1..5), now place in zone 12 -> Mankai + declaration
    placed.append(_sakura_in_common_zone(12))
    snaps.append(
        WorldSnapshot(
            time_s=60.0,
            robot=RobotState(
                x=3.00,
                y=6.55,
                size_x=0.900,
                size_y=0.700,
                mankai_declared=True,
            ),
            bottles=tuple(weeds_after_attack + placed),
            dice=(_make_dice("red", top_face=6),),
        )
    )

    result = evaluate_run(snaps)

    assert result.passed is True
    assert result.violations == ()
    assert result.area2_entered is True
    assert result.area2_entry_time_s == pytest.approx(12.0)
    assert result.initial_dice_face == 1
    assert result.final_dice_face == 6
    assert result.dice_changed is True
    assert result.dice_change_time_s == pytest.approx(5.0)
    assert result.sakura_placed_count == 6
    assert result.sakura_placed_zones == (1, 2, 3, 4, 5, 12)
    assert result.gobuzaki_achieved is True
    assert result.mankai_achieved is True
    assert result.mankai_declared is True
    assert result.own_weeds_grounded_count == 3
    assert result.own_weeds_ungrounded_count == 0
    assert result.opponent_weeds_knocked_down_count == 2
    assert result.opponent_weeds_knocked_down_names == ("blue_weed_01", "blue_weed_02")
    assert result.max_simultaneous_grasped == 6
    # 10 (Area2) + 20 (Dice) + 6*30 (Sakura) + 90 (Gobuzaki) + 180 (Mankai) = 480
    assert result.scores.area2_entry == 10
    assert result.scores.dice_change == 20
    assert result.scores.sakura_placement == 180
    assert result.scores.gobuzaki_bonus == 90
    assert result.scores.mankai_bonus == 180
    assert result.scores.weed_penalty == 0
    assert result.total_score == 480


def test_blue_team_symmetric_evaluation() -> None:
    """Referee evaluates Blue court symmetrically when config.team == 'blue'."""
    bx, by = BLUE_START_ZONE.center
    weeds = _make_default_weeds()
    # Knock down 1 red opponent weed
    weeds_attacked = [
        (
            BottleState(b.name, b.court, b.kind, b.x, b.y, 0.041, tilt_rad=math.radians(90.0))
            if b.name == "red_weed_03"
            else b
        )
        for b in weeds
    ]
    snaps = [
        WorldSnapshot(
            time_s=0.0,
            robot=RobotState(x=bx, y=by),
            bottles=tuple(weeds),
            dice=(_make_dice("blue", top_face=2),),
        ),
        WorldSnapshot(
            time_s=10.0,
            robot=RobotState(x=FIELD_SIZE_M - RED_AREA2.center[0], y=RED_AREA2.center[1]),
            bottles=tuple(weeds_attacked + [_sakura_in_common_zone(1, court="blue")]),
            dice=(_make_dice("blue", top_face=5),),
        ),
    ]
    result = evaluate_run(snaps, RefereeConfig(team="blue"))
    assert result.passed is True
    assert result.area2_entered is True
    assert result.dice_changed is True
    assert result.sakura_placed_count == 1
    assert result.opponent_weeds_knocked_down_names == ("red_weed_03",)
    assert result.total_score == 10 + 20 + 30


def test_common_zone_order_allows_opponent_sakura_in_prior_zone() -> None:
    """Zone 2 placement is legal if Zone 1 is occupied by an opponent's sakura bottle."""
    weeds = _make_default_weeds()
    snaps = [
        WorldSnapshot(
            time_s=0.0,
            robot=RobotState(x=1.5, y=2.0),
            bottles=tuple(weeds + [_sakura_in_common_zone(1, court="blue")]),
            dice=(_make_dice("red", top_face=3),),
        ),
        WorldSnapshot(
            time_s=5.0,
            robot=RobotState(x=1.5, y=2.0),
            bottles=tuple(
                weeds
                + [
                    _sakura_in_common_zone(1, court="blue"),
                    _sakura_in_common_zone(2, court="red"),
                ]
            ),
            dice=(_make_dice("red", top_face=3),),
        ),
    ]
    result = evaluate_run(snaps)
    assert result.passed is True
    assert result.sakura_placed_zones == (2,)
    assert result.scores.sakura_placement == 30


# =============================================================================
# 2. Violation Detection Scenarios
# =============================================================================


def test_grasp_limit_exceeded_violation() -> None:
    """Grasping sakura + herbicide bottles above dice top face triggers GRASP_LIMIT_EXCEEDED."""
    weeds = _make_default_weeds()
    grasped = [
        BottleState("red_sakura_01", "red", "sakura_bottle", 1.5, 2.0, 0.3, grasped=True),
        BottleState("red_sakura_02", "red", "sakura_bottle", 1.5, 2.0, 0.3, grasped=True),
        BottleState("red_herbicide_01", "red", "herbicide_bottle", 1.5, 2.0, 0.3, grasped=True),
    ]
    snap = WorldSnapshot(
        time_s=4.0,
        robot=RobotState(x=1.5, y=2.0),
        bottles=tuple(weeds + grasped),
        dice=(_make_dice("red", top_face=2),),
    )
    result = evaluate_snapshot(snap)
    assert result.passed is False
    assert ViolationCode.GRASP_LIMIT_EXCEEDED in result.violation_codes
    assert result.violations[0].details["grasped_count"] == 3
    assert result.violations[0].details["grasp_limit"] == 2


def test_grasp_while_dice_outside_zone_violates_limit_zero() -> None:
    """If dice is outside dice zone, effective grasp limit is 0."""
    weeds = _make_default_weeds()
    grasped = [
        BottleState("red_sakura_01", "red", "sakura_bottle", 1.5, 2.0, 0.3, grasped=True)
    ]
    snap = WorldSnapshot(
        time_s=4.0,
        robot=RobotState(x=1.5, y=2.0),
        bottles=tuple(weeds + grasped),
        dice=(_make_dice("red", top_face=6, x=1.0, y=2.0),),
    )
    result = evaluate_snapshot(snap)
    assert ViolationCode.GRASP_LIMIT_EXCEEDED in result.violation_codes
    assert result.violations[0].details["grasp_limit"] == 0


def test_common_zone_out_of_order_violation() -> None:
    """Placing in zone 2 with zone 1 empty, or zone 12 before Gobuzaki, triggers violation."""
    weeds = _make_default_weeds()
    snaps = [
        WorldSnapshot(
            time_s=0.0,
            robot=RobotState(x=1.5, y=2.0),
            bottles=tuple(weeds),
            dice=(_make_dice("red", top_face=3),),
        ),
        # Skip zone 1, place directly in zone 2
        WorldSnapshot(
            time_s=5.0,
            robot=RobotState(x=1.5, y=2.0),
            bottles=tuple(weeds + [_sakura_in_common_zone(2)]),
            dice=(_make_dice("red", top_face=3),),
        ),
        # Also place in zone 12 with only 1 prior zone (< 5 for Gobuzaki)
        WorldSnapshot(
            time_s=10.0,
            robot=RobotState(x=1.5, y=2.0),
            bottles=tuple(
                weeds + [_sakura_in_common_zone(2), _sakura_in_common_zone(12)]
            ),
            dice=(_make_dice("red", top_face=3),),
        ),
    ]
    result = evaluate_run(snaps)
    assert result.passed is False
    out_of_order = [
        v for v in result.violations if v.code == ViolationCode.COMMON_ZONE_OUT_OF_ORDER
    ]
    assert len(out_of_order) == 2
    assert out_of_order[0].entity == "common_zone_2"
    assert out_of_order[0].details["missing_prior_zones"] == [1]
    assert out_of_order[1].entity == "common_zone_12"
    assert result.mankai_achieved is False


def test_placement_with_fallen_own_weed_violation_and_penalty() -> None:
    """Placing sakura while an own weed bottle is knocked down triggers violation and -15 pt penalty."""
    weeds = _make_default_weeds()
    weeds_one_fallen = [
        (
            BottleState(b.name, b.court, b.kind, b.x, b.y, 0.041, tilt_rad=math.radians(80.0))
            if b.name == "red_weed_01"
            else b
        )
        for b in weeds
    ]
    snaps = [
        WorldSnapshot(
            time_s=0.0,
            robot=RobotState(x=1.5, y=2.0),
            bottles=tuple(weeds_one_fallen),
            dice=(_make_dice("red", top_face=3),),
        ),
        WorldSnapshot(
            time_s=5.0,
            robot=RobotState(x=1.5, y=2.0),
            bottles=tuple(weeds_one_fallen + [_sakura_in_common_zone(1)]),
            dice=(_make_dice("red", top_face=3),),
        ),
    ]
    result = evaluate_run(snaps)
    assert ViolationCode.PLACEMENT_WITH_FALLEN_WEED in result.violation_codes
    assert result.own_weeds_grounded_count == 2
    assert result.own_weeds_ungrounded_count == 1
    assert result.scores.weed_penalty == -15


def test_expanded_size_exceeded_violation_and_exact_boundary() -> None:
    """Robot size == 1.000 m is legal; 1.001 m triggers EXPANDED_SIZE_EXCEEDED."""
    weeds = _make_default_weeds()
    snap_ok = WorldSnapshot(
        time_s=0.0,
        robot=RobotState(x=1.5, y=2.0, size_x=1.000, size_y=1.000, size_z=1.000),
        bottles=tuple(weeds),
        dice=(_make_dice("red", top_face=1),),
    )
    assert evaluate_snapshot(snap_ok).passed is True

    snap_over = WorldSnapshot(
        time_s=1.0,
        robot=RobotState(x=1.5, y=2.0, size_x=1.001, size_y=0.600, size_z=0.500),
        bottles=tuple(weeds),
        dice=(_make_dice("red", top_face=1),),
    )
    res_over = evaluate_snapshot(snap_over)
    assert ViolationCode.EXPANDED_SIZE_EXCEEDED in res_over.violation_codes


def test_opponent_court_intrusion_violation() -> None:
    """Crossing past Common Zone into opponent court or crossing Area 1 center line triggers violation."""
    weeds = _make_default_weeds()
    # Area 1 side: center wood max X is 3.519; robot centered at 3.30 with size_x=0.50 -> max_x=3.55 > 3.519
    snap_south = WorldSnapshot(
        time_s=2.0,
        robot=RobotState(x=3.30, y=0.40, size_x=0.50, size_y=0.50),
        bottles=tuple(weeds),
        dice=(_make_dice("red", top_face=1),),
    )
    res_south = evaluate_snapshot(snap_south)
    assert ViolationCode.OPPONENT_COURT_INTRUSION in res_south.violation_codes

    # Common zone strip: max_x=3.70 > COMMON_ZONE_X_MAX (3.650) -> intrudes into Blue court
    snap_east = WorldSnapshot(
        time_s=3.0,
        robot=RobotState(x=3.45, y=2.50, size_x=0.50, size_y=0.50),
        bottles=tuple(weeds),
        dice=(_make_dice("red", top_face=1),),
    )
    res_east = evaluate_snapshot(snap_east)
    assert ViolationCode.OPPONENT_COURT_INTRUSION in res_east.violation_codes


def test_outer_frame_contact_violation() -> None:
    """Robot projection extending over outer wood frame (X < 0.038 or Y > 6.962) triggers violation."""
    weeds = _make_default_weeds()
    # West wall: min_x = 0.20 - 0.25 = -0.05 < 0.038
    snap_west = WorldSnapshot(
        time_s=1.0,
        robot=RobotState(x=0.20, y=2.00, size_x=0.50, size_y=0.50),
        bottles=tuple(weeds),
        dice=(_make_dice("red", top_face=1),),
    )
    res_west = evaluate_snapshot(snap_west)
    assert ViolationCode.OUTER_FRAME_CONTACT in res_west.violation_codes
    assert "west_overrun_m" in res_west.violations[0].details

    # North wall: max_y = 6.75 + 0.25 = 7.00 > 6.962
    snap_north = WorldSnapshot(
        time_s=1.0,
        robot=RobotState(x=1.50, y=6.75, size_x=0.50, size_y=0.50),
        bottles=tuple(weeds),
        dice=(_make_dice("red", top_face=1),),
    )
    res_north = evaluate_snapshot(snap_north)
    assert ViolationCode.OUTER_FRAME_CONTACT in res_north.violation_codes
    assert "north_overrun_m" in res_north.violations[0].details


def test_illegal_sakura_court_placement_violation() -> None:
    """Placing own sakura inside opponent court or opponent sakura inside own court is a violation."""
    weeds = _make_default_weeds()
    illegal_own = BottleState("red_sakura_01", "red", "sakura_bottle", 5.0, 3.0, SAKURA_REST_Z)
    illegal_opp = BottleState("blue_sakura_01", "blue", "sakura_bottle", 1.5, 3.0, SAKURA_REST_Z)
    snap = WorldSnapshot(
        time_s=5.0,
        robot=RobotState(x=1.5, y=2.0),
        bottles=tuple(weeds + [illegal_own, illegal_opp]),
        dice=(_make_dice("red", top_face=1),),
    )
    result = evaluate_snapshot(snap)
    illegal_events = [
        v for v in result.violations if v.code == ViolationCode.ILLEGAL_SAKURA_COURT_PLACEMENT
    ]
    assert len(illegal_events) == 2


# =============================================================================
# 3. Boundary Conditions & Math Helpers
# =============================================================================


def test_bottle_tilt_and_z_grounding_boundaries() -> None:
    """Verify exact boundary thresholds for bottle upright grounding and fallen detection."""
    cfg = RefereeConfig()
    # 15.0 deg upright -> grounded; 15.1 deg -> not grounded
    b_upright_edge = _sakura_in_common_zone(1, tilt_rad=math.radians(15.0))
    b_tilted_over = _sakura_in_common_zone(1, tilt_rad=math.radians(15.1))
    assert is_bottle_upright_grounded(b_upright_edge, cfg) is True
    assert is_bottle_upright_grounded(b_tilted_over, cfg) is False

    # Z tolerance boundary (+15 mm OK, +16 mm floating)
    b_z_ok = _sakura_in_common_zone(1, z=SAKURA_REST_Z + 0.015)
    b_z_high = _sakura_in_common_zone(1, z=SAKURA_REST_Z + 0.016)
    assert is_bottle_upright_grounded(b_z_ok, cfg) is True
    assert is_bottle_upright_grounded(b_z_high, cfg) is False

    # Fallen detection boundary (44.9 deg not fallen, 45.0 deg fallen)
    w_almost = BottleState("blue_weed_01", "blue", "weed_bottle", 3.8, 2.0, WEED_REST_Z, tilt_rad=math.radians(44.9))
    w_fallen = BottleState("blue_weed_01", "blue", "weed_bottle", 3.8, 2.0, WEED_REST_Z, tilt_rad=math.radians(45.0))
    assert is_bottle_fallen(w_almost, cfg) is False
    assert is_bottle_fallen(w_fallen, cfg) is True


def test_common_zone_footprint_boundary() -> None:
    """Bottle base radius (33 mm) must fit inside Common Zone inner bounds."""
    cfg = RefereeConfig()
    zone1 = COMMON_ZONES[1]
    r = OBJECT_SPECS["sakura_bottle"].radius_m  # 0.033 m

    # 1 mm inside the west boundary -> valid
    b_inside = BottleState(
        "red_sakura_01",
        "red",
        "sakura_bottle",
        x=zone1.x_min + r + 0.001,
        y=zone1.center[1],
        z=SAKURA_REST_Z,
    )
    assert find_bottle_common_zone(b_inside, cfg) == 1

    # 1 mm protruding outside the west boundary -> not counted
    b_protruding = BottleState(
        "red_sakura_01",
        "red",
        "sakura_bottle",
        x=zone1.x_min + r - 0.001,
        y=zone1.center[1],
        z=SAKURA_REST_Z,
    )
    assert find_bottle_common_zone(b_protruding, cfg) is None


def test_dice_change_requires_static_and_grounded_in_zone() -> None:
    """Dice change is not awarded while moving or tilted; awarded once static and grounded."""
    weeds = _make_default_weeds()
    snaps = [
        WorldSnapshot(
            time_s=0.0,
            robot=RobotState(x=0.4, y=0.4),
            bottles=tuple(weeds),
            dice=(_make_dice("red", top_face=1),),
        ),
        # Face changed to 6, but still spinning fast -> not yet awarded
        WorldSnapshot(
            time_s=2.0,
            robot=RobotState(x=2.8, y=0.4),
            bottles=tuple(weeds),
            dice=(_make_dice("red", top_face=6, angular_speed=1.5),),
        ),
        # Still moving linearly -> not yet awarded
        WorldSnapshot(
            time_s=3.0,
            robot=RobotState(x=2.8, y=0.4),
            bottles=tuple(weeds),
            dice=(_make_dice("red", top_face=6, linear_speed=0.2),),
        ),
        # Settled & static -> awarded at t=4.0
        WorldSnapshot(
            time_s=4.0,
            robot=RobotState(x=2.8, y=0.4),
            bottles=tuple(weeds),
            dice=(_make_dice("red", top_face=6, linear_speed=0.01, angular_speed=0.05),),
        ),
    ]
    result = evaluate_run(snaps)
    assert result.dice_changed is True
    assert result.dice_change_time_s == pytest.approx(4.0)
    assert result.scores.dice_change == 20


def test_consecutive_violation_deduplication_and_validation() -> None:
    """Consecutive identical violations deduplicate by default and can be expanded via config."""
    weeds = _make_default_weeds()
    snaps = [
        WorldSnapshot(
            time_s=float(i),
            robot=RobotState(x=1.5, y=2.0, size_x=1.100),
            bottles=tuple(weeds),
            dice=(_make_dice("red", top_face=1),),
        )
        for i in range(3)
    ]
    res_dedup = evaluate_run(snaps, RefereeConfig(deduplicate_consecutive_violations=True))
    res_all = evaluate_run(snaps, RefereeConfig(deduplicate_consecutive_violations=False))
    assert len(res_dedup.violations) == 1
    assert len(res_all.violations) == 3

    with pytest.raises(ValueError, match="at least one"):
        evaluate_run([])
    with pytest.raises(ValueError, match="1..6"):
        DiceState(court="red", x=3.1, y=0.38, z=DICE_REST_Z, top_face=7)


def test_tilt_conversion_helpers() -> None:
    """RPY and quaternion tilt helpers match expected upright / 90-deg / inverted angles."""
    assert tilt_from_rpy(0.0, 0.0) == pytest.approx(0.0, abs=1e-6)
    assert tilt_from_rpy(math.pi / 2.0, 0.0) == pytest.approx(math.pi / 2.0, abs=1e-6)
    assert tilt_from_rpy(0.0, math.radians(15.0)) == pytest.approx(math.radians(15.0), abs=1e-6)

    # Identity quaternion -> 0 rad
    assert tilt_from_quaternion(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0, abs=1e-6)
    # 90-degree rotation around X axis -> pi/2 rad
    s = math.sin(math.pi / 4.0)
    c = math.cos(math.pi / 4.0)
    assert tilt_from_quaternion(s, 0.0, 0.0, c) == pytest.approx(math.pi / 2.0, abs=1e-6)


# =============================================================================
# 4. JSON / Markdown Report Output
# =============================================================================


def test_report_json_markdown_and_file_writer(tmp_path: Path) -> None:
    """Verify JSON payload, Markdown rendering, and file/Job-Summary output."""
    weeds = _make_default_weeds()
    snap = WorldSnapshot(
        time_s=10.0,
        robot=RobotState(x=1.5, y=2.0, size_x=1.050),
        bottles=tuple(weeds + [_sakura_in_common_zone(1)]),
        dice=(_make_dice("red", top_face=4),),
    )
    result = evaluate_snapshot(snap)

    json_str = format_json(result)
    parsed = json.loads(json_str)
    assert parsed["team"] == "red"
    assert parsed["passed"] is False
    assert parsed["total_score"] == 40  # Area2 (10) + Sakura zone 1 (30)
    assert parsed["violation_codes"] == ["expanded_size_exceeded"]

    md_str = format_markdown(result, title="CI Referee Report")
    assert "## CI Referee Report" in md_str
    assert "FAIL (1 violation(s))" in md_str
    assert "`expanded_size_exceeded`" in md_str
    assert "40 pts" in md_str

    json_path = tmp_path / "referee.json"
    md_path = tmp_path / "referee.md"
    summary_path = tmp_path / "step_summary.md"
    written = write_report(
        result,
        json_path=json_path,
        markdown_path=md_path,
        step_summary_path=summary_path,
        title="CI Referee Report",
    )
    assert set(written.keys()) == {"json", "markdown", "step_summary"}
    assert json.loads(json_path.read_text(encoding="utf-8"))["total_score"] == 40
    assert "## CI Referee Report" in md_path.read_text(encoding="utf-8")
    assert "## CI Referee Report" in summary_path.read_text(encoding="utf-8")
