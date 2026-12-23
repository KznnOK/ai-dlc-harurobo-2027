"""Lightweight static unit tests for competition objects spec, SDF, and placement."""

from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from sim.eval.objects_runner import PoseVStreamParser
from sim.worlds.field_map import (
    BLUE_DICE_SQUARE,
    COURT_INNER_MAX_M,
    COURT_INNER_MIN_M,
    FIELD_SIZE_M,
    RED_DICE_SQUARE,
    RED_HERBICIDE_ZONE,
    RED_SAKURA_ZONE,
    RED_SPAWN_XY,
)
from sim.worlds.generate_field_sdf import (
    BoxSpec,
    build_wood_frame_boxes,
    generate_world_sdf,
)
from sim.worlds.objects_spec import (
    DICE_COUNT_PER_COURT,
    DICE_SIDE_M,
    HERBICIDE_COUNT_PER_COURT,
    HERBICIDE_MASS_KG,
    OBJECT_SPECS,
    RED_WEED_ZONE_X_MAX,
    RED_WEED_ZONE_X_MIN,
    SAKURA_COUNT_PER_COURT,
    SAKURA_MASS_KG,
    WEED_COUNT_PER_COURT,
    WEED_MASS_KG,
    ObjectPlacement,
    build_initial_placements,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
OBJECTS_WORLD_SDF = REPO_ROOT / "sim" / "worlds" / "field_with_objects.sdf"

# Robot footprint at initial spawn (500 x 500 mm centered at RED_SPAWN_XY)
ROBOT_HALF_EXTENT_M = 0.250


def _object_aabb_xy(obj: ObjectPlacement) -> tuple[float, float, float, float]:
    r = obj.spec.radius_m
    return (obj.x - r, obj.x + r, obj.y - r, obj.y + r)


def _boxes_overlap_xy(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
    clearance: float = 0.0,
) -> bool:
    return (
        a[1] + clearance > b[0]
        and a[0] - clearance < b[1]
        and a[3] + clearance > b[2]
        and a[2] - clearance < b[3]
    )


def test_field_with_objects_sdf_is_in_sync_with_generator() -> None:
    expected = generate_world_sdf(
        include_robot=True,
        include_objects=True,
        max_step_size=0.002,
        real_time_factor=1.0,
    )
    assert OBJECTS_WORLD_SDF.is_file(), f"Missing {OBJECTS_WORLD_SDF}"
    assert OBJECTS_WORLD_SDF.read_text(encoding="utf-8") == expected


def test_object_specs_match_rulebook_and_valid_inertia() -> None:
    assert set(OBJECT_SPECS.keys()) == {
        "dice",
        "sakura_bottle",
        "herbicide_bottle",
        "weed_bottle",
    }

    # Official rulebook constants (docs/rules.md)
    assert math.isclose(DICE_SIDE_M, 0.150, abs_tol=1e-6)
    assert math.isclose(SAKURA_MASS_KG, 0.150, abs_tol=1e-6)
    assert math.isclose(HERBICIDE_MASS_KG, 0.150, abs_tol=1e-6)
    assert math.isclose(WEED_MASS_KG, 0.150, abs_tol=1e-6)
    assert (
        DICE_COUNT_PER_COURT,
        SAKURA_COUNT_PER_COURT,
        HERBICIDE_COUNT_PER_COURT,
        WEED_COUNT_PER_COURT,
    ) == (1, 15, 5, 3)

    for kind, spec in OBJECT_SPECS.items():
        assert spec.mass_kg > 0.0, f"{kind}: mass must be positive"
        assert spec.height_m > 0.0 and spec.width_m > 0.0, f"{kind}: dimensions must be positive"
        assert spec.mu > 0.0 and spec.mu2 > 0.0, f"{kind}: friction must be positive"
        assert 0.0 <= spec.restitution <= 1.0, f"{kind}: restitution out of [0, 1]"
        assert spec.inertia.is_physically_valid(), f"{kind}: invalid inertia {spec.inertia}"
        assert spec.spawn_z > spec.rest_z, f"{kind}: spawn_z should clear floor"


def test_initial_placements_count_zones_and_no_overlaps() -> None:
    placements = build_initial_placements(include_blue_court=True)
    assert len(placements) == 48
    names = [p.name for p in placements]
    assert len(set(names)) == len(names), "Duplicate object names"

    wood_boxes: list[BoxSpec] = build_wood_frame_boxes()
    rx, ry = RED_SPAWN_XY
    robot_aabb = (
        rx - ROBOT_HALF_EXTENT_M,
        rx + ROBOT_HALF_EXTENT_M,
        ry - ROBOT_HALF_EXTENT_M,
        ry + ROBOT_HALF_EXTENT_M,
    )

    for obj in placements:
        aabb = _object_aabb_xy(obj)
        # Inside outer field inner bounds
        assert aabb[0] >= COURT_INNER_MIN_M - 1e-6, f"{obj.name} outside west inner bound"
        assert aabb[1] <= COURT_INNER_MAX_M + 1e-6, f"{obj.name} outside east inner bound"
        assert aabb[2] >= COURT_INNER_MIN_M - 1e-6, f"{obj.name} outside south inner bound"
        assert aabb[3] <= COURT_INNER_MAX_M + 1e-6, f"{obj.name} outside north inner bound"

        # No overlap with any collidable wood frame
        for wb in wood_boxes:
            if not wb.collidable:
                continue
            assert not _boxes_overlap_xy(aabb, (wb.x_min, wb.x_max, wb.y_min, wb.y_max)), (
                f"{obj.name} overlaps wood frame {wb.name}"
            )

        # No overlap with robot initial spawn footprint
        assert not _boxes_overlap_xy(aabb, robot_aabb), f"{obj.name} overlaps initial robot"

        # Zone containment checks
        if obj.kind == "dice":
            sq = RED_DICE_SQUARE if obj.court == "red" else BLUE_DICE_SQUARE
            assert math.isclose(obj.x, sq.center[0], abs_tol=1e-6)
            assert math.isclose(obj.y, sq.center[1], abs_tol=1e-6)
        elif obj.kind == "sakura_bottle":
            x_min = RED_SAKURA_ZONE.x_min if obj.court == "red" else FIELD_SIZE_M - RED_SAKURA_ZONE.x_max
            x_max = RED_SAKURA_ZONE.x_max if obj.court == "red" else FIELD_SIZE_M - RED_SAKURA_ZONE.x_min
            assert x_min <= aabb[0] and aabb[1] <= x_max
            assert RED_SAKURA_ZONE.y_min <= aabb[2] and aabb[3] <= RED_SAKURA_ZONE.y_max
        elif obj.kind == "herbicide_bottle":
            x_min = RED_HERBICIDE_ZONE.x_min if obj.court == "red" else FIELD_SIZE_M - RED_HERBICIDE_ZONE.x_max
            x_max = RED_HERBICIDE_ZONE.x_max if obj.court == "red" else FIELD_SIZE_M - RED_HERBICIDE_ZONE.x_min
            assert x_min <= aabb[0] and aabb[1] <= x_max
            assert RED_HERBICIDE_ZONE.y_min <= aabb[2] and aabb[3] <= RED_HERBICIDE_ZONE.y_max
        elif obj.kind == "weed_bottle":
            x_min = RED_WEED_ZONE_X_MIN if obj.court == "red" else FIELD_SIZE_M - RED_WEED_ZONE_X_MAX
            x_max = RED_WEED_ZONE_X_MAX if obj.court == "red" else FIELD_SIZE_M - RED_WEED_ZONE_X_MIN
            assert x_min < aabb[0] and aabb[1] < x_max

    # Pairwise non-overlap among all 48 objects
    for i, a in enumerate(placements):
        a_box = _object_aabb_xy(a)
        for b in placements[i + 1 :]:
            b_box = _object_aabb_xy(b)
            assert not _boxes_overlap_xy(a_box, b_box), f"{a.name} overlaps {b.name}"


def test_generated_objects_sdf_xml_matches_specs() -> None:
    root = ET.parse(OBJECTS_WORLD_SDF).getroot()
    world = root.find("world")
    assert world is not None

    # Field and robot still present
    assert world.find("model[@name='field']") is not None
    assert world.find("include[name='harurobo']") is not None

    placements = {p.name: p for p in build_initial_placements(include_blue_court=True)}
    models = {m.attrib["name"]: m for m in world.findall("model") if m.attrib["name"] != "field"}
    assert set(models.keys()) == set(placements.keys())

    for name, obj in placements.items():
        model = models[name]
        spec = obj.spec
        assert model.findtext("static") == "false"

        pose_vals = [float(v) for v in (model.findtext("pose") or "").split()]
        assert math.isclose(pose_vals[0], obj.x, abs_tol=1e-4)
        assert math.isclose(pose_vals[1], obj.y, abs_tol=1e-4)
        assert math.isclose(pose_vals[2], obj.z, abs_tol=1e-4)

        link = model.find(f"link[@name='{name}_link']")
        assert link is not None
        mass = float(link.findtext("inertial/mass") or "0")
        assert math.isclose(mass, spec.mass_kg, abs_tol=1e-4)

        ixx = float(link.findtext("inertial/inertia/ixx") or "0")
        iyy = float(link.findtext("inertial/inertia/iyy") or "0")
        izz = float(link.findtext("inertial/inertia/izz") or "0")
        assert ixx > 0.0 and iyy > 0.0 and izz > 0.0
        assert math.isclose(ixx, spec.inertia.ixx, rel_tol=1e-4)
        assert math.isclose(iyy, spec.inertia.iyy, rel_tol=1e-4)
        assert math.isclose(izz, spec.inertia.izz, rel_tol=1e-4)

        col = link.find(f"collision[@name='{name}_collision']")
        assert col is not None
        if spec.shape == "box":
            dims = [float(v) for v in (col.findtext("geometry/box/size") or "").split()]
            assert dims == [spec.width_m, spec.width_m, spec.height_m]
        else:
            radius = float(col.findtext("geometry/cylinder/radius") or "0")
            length = float(col.findtext("geometry/cylinder/length") or "0")
            assert math.isclose(radius, spec.radius_m, abs_tol=1e-4)
            assert math.isclose(length, spec.height_m, abs_tol=1e-4)


def test_pose_v_stream_parser_parses_multi_model_frames() -> None:
    sample = """header {
  stamp {
    sec: 2
    nsec: 50000000
  }
}
pose {
  name: "red_dice"
  id: 10
  position {
    x: 3.131
    y: 0.382
    z: 0.075
  }
  orientation {
    w: 1
  }
}
pose {
  name: "red_sakura_01"
  id: 11
  position {
    x: 0.1213
    y: 4.834
    z: 0.1025
  }
  orientation {
    x: 0
    y: 0
    z: 0
    w: 1
  }
}

header {
  stamp {
    sec: 2
    nsec: 100000000
  }
}
pose {
  name: "red_dice"
  position {
    x: 3.131
    y: 0.382
    z: 0.0751
  }
}
"""
    parser = PoseVStreamParser()
    frames = []
    for line in sample.splitlines():
        frame = parser.feed_line(line)
        if frame is not None:
            frames.append(frame)
    tail = parser.flush()
    if tail is not None:
        frames.append(tail)

    assert len(frames) == 2
    assert math.isclose(frames[0].sim_time, 2.05, abs_tol=1e-6)
    assert set(frames[0].poses.keys()) == {"red_dice", "red_sakura_01"}
    assert math.isclose(frames[0].poses["red_dice"].z, 0.075, abs_tol=1e-6)
    assert math.isclose(frames[0].poses["red_sakura_01"].roll, 0.0, abs_tol=1e-6)
    assert math.isclose(frames[1].sim_time, 2.10, abs_tol=1e-6)
    assert math.isclose(frames[1].poses["red_dice"].z, 0.0751, abs_tol=1e-6)
