"""Lightweight static unit tests for field world assets and CI config."""

from __future__ import annotations

import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[1]
FIELD_SDF = REPO_ROOT / "sim" / "worlds" / "field.sdf"
FIELD_STL = REPO_ROOT / "sim" / "worlds" / "meshes" / "field.stl"
BUILD_WORKFLOW = REPO_ROOT / ".github" / "workflows" / "build-sim-image.yml"
SIM_CI_WORKFLOW = REPO_ROOT / ".github" / "workflows" / "sim-ci.yml"


def test_field_sdf_structure_and_mesh_references() -> None:
    assert FIELD_SDF.is_file(), f"Missing {FIELD_SDF}"
    root = ET.parse(FIELD_SDF).getroot()
    assert root.tag == "sdf"
    assert root.attrib.get("version") == "1.8"

    world = root.find("world")
    assert world is not None
    assert world.attrib.get("name") == "harurobo_field"

    plugins = {
        (p.attrib.get("filename"), p.attrib.get("name"))
        for p in world.findall("plugin")
    }
    assert (
        "ignition-gazebo-physics-system",
        "ignition::gazebo::systems::Physics",
    ) in plugins

    model = world.find("model[@name='field']")
    assert model is not None
    assert (model.findtext("static") or "").strip().lower() == "true"

    pose_values = [float(v) for v in (model.findtext("pose") or "").split()]
    assert len(pose_values) == 6
    assert math.isclose(pose_values[3], math.pi / 2, rel_tol=1e-6, abs_tol=1e-6)

    link = model.find("link[@name='field_link']")
    assert link is not None
    for elem_name in ("collision", "visual"):
        elem = link.find(elem_name)
        assert elem is not None
        mesh = elem.find("geometry/mesh")
        assert mesh is not None
        uri = (mesh.findtext("uri") or "").strip()
        assert uri == "meshes/field.stl"
        assert (FIELD_SDF.parent / uri).is_file()
        scale = [float(v) for v in (mesh.findtext("scale") or "").split()]
        assert scale == [1.0, 1.0, 1.0]


def test_field_stl_is_valid_binary_mesh_in_meters() -> None:
    assert FIELD_STL.is_file(), f"Missing {FIELD_STL}"
    data = FIELD_STL.read_bytes()
    assert len(data) >= 84
    tri_count = struct.unpack("<I", data[80:84])[0]
    assert tri_count > 0
    assert len(data) == 84 + tri_count * 50

    xs, ys, zs = [], [], []
    for idx in range(tri_count):
        offset = 84 + idx * 50
        vals = struct.unpack("<12f", data[offset : offset + 48])
        for v in range(3):
            xs.append(vals[3 + v * 3])
            ys.append(vals[4 + v * 3])
            zs.append(vals[5 + v * 3])

    # 7m x 7m field with ~0.118m wall height (meter units, Y-up in raw STL)
    assert math.isclose(max(xs) - min(xs), 7.0, abs_tol=0.05)
    assert math.isclose(max(zs) - min(zs), 7.0, abs_tol=0.05)
    assert 0.05 < (max(ys) - min(ys)) < 0.5


def test_github_workflows_have_required_settings() -> None:
    build_text = BUILD_WORKFLOW.read_text(encoding="utf-8")
    assert "workflow_dispatch:" in build_text
    assert "docker/Dockerfile" in build_text
    assert "packages: write" in build_text
    assert "ghcr.io" in build_text

    ci_text = SIM_CI_WORKFLOW.read_text(encoding="utf-8")
    assert "pull_request:" in ci_text
    assert "workflow_dispatch:" in ci_text
    assert "timeout-minutes: 15" in ci_text
    assert "GITHUB_TOKEN" in ci_text
    assert "pytest" in ci_text
