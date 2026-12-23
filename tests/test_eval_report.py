"""Lightweight pytest unit tests for evaluation metrics and CI report generation."""

from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from sim.eval.eval_metrics import (
    compute_objects_stability_metrics,
    compute_trajectory_metrics,
    inspect_robot_specs,
    save_scenario_summary,
)
from sim.eval.generate_report import (
    generate_report_files,
    render_field_2d_svg,
    render_markdown_summary,
    render_telemetry_timeseries_svg,
)
from sim.eval.objects_runner import ObjectPose
from sim.eval.robot_runner import RobotPose
from sim.worlds.objects_spec import build_initial_placements

REPO_ROOT = Path(__file__).resolve().parents[1]
SIM_CI_WORKFLOW = REPO_ROOT / ".github" / "workflows" / "sim-ci.yml"


def _dummy_area2_poses() -> list[RobotPose]:
    """Synthetic clean trajectory from Red Start Zone (0.388, 0.388) into Area 2 (2.20, 1.40)."""
    waypoints = [
        (0.0, 0.388, 0.388, 0.001, 0.0, 0.0, 0.0),
        (1.0, 1.000, 0.388, 0.000, 0.005, -0.004, 0.01),
        (2.0, 1.800, 0.388, 0.000, 0.008, 0.002, 0.02),
        (3.0, 2.200, 0.388, 0.000, -0.004, 0.005, 0.02),
        (4.0, 2.200, 0.900, 0.001, 0.003, -0.006, 0.01),
        (5.0, 2.200, 1.400, 0.000, 0.001, 0.001, 0.00),
    ]
    return [
        RobotPose(sim_time=t, x=x, y=y, z=z, roll=r, pitch=p, yaw=yaw)
        for t, x, y, z, r, p, yaw in waypoints
    ]


def test_inspect_robot_specs_matches_500mm_10kg_omni_robot() -> None:
    specs = inspect_robot_specs()
    assert math.isclose(specs["size_x_m"], 0.500, abs_tol=1e-3)
    assert math.isclose(specs["size_y_m"], 0.500, abs_tol=1e-3)
    assert math.isclose(specs["size_z_m"], 0.300, abs_tol=1e-3)
    assert math.isclose(specs["total_mass_kg"], 10.0, abs_tol=1e-3)
    assert specs["size_within_initial_limit"] is True
    assert specs["mass_within_limit"] is True
    assert specs["passed"] is True


def test_compute_trajectory_metrics_on_clean_area2_run() -> None:
    metrics = compute_trajectory_metrics(_dummy_area2_poses(), require_area2_entry=True)
    assert metrics["passed"] is True
    assert math.isclose(metrics["duration_sec"], 5.0, abs_tol=1e-4)
    assert metrics["max_speed_mps"] > 0.5
    assert metrics["floor_penetration"] is False
    assert metrics["entered_area2"] is True
    assert metrics["entered_blue_court"] is False
    assert metrics["min_wood_clearance_m"] > 0.0
    assert metrics["score_points"] == 10
    assert len(metrics["trajectory"]) == 6


def test_generate_report_files_creates_valid_markdown_and_svgs(tmp_path: Path) -> None:
    drive_metrics = compute_trajectory_metrics(_dummy_area2_poses(), require_area2_entry=True)
    placements = build_initial_placements(include_blue_court=True)
    dummy_obj_poses = {
        p.name: ObjectPose(
            sim_time=2.05,
            name=p.name,
            x=p.x,
            y=p.y,
            z=p.spec.rest_z,
            roll=0.0,
            pitch=0.0,
            yaw=0.0,
        )
        for p in placements
    }
    obj_metrics = compute_objects_stability_metrics(
        dummy_obj_poses,
        sim_time_reached=2.05,
        timed_out=False,
        fatal_errors=(),
    )
    assert obj_metrics["passed"] is True

    summary_json = save_scenario_summary(tmp_path, "ros2_area2_drive", drive_metrics)
    save_scenario_summary(tmp_path, "objects_stability", obj_metrics)

    step_summary = tmp_path / "github_step_summary.md"
    outputs = generate_report_files(
        input_json=summary_json,
        output_dir=tmp_path,
        step_summary_path=step_summary,
    )

    # Markdown summary checks
    md = outputs["markdown"].read_text(encoding="utf-8")
    assert "Robot Specification Check" in md
    assert "500 x 500 x 300 mm" in md
    assert "10.00 kg" in md
    assert "`ros2_area2_drive`" in md
    assert "+10" in md
    assert "48 / 48" in md
    assert step_summary.read_text(encoding="utf-8").strip() == md.strip()

    # 2D Field SVG checks
    field_svg_text = outputs["field_2d"].read_text(encoding="utf-8")
    assert len(field_svg_text) > 500
    field_root = ET.fromstring(field_svg_text)
    assert field_root.tag.endswith("svg")
    assert "SAKURA AVENUE 2D Field" in field_svg_text
    assert "<polyline" in field_svg_text

    # Telemetry Timeseries SVG checks
    ts_svg_text = outputs["timeseries"].read_text(encoding="utf-8")
    assert len(ts_svg_text) > 500
    ts_root = ET.fromstring(ts_svg_text)
    assert ts_root.tag.endswith("svg")
    assert "Robot Z Height" in ts_svg_text
    assert "Linear Velocity" in ts_svg_text
    assert "Attitude Angles" in ts_svg_text


def test_report_generation_handles_missing_objects_and_missing_json(tmp_path: Path) -> None:
    # Without objects overlay
    svg_no_obj = render_field_2d_svg([], scenario_name="empty", include_objects=False)
    assert ET.fromstring(svg_no_obj).tag.endswith("svg")

    # Empty timeseries fallback
    ts_empty = render_telemetry_timeseries_svg([], scenario_name="empty")
    assert ET.fromstring(ts_empty).tag.endswith("svg")
    assert "No trajectory data" in ts_empty

    # Missing eval_summary.json fallback (must still succeed cleanly)
    outputs = generate_report_files(
        input_json=tmp_path / "does_not_exist.json",
        output_dir=tmp_path / "out",
    )
    assert outputs["markdown"].is_file()
    assert outputs["field_2d"].is_file()
    assert outputs["timeseries"].is_file()
    assert "Robot Specification Check" in outputs["markdown"].read_text(encoding="utf-8")


def test_sim_ci_workflow_exports_summary_and_uploads_artifacts() -> None:
    ci_text = SIM_CI_WORKFLOW.read_text(encoding="utf-8")
    assert "HARUROBO_EVAL_DIR" in ci_text
    assert "sim.eval.generate_report" in ci_text
    assert "GITHUB_STEP_SUMMARY" in ci_text
    assert "actions/upload-artifact@v4" in ci_text
    assert "if: always()" in ci_text
