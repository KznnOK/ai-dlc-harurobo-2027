"""JSON and Markdown reporting utilities for the SAKURA AVENUE referee module.

Outputs structured JSON payloads and concise Markdown summaries suitable for
GitHub Actions Job Summaries (`GITHUB_STEP_SUMMARY`) and pytest failure logs.
"""

from __future__ import annotations

import json
from pathlib import Path

from sim.referee.models import RefereeResult


def format_json(result: RefereeResult, *, indent: int = 2) -> str:
    """Serialize a `RefereeResult` to a formatted JSON string."""
    return json.dumps(result.to_dict(), ensure_ascii=False, indent=indent) + "\n"


def format_markdown(
    result: RefereeResult,
    *,
    title: str = "Referee Evaluation Summary",
) -> str:
    """Render a `RefereeResult` as a GitHub-flavored Markdown summary."""
    status_label = "PASS" if result.passed else f"FAIL ({len(result.violations)} violation(s))"
    zones_text = (
        ", ".join(str(z) for z in result.sakura_placed_zones)
        if result.sakura_placed_zones
        else "none"
    )
    dice_text = (
        f"{result.initial_dice_face} -> {result.final_dice_face}"
        if result.initial_dice_face is not None and result.final_dice_face is not None
        else "N/A"
    )

    lines: list[str] = [
        f"## {title}",
        "",
        f"- **Status**: `{status_label}`",
        f"- **Team**: `{result.team}` | **Duration**: `{result.duration_s:.2f} s` ({result.snapshot_count} snapshots)",
        f"- **Total Score**: **{result.total_score} pts**",
        "",
        "### Score Breakdown",
        "",
        "| Item | Status / Count | Points |",
        "| --- | --- | ---: |",
        f"| Area 2 Entry | {'Yes' if result.area2_entered else 'No'} | {result.scores.area2_entry:+d} |",
        f"| Dice Change | {'Yes' if result.dice_changed else 'No'} ({dice_text}) | {result.scores.dice_change:+d} |",
        f"| Sakura Placement | {result.sakura_placed_count} bottle(s) (zones: {zones_text}) | {result.scores.sakura_placement:+d} |",
        f"| Gobuzaki Bonus (5+ zones) | {'Yes' if result.gobuzaki_achieved else 'No'} | {result.scores.gobuzaki_bonus:+d} |",
        f"| Mankai Bonus (Zone 12) | {'Yes' if result.mankai_achieved else 'No'} (declared: {'Yes' if result.mankai_declared else 'No'}) | {result.scores.mankai_bonus:+d} |",
        f"| Own Weed Penalty | {result.own_weeds_ungrounded_count} ungrounded / {result.own_weeds_grounded_count} grounded | {result.scores.weed_penalty:+d} |",
        f"| **Total** | | **{result.total_score:+d}** |",
        "",
        "### Additional Metrics",
        "",
        f"- **Opponent Weeds Knocked Down**: {result.opponent_weeds_knocked_down_count}"
        + (
            f" ({', '.join(result.opponent_weeds_knocked_down_names)})"
            if result.opponent_weeds_knocked_down_names
            else ""
        ),
        f"- **Max Simultaneous Grasped Bottles**: {result.max_simultaneous_grasped}",
        "",
        "### Rule Violations",
        "",
    ]

    if not result.violations:
        lines.append("- None")
    else:
        lines.append("| Time (s) | Code | Entity | Message |")
        lines.append("| ---: | --- | --- | --- |")
        for v in result.violations:
            entity = v.entity or "-"
            lines.append(
                f"| {v.time_s:.2f} | `{v.code.value}` | `{entity}` | {v.message} |"
            )

    lines.append("")
    return "\n".join(lines)


def write_report(
    result: RefereeResult,
    *,
    json_path: Path | None = None,
    markdown_path: Path | None = None,
    step_summary_path: Path | None = None,
    title: str = "Referee Evaluation Summary",
) -> dict[str, Path]:
    """Write JSON and/or Markdown reports to disk and optionally append to Job Summary."""
    written: dict[str, Path] = {}
    if json_path is not None:
        json_path.parent.mkdir(parents=True, exist_ok=True)
        json_path.write_text(format_json(result), encoding="utf-8")
        written["json"] = json_path

    md_text: str | None = None
    if markdown_path is not None:
        md_text = format_markdown(result, title=title)
        markdown_path.parent.mkdir(parents=True, exist_ok=True)
        markdown_path.write_text(md_text, encoding="utf-8")
        written["markdown"] = markdown_path

    if step_summary_path is not None:
        if md_text is None:
            md_text = format_markdown(result, title=title)
        step_summary_path.parent.mkdir(parents=True, exist_ok=True)
        with step_summary_path.open("a", encoding="utf-8") as fh:
            fh.write("\n" + md_text)
        written["step_summary"] = step_summary_path

    return written
