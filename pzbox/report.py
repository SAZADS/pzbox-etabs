"""Plain-text, CSV, JSON and Markdown records of a plan and of a build."""

from __future__ import annotations

import csv
import json
import time
from collections import Counter
from dataclasses import asdict
from pathlib import Path
from typing import Dict, Optional

from . import __version__
from .builder import BuildResult
from .model import Plan, Snapshot


MAX_SKIPPED_LINES = 40


def plan_text(plan: Plan) -> str:
    s = plan.settings
    lines = [
        f"Placement: {s.placement}   joints: {s.scope}"
        + (f" ({s.scope_group})" if s.scope == "group" else ""),
        f"Boxes planned: {len(plan.joints)}   skipped: {len(plan.skipped)}   "
        f"members to reconnect: {len(plan.changes)}",
    ]
    if plan.joints:
        lines += [
            f"Box section: A = {plan.rigid.get('area', 0):.4g} mm2, I = {plan.rigid.get('i33', 0):.4g} mm4 "
            f"({s.stiffness_factor:g} x the largest member framing in)",
            "",
            f"{'joint':<12}{'story':<10}{'width':>8}{'height':>8}  beams / notes",
        ]
    for jp in plan.joints:
        beams = " ".join(e.frame for e in jp.member_ends if e.role == "beam")
        note = ("  [" + "; ".join(jp.notes) + "]") if jp.notes else ""
        lines.append(f"{jp.joint:<12}{jp.story:<10}{jp.box.width:>8.0f}{jp.box.height:>8.0f}  {beams}{note}")
    if plan.skipped:
        counts = Counter(sk.code for sk in plan.skipped)
        lines += ["", "Skipped: " + ", ".join(f"{code} {n}" for code, n in sorted(counts.items()))]
        lines += [f"  {sk.joint:<12}{sk.code:<20}{sk.message}" for sk in plan.skipped[:MAX_SKIPPED_LINES]]
        if len(plan.skipped) > MAX_SKIPPED_LINES:
            lines.append(f"  ... and {len(plan.skipped) - MAX_SKIPPED_LINES} more "
                         "(a build lists them all in <model>_pzbox_skipped.csv)")
    for text in plan.warnings:
        lines.append("Note: " + text)
    for text in plan.errors:
        lines.append("ERROR: " + text)
    return "\n".join(lines)


def write_reports(plan: Plan, snapshot: Snapshot, result: Optional[BuildResult], folder: Path,
                  stem: str) -> Dict[str, Path]:
    folder.mkdir(parents=True, exist_ok=True)
    paths = {
        "json": folder / f"{stem}_pzbox.json",
        "joints_csv": folder / f"{stem}_pzbox_joints.csv",
        "skipped_csv": folder / f"{stem}_pzbox_skipped.csv",
        "md": folder / f"{stem}_pzbox.md",
    }
    data = {
        "tool": f"PZ Box {__version__}",
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "model": snapshot.model_path,
        "etabs_version": snapshot.etabs_version,
        "units": "N, mm",
        "settings": asdict(plan.settings),
        "box_section": plan.rigid,
        "joints": [jp.to_row() for jp in plan.joints],
        "skipped": [sk.to_row() for sk in plan.skipped],
        "members": {name: {"old_ends": [c.old_i, c.old_j], "new_ends": [c.new_i, c.new_j],
                           "cut_at_i_mm": round(c.cut_start, 3), "cut_at_j_mm": round(c.cut_end, 3)}
                    for name, c in plan.changes.items()},
        "plan_errors": plan.errors,
        "plan_notes": plan.warnings,
    }
    if result is not None:
        data["build"] = {
            "joints": result.joints, "points_added": result.points_added,
            "ring_members": result.ring_members, "members_reconnected": result.members_reconnected,
            "loads_moved_to_joints": result.loads_moved,
            "self_weight_entries_kept": result.self_weight_moved,
            "mass_entries_kept": result.masses_moved,
            "old_joint_points_removed": result.old_points_removed,
            "seconds": round(result.seconds, 2),
            "member_assignment_changes": result.changes_to_members,
            "warnings": result.warnings,
            "checks": [{"check": c, "passed": ok, "detail": d} for c, ok, d in result.checks],
            "load_totals": {"units": "N and N-mm, global axes",
                            "components": ["FX", "FY", "FZ", "MX", "MY", "MZ"],
                            "moments_about": "the mean of the boxed joints' coordinates",
                            **result.load_totals},
            "self_weight_kept_N": result.added_self_weight,
        }
    paths["json"].write_text(json.dumps(data, indent=2), encoding="utf-8")

    with paths["joints_csv"].open("w", newline="", encoding="utf-8") as fh:
        rows = [jp.to_row() for jp in plan.joints]
        if rows:
            writer = csv.DictWriter(fh, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    with paths["skipped_csv"].open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=["joint", "code", "message"])
        writer.writeheader()
        writer.writerows(sk.to_row() for sk in plan.skipped)

    md = [f"# PZ Box report: {Path(snapshot.model_path).name or 'model'}", "",
          f"- Tool: PZ Box {__version__}, {data['time']}",
          f"- ETABS: {snapshot.etabs_version}",
          f"- Model: `{snapshot.model_path}`", "", "## Plan", "", "```", plan_text(plan), "```"]
    if result is not None:
        md += ["", "## Build", "",
               f"- Boxes: {result.joints}; points added: {result.points_added}; "
               f"ring members: {result.ring_members}; members reconnected: {result.members_reconnected}",
               f"- Loads moved from removed lengths to box points: {result.loads_moved}",
               f"- Self-weight / mass entries kept: {result.self_weight_moved} / {result.masses_moved}",
               f"- Old joint points removed: {result.old_points_removed}",
               f"- Time: {result.seconds:.1f} s", "", "### Checks", ""]
        md += [f"- {'PASS' if ok else 'FAIL'}: {c} ({d})" for c, ok, d in result.checks]
        if result.changes_to_members:
            md += ["", "### Member assignments changed", ""]
            md += [f"- {t}" for t in result.changes_to_members]
        if result.warnings:
            md += ["", "### Warnings", ""]
            md += [f"- {t}" for t in result.warnings]
    paths["md"].write_text("\n".join(md) + "\n", encoding="utf-8")
    return paths
