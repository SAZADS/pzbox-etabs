"""The two things a user does with the tool: preview the boxes, then build them.

Both the window and the command line go through these two functions, so they
behave the same way.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, Optional, Tuple

from .builder import BuildResult, StepCallback, build
from .etabs import Etabs, EtabsError
from .model import Plan, Settings, Snapshot
from .planner import plan_boxes
from .report import write_reports


def copy_path(model_path: str, suffix: str) -> Path:
    """The file a build on a copy is saved to: <name><suffix>.EDB next to the model."""

    path = Path(model_path)
    return path.with_name(f"{path.stem}{suffix}{path.suffix}")


def preview(etabs: Etabs, settings: Settings) -> Tuple[Snapshot, Plan]:
    """Read the open model and plan the boxes. Changes nothing."""

    with etabs.units():
        snap = etabs.snapshot(tol=settings.tolerance,
                              scope_group=settings.scope_group if settings.scope == "group" else "")
        return snap, plan_boxes(snap, settings)


@dataclass
class BuildOutcome:
    result: BuildResult
    model: Path
    reports: Dict[str, Path]


def build_model(
    etabs: Etabs,
    snap: Snapshot,
    plan: Plan,
    suffix: str = "_PZBOX",
    in_place: bool = False,
    on_step: Optional[StepCallback] = None,
    log: Callable[[str], None] = print,
) -> BuildOutcome:
    """Build ``plan`` on a saved copy of the open model (or on the model itself).

    The copy is written next to the model as <name><suffix>.EDB and stays open
    in ETABS; the original file is not touched. The model is saved once more
    at the end, after the user's units are back, and the reports are written
    next to it.
    """

    if not plan.ok:
        raise EtabsError("Nothing to build: " + "; ".join(plan.errors or ["no joint can take a box"]))
    original = snap.model_path
    if not in_place:
        if not original:
            raise EtabsError("Save the model first: the tool works on a saved copy of it.")
        target = copy_path(original, suffix)
        if target.exists():
            raise EtabsError(f"{target.name} already exists in {target.parent}. "
                             "Remove it or choose another name ending.")
    with etabs.units():
        if not in_place:
            etabs.save_as(str(target))
            snap.model_path = str(target)
            log(f"Working on the copy {target}")
        try:
            result = build(etabs, plan, snap, on_step=on_step, log=log)
        except Exception as exc:  # noqa: BLE001 - tell the user what state the model is in
            if in_place:
                state = ("The open model is only partly changed: close it without saving "
                         "(the file keeps your last save) and try again.")
            else:
                state = (f"The open copy {target.name} is only partly changed: close it without "
                         f"saving, delete that file, open {Path(original).name} and try again.")
            raise EtabsError(f"The build stopped part way: {exc}\n{state}") from exc
    etabs.save()
    path = Path(etabs.model_path())
    reports = write_reports(plan, snap, result, path.parent, path.stem)
    return BuildOutcome(result, path, reports)
