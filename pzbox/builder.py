"""Apply a plan to the open ETABS model, then read the model back and check it.

Order of work:

1. the box material and section, and the group for new objects;
2. for each joint: box points, ring members, then the beam and column ends
   moved onto the box (``EditFrame.ChangeConnectivity`` keeps each member's
   name and assignments);
3. loads on the shortened members: the part over the remaining length stays
   on the member; the part over the removed length, which lies inside the
   box, goes to the box points on the member's old axis, split by the lever
   rule so that it keeps its total and its moment (the box is stiff, so this
   is the same load); a moment load goes to the point where the member now
   ends. Line loads in projected directions count with the share that ETABS
   applies along the member;
4. self-weight and mass of the removed lengths, to the same points in the
   same way (optional, on by default), so the model weighs what it weighed
   before and its centre of mass stays where it was;
5. centred placement only: the old joint point hands its loads, mass,
   diaphragm and groups to the two box points at its own level, W and E (its
   midpoint), half to each, and is deleted. N and S lie half a beam depth
   above and below, and ETABS counts N in the storey above;
6. ETABS re-reads its beam and column connectivity tables, unchanged, so that
   it also draws the moved members from their new end points (after
   ``ChangeConnectivity`` it analyses them correctly but keeps drawing them to
   the old joint); every frame, joint and group table is compared before and
   after this step;
7. read-back checks, and a search for points or members that ETABS would
   join although the model does not (ETABS meshes a frame at any joint that
   lies on it).

ETABS cannot undo API changes. Run this on a copy of the model.
"""

from __future__ import annotations

import time
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from . import geometry as g
from .etabs import Etabs, EtabsError, color_int
from .model import JointPlan, MemberChange, Plan, Snapshot

StepCallback = Callable[[JointPlan, str], None]

GLOBAL_DIRECTIONS = {
    4: (1.0, 0.0, 0.0), 5: (0.0, 1.0, 0.0), 6: (0.0, 0.0, 1.0),
    7: (1.0, 0.0, 0.0), 8: (0.0, 1.0, 0.0), 9: (0.0, 0.0, 1.0),
    10: (0.0, 0.0, -1.0), 11: (0.0, 0.0, -1.0),
}


@dataclass
class BuildResult:
    joints: int = 0
    points_added: int = 0
    ring_members: int = 0
    members_reconnected: int = 0
    loads_moved: int = 0
    self_weight_moved: int = 0
    masses_moved: int = 0
    old_points_removed: int = 0
    seconds: float = 0.0
    changes_to_members: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    checks: List[Tuple[str, bool, str]] = field(default_factory=list)
    load_totals: Dict[str, Dict[str, List[float]]] = field(default_factory=dict)
    added_self_weight: Dict[str, float] = field(default_factory=dict)  # pattern -> N (downward)
    added_self_weight_at: List[Tuple[str, str, float]] = field(default_factory=list)  # (pattern, point, N)
    redraw: Optional[Tuple[bool, str]] = None   # (nothing else changed, detail)

    @property
    def passed(self) -> bool:
        return all(ok for _, ok, _ in self.checks)


def _direction(load: Dict, frame) -> Optional[g.Vec]:
    direction = int(load["dir"])
    csys = str(load["csys"]).strip().lower()
    if direction in (1, 2, 3):
        return (frame.local1, frame.local2, frame.local3)[direction - 1]
    if csys not in ("global", "local") and direction not in (10, 11):
        return None
    return GLOBAL_DIRECTIONS.get(direction)


def _load_vector(load: Dict, frame, line_load: bool) -> Optional[g.Vec]:
    """Global vector of one unit of ``load`` along the member (None: unknown axes).

    A line load in a projected direction acts along the member with the
    factor from ``geometry.projection_factor`` (ETABS takes projected
    directions for line loads only).
    """

    direction = _direction(load, frame)
    if direction is None:
        return None
    if line_load:
        direction = g.scale(direction, g.projection_factor(int(load["dir"]), g.sub(frame.xj, frame.xi)))
    return direction


def _end_plans(plan: Plan) -> Dict[Tuple[str, str], JointPlan]:
    """(member, "i" or "j") -> the joint whose box that end of the member now meets."""

    return {(end.frame, end.end): jp for jp in plan.joints for end in jp.member_ends}


def _stations(jp: Optional[JointPlan], change: MemberChange, tol: float) -> List[Tuple[float, str]]:
    """Box points of ``jp`` on the member's old axis: (mm from the old I end, point name)."""

    if jp is None:
        return []
    axis = g.sub(change.old_xj, change.old_xi)
    return [(s, jp.names[tag]) for s, tag in g.axis_stations(jp.box.points, change.old_xi, axis, tol)]


def build(
    etabs: Etabs,
    plan: Plan,
    snapshot: Snapshot,
    on_step: Optional[StepCallback] = None,
    log: Callable[[str], None] = print,
    first: Optional[str] = None,
) -> BuildResult:
    """Apply ``plan``. Call inside ``etabs.units(N_MM_C)`` on a copy of the model."""

    if not plan.ok:
        raise EtabsError("The plan has errors or no joints: " + "; ".join(plan.errors or ["no joints"]))
    settings = plan.settings
    result = BuildResult()
    started = time.perf_counter()
    step = on_step or (lambda jp, stage: None)

    etabs.unlock()
    colour = color_int(settings.box_color)
    etabs.ensure_group(settings.group_name, colour)
    etabs.ensure_rigid_section(settings.section_name, settings.material_name, plan.rigid, colour)
    log(f"Box section {settings.section_name}: A = {plan.rigid['area']:.4g} mm2, "
        f"I = {plan.rigid['i33']:.4g} mm4 ({plan.rigid['factor']:g} x the largest member), "
        "no weight, no mass.")

    # Everything that will move is read before the first change.
    ref = _reference_point(plan)
    before_loads = {name: etabs.frame_distributed_loads(name) for name in plan.changes}
    before_point_loads = {name: etabs.frame_point_loads(name) for name in plan.changes}
    totals_before = _load_totals(snapshot, plan.changes, before_loads, before_point_loads, plan, etabs,
                                 joint_forces_only_at_old=True, ref=ref)

    joints = list(plan.joints)
    if first:
        joints.sort(key=lambda jp: jp.joint != first)
    for jp in joints:
        step(jp, "before")
        for tag, xyz in jp.box.points:
            name = jp.names[tag]
            if name == jp.joint:
                continue
            etabs.add_point(xyz, name)
            etabs.assign_group("point", name, settings.group_name)
            result.points_added += 1
        step(jp, "points")
        for frame_name, a, b in jp.ring_frames:
            etabs.add_frame(jp.names[a], jp.names[b], settings.section_name, frame_name)
            etabs.no_releases(frame_name)
            etabs.no_design(frame_name)
            etabs.set_insertion_centroid(frame_name)
            etabs.set_end_offsets(frame_name, 0.0, 0.0, 0.0)
            etabs.assign_group("frame", frame_name, settings.group_name)
            result.ring_members += 1
        step(jp, "ring")
        for stage, roles in (("beams", ("beam",)), ("columns", ("column below", "column above"))):
            for end in jp.member_ends:
                if end.role not in roles:
                    continue
                i, j = etabs.frame_points(end.frame)
                new = jp.names[end.tag]
                i, j = (new, j) if end.end == "i" else (i, new)
                etabs.change_connectivity(end.frame, i, j)
            step(jp, stage)
        result.joints += 1
        log(f"Joint {jp.joint}: box {jp.box.width:.0f} x {jp.box.height:.0f} mm.")
    result.members_reconnected = len(plan.changes)

    _member_settings(etabs, plan, snapshot, result)
    _move_loads(etabs, plan, snapshot, before_loads, before_point_loads, result)
    if settings.keep_loads_and_mass:
        _keep_weight_and_mass(etabs, plan, snapshot, result)
    if settings.placement == g.CENTRED:
        _retire_old_joints(etabs, plan, result)
    _redraw(etabs, plan, result, log)
    for jp in joints:
        step(jp, "done")

    totals_after = _load_totals(snapshot, plan.changes, None, None, plan, etabs,
                                joint_forces_only_at_old=False, ref=ref)
    result.load_totals = {"before": totals_before, "after": totals_after}
    _checks(etabs, plan, snapshot, result, totals_before, totals_after, ref)
    etabs.refresh()
    result.seconds = time.perf_counter() - started
    return result


# --------------------------------------------------------------------------- #
def _member_settings(etabs: Etabs, plan: Plan, snapshot: Snapshot, result: BuildResult) -> None:
    """Members now end at column faces: no end offsets there, centroidal axis."""

    for name, change in plan.changes.items():
        frame = snapshot.frames[name]
        auto, l1, l2, rz = etabs.end_offsets(name)
        moved_i, moved_j = change.new_i != change.old_i, change.new_j != change.old_j
        new_l1 = 0.0 if moved_i else l1
        new_l2 = 0.0 if moved_j else l2
        if auto or abs(new_l1 - l1) > 1e-9 or abs(new_l2 - l2) > 1e-9:
            etabs.set_end_offsets(name, new_l1, new_l2, rz)
            result.changes_to_members.append(
                f"{name}: end offsets {'auto ' if auto else ''}{l1:.0f}/{l2:.0f} mm -> "
                f"{new_l1:.0f}/{new_l2:.0f} mm")
        if etabs.insertion(name) != 10:
            etabs.set_insertion_centroid(name)
            result.changes_to_members.append(f"{name}: insertion point -> centroid ({frame.kind})")


def _move_loads(etabs: Etabs, plan: Plan, snapshot: Snapshot, distributed: Dict[str, List[Dict]],
                point_loads: Dict[str, List[Dict]], result: BuildResult) -> None:
    ends = _end_plans(plan)
    tol = max(float(plan.settings.tolerance), 1.0e-3)
    for name, change in plan.changes.items():
        frame = snapshot.frames[name]
        items = distributed.get(name, [])
        points = point_loads.get(name, [])
        if not items and not points:
            continue
        for pattern in sorted({str(x["pattern"]) for x in items} | {str(x["pattern"]) for x in points}):
            etabs.delete_frame_loads(name, pattern)
        stations = {end: _stations(ends.get((name, end)), change, tol) for end in ("i", "j")}
        new_end = {"i": change.new_i, "j": change.new_j}
        lost: Dict[Tuple[str, str], List[float]] = defaultdict(lambda: [0.0] * 6)

        def place(pattern: str, end: str, load: Dict, amount: float,
                  shares: Optional[Dict[str, float]], line_load: bool) -> None:
            vec = _load_vector(load, frame, line_load)
            if vec is None:
                result.warnings.append(
                    f"{name}, pattern {pattern}: a load in coordinate system {load['csys']} on the "
                    f"removed length was dropped ({amount:.4g}).")
                return
            if int(load["type"]) != 1:      # a moment acts the same anywhere on the stiff box
                shares, first = {new_end[end]: amount}, 3
            else:
                first = 0
                if shares is None:
                    shares = {new_end[end]: amount}
                    result.warnings.append(
                        f"{name}, pattern {pattern}: the load on the removed length at the "
                        f"{end.upper()} end was put at {new_end[end]} (no box points on the member's axis).")
            for point, share in shares.items():
                row = lost[(pattern, point)]
                for k in range(3):
                    row[first + k] += share * vec[k]

        for load in items:
            pattern = str(load["pattern"])
            split = g.split_line_load(float(load["d1"]), float(load["d2"]), float(load["v1"]),
                                      float(load["v2"]), change.keep_from, change.keep_to)
            if split.kept is not None:
                d1, d2, v1, v2 = split.kept
                etabs.add_distributed_load(name, pattern, int(load["type"]),
                                           int(load["dir"]), d1, d2, v1, v2, str(load["csys"]))
            for end, piece in (("i", split.start_piece), ("j", split.end_piece)):
                if piece is None or (piece[2] == 0.0 and piece[3] == 0.0):
                    continue
                place(pattern, end, load, g.piece_resultant(piece),
                      g.line_load_shares(stations[end], piece), line_load=True)
        for load in points:
            pattern = str(load["pattern"])
            d, value = float(load["d"]), float(load["v"])
            if change.keep_from <= d <= change.keep_to:
                etabs.add_frame_point_load(name, pattern, int(load["type"]), int(load["dir"]),
                                           d - change.keep_from, value, str(load["csys"]))
                continue
            if value == 0.0:
                continue
            end = "i" if d < change.keep_from else "j"
            fractions = g.point_load_shares(stations[end], d)
            shares = None if fractions is None else {p: f * value for p, f in fractions.items()}
            place(pattern, end, load, value, shares, line_load=False)
        for (pattern, point), row in sorted(lost.items()):
            if max(abs(v) for v in row) > 0.0:
                etabs.add_point_force(point, pattern, row)
                result.loads_moved += 1


def _keep_weight_and_mass(etabs: Etabs, plan: Plan, snapshot: Snapshot, result: BuildResult) -> None:
    patterns = etabs.self_weight_patterns()
    source = etabs.mass_source()
    ends = _end_plans(plan)
    tol = max(float(plan.settings.tolerance), 1.0e-3)
    for name, change in plan.changes.items():
        frame = snapshot.frames[name]
        section = snapshot.sections.get(frame.section)
        if section is None:
            result.warnings.append(f"{name}: section {frame.section} was not read; its removed "
                                   "self-weight and mass were not kept.")
            continue
        mods = etabs.frame_modifiers(name)
        per_mm_weight = section.area * section.unit_weight * mods[7]
        per_mm_mass = section.area * section.unit_mass * mods[6]
        length = change.old_length
        for end, a, b in (("i", 0.0, change.cut_start), ("j", length - change.cut_end, length)):
            if b - a <= 1e-9:
                continue
            # Lengths of member that each box point carries, by the lever rule.
            shares = g.line_load_shares(_stations(ends.get((name, end)), change, tol), (a, b, 1.0, 1.0))
            if shares is None:
                shares = {change.new_i if end == "i" else change.new_j: b - a}
            for point, carried in sorted(shares.items()):
                if carried <= 1e-9:
                    continue
                for pattern, multiplier in patterns.items():
                    force = per_mm_weight * carried * multiplier
                    if force:
                        etabs.add_point_force(point, pattern, [0.0, 0.0, -force, 0.0, 0.0, 0.0])
                        result.self_weight_moved += 1
                        result.added_self_weight[pattern] = result.added_self_weight.get(pattern, 0.0) + force
                        result.added_self_weight_at.append((pattern, point, force))
                if source.get("elements", True) and per_mm_mass * carried > 0.0:
                    m = per_mm_mass * carried
                    etabs.add_point_mass(point, [m, m, m, 0.0, 0.0, 0.0])
                    result.masses_moved += 1


def _redraw(etabs: Etabs, plan: Plan, result: BuildResult, log: Callable[[str], None]) -> None:
    """Have ETABS redraw the moved members, and prove that nothing else changed.

    The first re-read after the moves also lets ETABS renumber its own labels,
    fill in the design section and drop the old joints the tool deleted; the
    comparison leaves those out and looks at everything else.
    """

    retired = [jp.joint for jp in plan.joints if jp.names.get("N") != jp.joint]
    try:
        before = etabs.watched_tables(drop_points=retired)
        detail = etabs.redraw_frames()
        after = etabs.watched_tables(drop_points=retired)
    except EtabsError as exc:
        result.warnings.append("ETABS did not re-read its connectivity tables, so line views may still "
                               "draw the moved members to the old joint centre (the analysis model is "
                               f"right): {exc}")
        return
    changed = sorted(k for k in set(before) | set(after) if before.get(k) != after.get(k))
    if changed:
        result.redraw = (False, "tables that changed: " + ", ".join(changed))
    else:
        result.redraw = (True, f"{detail}; {len(before)} tables identical before and after")
    log(f"Redraw: {result.redraw[1]}")


def _retire_old_joints(etabs: Etabs, plan: Plan, result: BuildResult) -> None:
    """Centred placement: W and E, at the old joint's level and with it as their
    midpoint, take over its loads and mass (half each: same total, same moment,
    same centre of mass), its diaphragm and its groups.

    The diaphragm goes to both: two points at one level take no stiffness from
    the box, and the beams that meet them stay tied to the floor as before.
    """

    for jp in plan.joints:
        old = jp.joint
        if jp.names["N"] == old:            # top flush: the old joint is the box's N point
            continue
        heirs = (jp.names["W"], jp.names["E"])
        rows = etabs.point_forces(old)
        for row in rows:
            half = [0.5 * v for v in row["values"]]
            for point in heirs:
                etabs.add_point_force(point, row["pattern"], half, row["csys"])
        for pattern in sorted({row["pattern"] for row in rows}):
            etabs.delete_point_forces(old, pattern)
        mass = etabs.point_mass(old)
        if any(abs(v) > 0.0 for v in mass):
            for point in heirs:
                etabs.add_point_mass(point, [0.5 * v for v in mass])
            etabs.add_point_mass(old, [0.0] * 6, replace=True)
            result.masses_moved += 1
        option, name = etabs.diaphragm(old)
        if option == 3 and name:
            for point in heirs:
                etabs.set_diaphragm(point, 3, name)
            etabs.set_diaphragm(old, 1, "")
            jp.notes.append(f"diaphragm {name} moved to {heirs[0]} and {heirs[1]}")
        for group in etabs.point_groups(old):
            if group.lower() != "all":
                for point in heirs:
                    etabs.assign_group("point", point, group)
        if etabs.point_connectivity(old):
            result.warnings.append(f"Old joint {old} still has objects attached; it was kept.")
        elif etabs.delete_point(old):
            result.old_points_removed += 1


# --------------------------------------------------------------------------- #
def _reference_point(plan: Plan) -> g.Vec:
    origins = [jp.box.origin for jp in plan.joints]
    return tuple(sum(o[k] for o in origins) / max(1, len(origins)) for k in range(3))  # type: ignore[return-value]


def _point_positions(plan: Plan) -> Dict[str, g.Vec]:
    positions: Dict[str, g.Vec] = {}
    for jp in plan.joints:
        positions[jp.joint] = jp.box.origin
        for tag, xyz in jp.box.points:
            positions[jp.names[tag]] = xyz
    return positions


def _load_totals(snapshot: Snapshot, changes: Dict[str, MemberChange],
                 distributed: Optional[Dict[str, List[Dict]]],
                 point_loads: Optional[Dict[str, List[Dict]]], plan: Plan, etabs: Etabs,
                 joint_forces_only_at_old: bool, ref: g.Vec) -> Dict[str, List[float]]:
    """Force and moment resultants, by load pattern, of the loads on the members and joints involved.

    Global axes; moments about ``ref``. Member loads count where they act on
    the member's original axis: after the build, a kept load at s from the
    new I end counts at keep_from + s, so a top-flush beam moved down to its
    centroid compares like for like.
    """

    totals: Dict[str, List[float]] = defaultdict(lambda: [0.0] * 6)
    zero = (0.0, 0.0, 0.0)

    def add(pattern: str, at: g.Vec, force: g.Vec, moment: g.Vec) -> None:
        row = totals[pattern]
        lever = g.cross(g.sub(at, ref), force)
        for k in range(3):
            row[k] += force[k]
            row[3 + k] += lever[k] + moment[k]

    for name, change in changes.items():
        frame = snapshot.frames[name]
        axis = g.unit(g.sub(change.old_xj, change.old_xi))
        shift = 0.0 if distributed is not None else change.keep_from
        items = distributed[name] if distributed is not None else etabs.frame_distributed_loads(name)
        points = point_loads[name] if point_loads is not None else etabs.frame_point_loads(name)
        for load in items:
            vec = _load_vector(load, frame, line_load=True)
            if vec is None:
                continue
            piece = (shift + float(load["d1"]), shift + float(load["d2"]), float(load["v1"]), float(load["v2"]))
            amount = g.piece_resultant(piece)
            if int(load["type"]) != 1:
                add(str(load["pattern"]), ref, zero, g.scale(vec, amount))
            else:
                add(str(load["pattern"]), change.old_xi, g.scale(vec, amount),
                    g.scale(g.cross(axis, vec), g.piece_first_moment(piece)))
        for load in points:
            vec = _load_vector(load, frame, line_load=False)
            if vec is None:
                continue
            value = float(load["v"])
            if int(load["type"]) != 1:
                add(str(load["pattern"]), ref, zero, g.scale(vec, value))
            else:
                at = g.add(change.old_xi, g.scale(axis, shift + float(load["d"])))
                add(str(load["pattern"]), at, g.scale(vec, value), zero)
    positions = _point_positions(plan)
    joints = {jp.joint for jp in plan.joints}
    if not joint_forces_only_at_old:
        joints.update(name for jp in plan.joints for name in jp.names.values())
    for point in sorted(joints):
        for row in etabs.point_forces(point):   # a deleted point reads as no forces
            if row["csys"].strip().lower() != "global":
                continue
            v = row["values"]
            add(row["pattern"], positions[point], (v[0], v[1], v[2]), (v[3], v[4], v[5]))
    return {k: [round(v, 6) for v in vec] for k, vec in totals.items()}


def _checks(etabs: Etabs, plan: Plan, snapshot: Snapshot, result: BuildResult,
            before: Dict[str, List[float]], after: Dict[str, List[float]], ref: g.Vec) -> None:
    points = etabs.all_points()
    frames = {row["name"]: row for row in etabs.all_frames()}

    bad = []
    for jp in plan.joints:
        for tag, xyz in jp.box.points:
            name = jp.names[tag]
            if name not in points or not g.same_point(points[name], xyz, 0.01):
                bad.append(name)
    result.checks.append(("box points at the planned coordinates", not bad,
                          "all present" if not bad else "missing or moved: " + ", ".join(bad[:10])))

    bad = []
    for jp in plan.joints:
        for frame_name, a, b in jp.ring_frames:
            row = frames.get(frame_name)
            if row is None or {row["i"], row["j"]} != {jp.names[a], jp.names[b]}:
                bad.append(frame_name)
            elif row["section"] != plan.settings.section_name:
                bad.append(frame_name)
    for name, change in plan.changes.items():
        row = frames.get(name)
        if row is None or (row["i"], row["j"]) != (change.new_i, change.new_j):
            bad.append(name)
    result.checks.append(("ring members and reconnected members join the planned points", not bad,
                          f"{sum(len(jp.ring_frames) for jp in plan.joints)} ring members, "
                          f"{len(plan.changes)} members" if not bad else "wrong: " + ", ".join(bad[:10])))

    if plan.settings.placement == g.CENTRED:
        attached = [jp.joint for jp in plan.joints
                    if jp.joint in points and any(r["i"] == jp.joint or r["j"] == jp.joint for r in frames.values())]
        result.checks.append(("old joint points carry no members", not attached,
                              "none left" if not attached else ", ".join(attached[:10])))

    positions = _point_positions(plan)
    added: Dict[str, List[float]] = defaultdict(lambda: [0.0] * 6)
    for pattern, point, force in result.added_self_weight_at:
        lever = g.cross(g.sub(positions[point], ref), (0.0, 0.0, -force))
        row = added[pattern]
        row[2] -= force
        for k in range(3):
            row[3 + k] += lever[k]
    arm = max([1.0] + [max(jp.box.width, jp.box.height) for jp in plan.joints])
    worst, worst_pattern = 0.0, ""
    for pattern in sorted(set(before) | set(after) | set(added)):
        b = before.get(pattern, [0.0] * 6)
        a = after.get(pattern, [0.0] * 6)
        s = added.get(pattern, [0.0] * 6)
        expected = [b[k] + s[k] for k in range(6)]
        force_scale = max(1.0, max(abs(v) for v in expected[:3]))
        moment_scale = max(force_scale * arm, max(abs(v) for v in expected[3:]))
        diff = max(max(abs(a[k] - expected[k]) for k in range(3)) / force_scale,
                   max(abs(a[k] - expected[k]) for k in range(3, 6)) / moment_scale)
        if diff > worst:
            worst, worst_pattern = diff, pattern
    text = f"largest relative difference {worst:.1e}" + (f" ({worst_pattern})" if worst_pattern else "")
    result.checks.append(("applied loads kept, forces and moments: member loads + joint loads = before"
                          + (" + removed self-weight" if plan.settings.keep_loads_and_mass else ""),
                          worst < 1e-6, text))

    hidden = _hidden_connections(plan, points, frames)
    result.checks.append(("no point lies inside a member and no members cross", not hidden,
                          "none found" if not hidden else "; ".join(hidden[:8])))

    if result.redraw is not None:
        result.checks.append(("moved members redrawn by ETABS; frame, joint and group tables unchanged "
                              "by that step", result.redraw[0], result.redraw[1]))


def _hidden_connections(plan: Plan, points: Dict[str, g.Vec], frames: Dict[str, Dict]) -> List[str]:
    tol = 1.0
    involved_points = set()
    involved_frames = set(plan.changes)
    for jp in plan.joints:
        involved_points.update(jp.names.values())
        involved_frames.update(name for name, _, _ in jp.ring_frames)
    found = []
    for p in sorted(involved_points):
        if p not in points:
            continue
        for name, row in frames.items():
            if p in (row["i"], row["j"]):
                continue
            if g.point_inside_segment(points[p], row["xi"], row["xj"], tol) is not None:
                found.append(f"point {p} lies inside {name}")
    near = list(frames.items())
    for name in sorted(involved_frames):
        row = frames.get(name)
        if row is None:
            continue
        lo = [min(row["xi"][k], row["xj"][k]) - tol for k in range(3)]
        hi = [max(row["xi"][k], row["xj"][k]) + tol for k in range(3)]
        for other, orow in near:
            if other == name or {row["i"], row["j"]} & {orow["i"], orow["j"]}:
                continue
            if any(max(orow["xi"][k], orow["xj"][k]) < lo[k] or min(orow["xi"][k], orow["xj"][k]) > hi[k]
                   for k in range(3)):
                continue
            if g.segments_cross(row["xi"], row["xj"], orow["xi"], orow["xj"], tol):
                pair = tuple(sorted((name, other)))
                text = f"{pair[0]} crosses {pair[1]}"
                if text not in found:
                    found.append(text)
    return found
