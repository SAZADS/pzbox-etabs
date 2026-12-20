"""Decide which joints get a box and plan every change. No ETABS calls here.

A joint gets a box when all of these hold:

* exactly one column ends at it from below, and at most one starts above;
* at least one beam frames in with its major moment (M3) not released;
* all moment-connected beams lie on one line in plan (a planar joint);
* no inclined member (brace) connects to it, and it is not a support;
* the column and beam depths are known (from ETABS or from an override).

Everything that is not boxed is listed with the reason, so nothing is skipped
silently.
"""

from __future__ import annotations

from collections import defaultdict
from typing import Dict, Iterable, List, Optional, Tuple

from . import geometry as g
from .model import (
    BEAM,
    COLUMN,
    INCLINED,
    Frame,
    JointPlan,
    MemberChange,
    MemberEnd,
    Plan,
    Settings,
    SkippedJoint,
    Snapshot,
)

STRONG = 0.999   # |cos| above this: aligned
WEAK = 0.035     # |cos| below this: perpendicular (about 88 degrees)


class _Draft:
    """A joint that passed the local checks, before names are assigned."""

    def __init__(self, joint: str, story: str, origin: g.Vec, u: g.Vec, width: float,
                 height: float, below: Frame, above: Optional[Frame],
                 in_plane: List[Tuple[Frame, str, float]], kept: List[str], notes: List[str],
                 beam_sections: List[str]):
        self.joint = joint
        self.story = story
        self.origin = origin
        self.u = u
        self.width = width
        self.height = height
        self.below = below
        self.above = above
        self.in_plane = in_plane      # (beam, face, beam depth)
        self.kept = kept
        self.notes = notes
        self.beam_sections = beam_sections


def _dims(snap: Snapshot, settings: Settings, section: str) -> Tuple[float, float]:
    if section in settings.depth_overrides:
        depth, width = settings.depth_overrides[section]
        return float(depth), float(width)
    rec = snap.sections.get(section)
    if rec is None:
        return 0.0, 0.0
    return float(rec.depth), float(rec.width)


def _scope_points(snap: Snapshot, settings: Settings) -> Optional[set]:
    if settings.scope == "all":
        return None
    if settings.scope == "selected":
        return {name for name, p in snap.points.items() if p.selected}
    if settings.scope == "group":
        return set(snap.groups.get(settings.scope_group, ()))
    raise ValueError(f"Unknown scope {settings.scope!r}.")


def plan_boxes(snap: Snapshot, settings: Settings) -> Plan:
    tol = float(settings.tolerance)
    placement = settings.placement
    if placement not in g.PLACEMENTS:
        raise ValueError(f"Unknown placement {placement!r}.")

    frames_at: Dict[str, List[Frame]] = defaultdict(list)
    for frame in snap.frames.values():
        frames_at[frame.i].append(frame)
        frames_at[frame.j].append(frame)

    def has_kind(point: str, kind: str) -> bool:
        # Box members are vertical and horizontal too; they never make a joint.
        return any(f.kind == kind and f.section != settings.section_name
                   for f in frames_at.get(point, ()))

    joints = sorted(
        (p for p in frames_at if has_kind(p, COLUMN) and has_kind(p, BEAM) and p in snap.points),
        key=lambda p: (snap.points[p].xyz[2], snap.points[p].xyz[1], snap.points[p].xyz[0], p),
    )
    scope = _scope_points(snap, settings)
    skipped: List[SkippedJoint] = []
    if scope is not None:
        for name in sorted(scope - set(joints)):
            skipped.append(SkippedJoint(name, "NOT_A_JOINT", "not a beam-column joint"))
        joints = [p for p in joints if p in scope]

    drafts: Dict[str, _Draft] = {}
    for joint in joints:
        result = _draft_joint(snap, settings, joint, frames_at[joint], tol)
        if isinstance(result, SkippedJoint):
            skipped.append(result)
        else:
            drafts[joint] = result

    # Top-flush moves each beam down to its centroid level. A beam whose far
    # end is not boxed would then slope, so such joints are taken out (and the
    # check repeats, since removing one joint can strand its neighbour).
    if placement == g.TOP_FLUSH:
        changed = True
        while changed:
            changed = False
            for joint in list(drafts):
                draft = drafts[joint]
                stranded = [
                    beam.name for beam, _, _ in draft.in_plane
                    if beam.other_end(joint) not in drafts
                ]
                if stranded:
                    del drafts[joint]
                    skipped.append(SkippedJoint(
                        joint, "FAR_END_NOT_BOXED",
                        "top-flush placement needs both ends of every beam boxed; "
                        f"the far end of {', '.join(stranded)} is not",
                    ))
                    changed = True

    plans: List[JointPlan] = []
    errors: List[str] = []
    for joint in joints:
        draft = drafts.get(joint)
        if draft is None:
            continue
        plans.append(_finish(draft, placement, tol))

    existing_points = set(snap.points)
    existing_frames = set(snap.frames)
    for jp in plans:
        for tag, name in jp.names.items():
            if name != jp.joint and name in existing_points:
                errors.append(
                    f"Point {name} already exists. Has this model been boxed before?"
                )
        for name, _, _ in jp.ring_frames:
            if name in existing_frames:
                errors.append(f"Frame {name} already exists. Has this model been boxed before?")

    boxed = sum(1 for f in snap.frames.values() if f.section == settings.section_name)
    if not plans and boxed:
        errors.append(f"No joint left to box: the model already has {boxed} box members "
                      f"(section {settings.section_name}). Use the model without boxes.")

    changes = _member_changes(snap, plans, tol, errors)
    rigid = _rigid_properties(snap, plans, settings)
    warnings = []
    if placement == g.CENTRED and plans:
        warnings.append(
            "Centred placement: each original joint point is removed after its "
            "loads, masses, diaphragm and groups move to the two box points at its "
            "level (W and E), half each."
        )
    return Plan(
        settings=settings,
        joints=plans,
        skipped=sorted(skipped, key=lambda s: (s.code, s.joint)),
        changes=changes,
        rigid=rigid,
        errors=sorted(set(errors)),
        warnings=warnings,
    )


def _draft_joint(snap: Snapshot, settings: Settings, joint: str, frames: List[Frame],
                 tol: float):
    info = snap.points[joint]
    origin = info.xyz

    def skip(code: str, message: str) -> SkippedJoint:
        return SkippedJoint(joint, code, message)

    if any(f.section == settings.section_name for f in frames):
        return skip("ALREADY_BOXED", "the joint already has box members")
    if info.restrained or info.spring:
        return skip("SUPPORT", "the joint is restrained or has a spring")

    columns = [f for f in frames if f.kind == COLUMN]
    beams = [f for f in frames if f.kind == BEAM]
    inclined = [f for f in frames if f.kind == INCLINED]
    if inclined:
        return skip("INCLINED_MEMBER", "an inclined member (brace) frames into the joint: "
                    + ", ".join(f.name for f in inclined))
    below = [c for c in columns if c.end_xyz(c.other_end(joint))[2] < origin[2] - tol]
    above = [c for c in columns if c.end_xyz(c.other_end(joint))[2] > origin[2] + tol]
    if not below:
        return skip("NO_COLUMN_BELOW", "no column ends at the joint from below")
    if len(below) > 1:
        return skip("TWO_COLUMNS_BELOW", "more than one column below: "
                    + ", ".join(c.name for c in below))
    if len(above) > 1:
        return skip("TWO_COLUMNS_ABOVE", "more than one column above: "
                    + ", ".join(c.name for c in above))

    directions = {b.name: g.horizontal_direction(origin, b.end_xyz(b.other_end(joint))) for b in beams}
    moment = [b for b in beams if not b.m3_released_at(joint)]
    if not moment:
        return skip("NO_MOMENT_BEAM", "every beam at the joint has its moment released")
    u = g.canonical_axis(directions[moment[0].name])
    if any(not g.parallel(directions[b.name], u) for b in moment):
        return skip("TWO_DIRECTIONS", "moment-connected beams frame in from two directions "
                    "(a 3D joint); this version boxes planar joints only")
    in_plane_beams = [b for b in beams if g.parallel(directions[b.name], u)]
    out_of_plane = [b for b in beams if b not in in_plane_beams]
    extra_objects = info.areas + info.links + info.others
    if settings.placement == g.CENTRED and out_of_plane:
        return skip("OUT_OF_PLANE", "pinned beam(s) from another direction ("
                    + ", ".join(b.name for b in out_of_plane)
                    + "); use the top-flush placement, which keeps them on the joint")
    if settings.placement == g.CENTRED and extra_objects:
        return skip("AREA_OR_LINK", "an area, link or other object is connected; "
                    "use the top-flush placement, which keeps it on the joint")

    notes: List[str] = []
    width = 0.0
    column_list = [below[0]] + ([above[0]] if above else [])
    widths = []
    for column in column_list:
        depth, flange = _dims(snap, settings, column.section)
        local2 = (column.local2[0], column.local2[1], 0.0)
        if g.norm(local2) <= 1.0e-9:
            return skip("COLUMN_ROTATED", f"column {column.name} has no horizontal local 2 axis")
        c = abs(g.dot(g.unit(local2), u))
        if c >= STRONG:
            widths.append(depth)
        elif c <= WEAK:
            widths.append(flange)
            if column is below[0]:
                notes.append("weak-axis joint")
        else:
            return skip("COLUMN_ROTATED", f"column {column.name} is rotated "
                        "neither along nor across the frame line")
    width = max(widths)
    if len(widths) == 2 and abs(widths[0] - widths[1]) > tol:
        notes.append(f"columns differ in depth ({widths[0]:.0f}, {widths[1]:.0f} mm); "
                     "the larger is used")

    in_plane: List[Tuple[Frame, str, float]] = []
    beam_sections: List[str] = []
    for beam in in_plane_beams:
        if abs(beam.local2[2]) < STRONG:
            return skip("BEAM_ROTATED", f"beam {beam.name} is rotated about its own axis")
        depth, _ = _dims(snap, settings, beam.section)
        if depth <= 0.0:
            return skip("NO_DEPTH", f"no depth for section {beam.section} of beam {beam.name}; "
                        "add a depth override")
        in_plane.append((beam, g.face_of(directions[beam.name], u), depth))
        beam_sections.append(beam.section)
    if width <= 0.0:
        return skip("NO_DEPTH", f"no depth for column section {below[0].section}; "
                    "add a depth override")
    height = max(depth for _, _, depth in in_plane)
    depths = {round(d, 3) for _, _, d in in_plane}
    if len(depths) > 1:
        notes.append("beams of different depth; the box takes the deepest")
    pinned = [b.name for b in in_plane_beams if b.m3_released_at(joint)]
    if pinned:
        notes.append("pinned beam(s) on a face: " + ", ".join(pinned))
    kept = [b.name for b in out_of_plane]
    if extra_objects:
        kept.append(f"{extra_objects} area/link/other object(s)")
    return _Draft(joint, info.story, origin, u, width, height, below[0],
                  above[0] if above else None, in_plane, kept, notes, beam_sections)


def _finish(draft: _Draft, placement: str, tol: float) -> JointPlan:
    z0 = draft.origin[2]
    face_levels: Dict[str, List[float]] = {"E": [], "W": []}
    if placement == g.TOP_FLUSH:
        for _, face, depth in draft.in_plane:
            face_levels[face].append(z0 - depth / 2.0)
    box = g.make_box(draft.origin, draft.u, draft.width, draft.height, placement,
                     face_levels=face_levels)
    names: Dict[str, str] = {}
    for tag, xyz in box.points:
        if g.same_point(xyz, draft.origin, 1.0e-6):
            names[tag] = draft.joint      # top-flush: N is the joint itself
        else:
            names[tag] = g.point_name(draft.joint, tag)
    ring = [(g.ring_frame_name(draft.joint, a, b), a, b) for a, b in box.ring]

    ends: List[MemberEnd] = []
    for beam, face, depth in draft.in_plane:
        level = z0 if placement == g.CENTRED else z0 - depth / 2.0
        ends.append(MemberEnd(beam.name, beam.end_of(draft.joint), g.face_tag(box, face, level), "beam"))
    ends.append(MemberEnd(draft.below.name, draft.below.end_of(draft.joint), "S", "column below"))
    if draft.above is not None and names["N"] != draft.joint:
        ends.append(MemberEnd(draft.above.name, draft.above.end_of(draft.joint), "N", "column above"))
    kept = list(draft.kept)
    if draft.above is not None and names["N"] == draft.joint:
        kept.insert(0, f"column {draft.above.name}")
    return JointPlan(
        joint=draft.joint,
        story=draft.story,
        box=box,
        names=names,
        ring_frames=ring,
        member_ends=ends,
        column_below=draft.below.name,
        column_above=draft.above.name if draft.above else None,
        column_section=draft.below.section,
        beam_sections=draft.beam_sections,
        kept_on_joint=kept if placement == g.TOP_FLUSH else [],
        notes=draft.notes,
    )


def _member_changes(snap: Snapshot, plans: List[JointPlan], tol: float,
                    errors: List[str]) -> Dict[str, MemberChange]:
    moves: Dict[str, Dict[str, Tuple[str, g.Vec]]] = defaultdict(dict)
    for jp in plans:
        for end in jp.member_ends:
            moves[end.frame][end.end] = (jp.names[end.tag], jp.box.xyz(end.tag))
    changes: Dict[str, MemberChange] = {}
    for name in sorted(moves):
        frame = snap.frames[name]
        new_i, new_xi = moves[name].get("i", (frame.i, frame.xi))
        new_j, new_xj = moves[name].get("j", (frame.j, frame.xj))
        axis = g.unit(g.sub(frame.xj, frame.xi))
        keep_from = g.dot(g.sub(new_xi, frame.xi), axis)
        keep_to = g.dot(g.sub(new_xj, frame.xi), axis)
        if keep_to - keep_from <= tol:
            errors.append(f"{frame.kind.capitalize()} {name} would have no clear length left "
                          f"({keep_to - keep_from:.1f} mm).")
        changes[name] = MemberChange(
            frame=name, old_i=frame.i, old_j=frame.j, new_i=new_i, new_j=new_j,
            old_xi=frame.xi, old_xj=frame.xj, new_xi=new_xi, new_xj=new_xj,
            keep_from=keep_from, keep_to=keep_to,
        )
    return changes


def _rigid_properties(snap: Snapshot, plans: List[JointPlan], settings: Settings) -> Dict[str, float]:
    """One stiff section for every box: a multiple of the largest member framing in."""

    names = set()
    for jp in plans:
        names.add(jp.column_below)
        if jp.column_above:
            names.add(jp.column_above)
        names.update(end.frame for end in jp.member_ends)
    sections = [snap.sections[snap.frames[n].section] for n in names
                if snap.frames[n].section in snap.sections]
    k = float(settings.stiffness_factor)
    area = max((s.area for s in sections), default=0.0)
    inertia = max((max(s.i33, s.i22) for s in sections), default=0.0)
    e = max((s.e for s in sections), default=0.0)
    return {
        "factor": k,
        "area": k * area,
        "as2": k * area,
        "as3": k * area,
        "i33": k * inertia,
        "i22": k * inertia,
        "torsion": k * inertia,
        "e": e or 199947.98,
        "largest_member_area": area,
        "largest_member_inertia": inertia,
    }
