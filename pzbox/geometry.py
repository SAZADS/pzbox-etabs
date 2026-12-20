"""Pure geometry for panel-zone boxes. Nothing in this module talks to ETABS.

Lengths are in millimetres. A box lies in the vertical plane of the beams that
frame into a joint: ``u`` is the horizontal unit vector along those beams, the
global Z axis is up, and "E" is the +u side of the box.

Ring of one box (standard case, eight points and eight members)::

    NW ---- N ---- NE
    |               |
    W       +       E      + = the original joint (centred placement)
    |               |
    SW ---- S ---- SE

Beams connect to the face points (E, W, or extra face points), columns to N
and S. With the top-flush placement the box hangs below the floor level, N
is the original joint, and each beam connects at its own centroid level.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

Vec = Tuple[float, float, float]

CENTRED = "centred"
TOP_FLUSH = "top_flush"
PLACEMENTS = (CENTRED, TOP_FLUSH)

MAX_NAME_LENGTH = 30


class GeometryError(ValueError):
    """Raised when a box cannot be built from the given dimensions."""


# --------------------------------------------------------------------------- #
# Small vector helpers
# --------------------------------------------------------------------------- #
def sub(a: Sequence[float], b: Sequence[float]) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def add(a: Sequence[float], b: Sequence[float]) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def scale(a: Sequence[float], k: float) -> Vec:
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Sequence[float], b: Sequence[float]) -> Vec:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm(a: Sequence[float]) -> float:
    return math.sqrt(dot(a, a))


def distance(a: Sequence[float], b: Sequence[float]) -> float:
    return norm(sub(a, b))


def unit(a: Sequence[float]) -> Vec:
    length = norm(a)
    if length <= 0.0:
        raise GeometryError("Zero-length vector has no direction.")
    return scale(a, 1.0 / length)


def same_point(a: Sequence[float], b: Sequence[float], tol: float = 1.0e-3) -> bool:
    return distance(a, b) <= tol


# --------------------------------------------------------------------------- #
# Member classification by geometry
# --------------------------------------------------------------------------- #
def is_vertical(a: Sequence[float], b: Sequence[float], tol: float) -> bool:
    return abs(a[0] - b[0]) <= tol and abs(a[1] - b[1]) <= tol and abs(a[2] - b[2]) > tol


def is_horizontal(a: Sequence[float], b: Sequence[float], tol: float) -> bool:
    return abs(a[2] - b[2]) <= tol and math.hypot(a[0] - b[0], a[1] - b[1]) > tol


def horizontal_direction(origin: Sequence[float], far: Sequence[float]) -> Vec:
    """Unit horizontal vector from ``origin`` towards ``far``."""

    return unit((far[0] - origin[0], far[1] - origin[1], 0.0))


def canonical_axis(direction: Sequence[float], tol: float = 1.0e-9) -> Vec:
    """The same line, pointed so that its first clear component is positive.

    Every joint on one frame line then gets the same ``u``, so "E" means the
    same side of every box on that line.
    """

    d = unit(direction)
    for component in d:
        if abs(component) > tol:
            return d if component > 0 else scale(d, -1.0)
    return d


def parallel(a: Sequence[float], b: Sequence[float], tol: float = 1.0e-6) -> bool:
    """True when two unit vectors lie on one line (either sense)."""

    return norm(cross(a, b)) <= tol


# --------------------------------------------------------------------------- #
# The box
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class Box:
    """Planned geometry of one panel-zone box."""

    origin: Vec
    u: Vec
    width: float
    height: float
    placement: str
    centre_z: float
    points: Tuple[Tuple[str, Vec], ...]
    ring: Tuple[Tuple[str, str], ...]

    def xyz(self, tag: str) -> Vec:
        for name, value in self.points:
            if name == tag:
                return value
        raise KeyError(tag)

    @property
    def tags(self) -> Tuple[str, ...]:
        return tuple(name for name, _ in self.points)

    @property
    def top_z(self) -> float:
        return self.centre_z + self.height / 2.0

    @property
    def bottom_z(self) -> float:
        return self.centre_z - self.height / 2.0


def box_centre_z(joint_z: float, height: float, placement: str) -> float:
    if placement == CENTRED:
        return float(joint_z)
    if placement == TOP_FLUSH:
        return float(joint_z) - float(height) / 2.0
    raise GeometryError(f"Unknown placement {placement!r}; use one of {PLACEMENTS}.")


def make_box(
    origin: Sequence[float],
    u: Sequence[float],
    width: float,
    height: float,
    placement: str = CENTRED,
    face_levels: Optional[Dict[str, Iterable[float]]] = None,
    tol: float = 1.0e-3,
) -> Box:
    """Plan one box.

    ``face_levels`` maps "E"/"W" to the elevations at which beams connect on
    that face. The mid-height point of each face always exists; a level that
    is neither the mid-height nor a corner adds an extra face point (tags E1,
    E2 ... from the top, W1, W2 ... from the top).
    """

    if not (width > 0.0 and height > 0.0):
        raise GeometryError(f"Box width and height must be positive ({width}, {height}).")
    u = unit((u[0], u[1], 0.0))
    x0, y0, z0 = (float(v) for v in origin)
    zc = box_centre_z(z0, height, placement)
    half_w, half_h = width / 2.0, height / 2.0
    top, bottom = zc + half_h, zc - half_h

    def at(along: float, z: float) -> Vec:
        return (x0 + u[0] * along, y0 + u[1] * along, z)

    base = {
        "NW": at(-half_w, top),
        "N": at(0.0, top),
        "NE": at(half_w, top),
        "E": at(half_w, zc),
        "SE": at(half_w, bottom),
        "S": at(0.0, bottom),
        "SW": at(-half_w, bottom),
        "W": at(-half_w, zc),
    }

    extras: Dict[str, List[Tuple[str, float]]] = {"E": [], "W": []}
    for face in ("E", "W"):
        levels = sorted({round(float(z), 6) for z in (face_levels or {}).get(face, ())}, reverse=True)
        count = 0
        for z in levels:
            if abs(z - zc) <= tol:
                continue
            if not (bottom + tol < z < top - tol):
                raise GeometryError(
                    f"Face level {z:.3f} on face {face} is outside the box "
                    f"({bottom:.3f} to {top:.3f})."
                )
            count += 1
            extras[face].append((f"{face}{count}", z))

    sign = {"E": half_w, "W": -half_w}
    points: Dict[str, Vec] = dict(base)
    for face, items in extras.items():
        for tag, z in items:
            points[tag] = at(sign[face], z)

    # Walk the ring clockwise when seen with +u to the right: top edge west to
    # east, east face top to bottom, bottom edge east to west, west face up.
    east = sorted(["E"] + [t for t, _ in extras["E"]], key=lambda t: -points[t][2])
    west = sorted(["W"] + [t for t, _ in extras["W"]], key=lambda t: points[t][2])
    order = ["NW", "N", "NE"] + east + ["SE", "S", "SW"] + west
    ring = tuple((order[k], order[(k + 1) % len(order)]) for k in range(len(order)))
    return Box(
        origin=(x0, y0, z0),
        u=u,
        width=float(width),
        height=float(height),
        placement=placement,
        centre_z=zc,
        points=tuple((tag, points[tag]) for tag in order),
        ring=ring,
    )


def face_of(direction: Sequence[float], u: Sequence[float]) -> str:
    """"E" when a beam leaves the joint along +u, "W" along -u."""

    return "E" if dot(direction, u) > 0.0 else "W"


def face_tag(box: Box, face: str, z: float, tol: float = 1.0e-3) -> str:
    """The ring point on ``face`` at elevation ``z``."""

    for tag, xyz in box.points:
        if (tag == face or (tag.startswith(face) and tag[1:].isdigit())) and abs(xyz[2] - z) <= tol:
            return tag
    raise GeometryError(f"No point on face {face} at elevation {z:.3f}.")


# --------------------------------------------------------------------------- #
# Names
# --------------------------------------------------------------------------- #
def point_name(joint: str, tag: str, limit: int = MAX_NAME_LENGTH) -> str:
    suffix = f"_PZ_{tag}"
    keep = limit - len(suffix)
    if keep <= 0:
        raise GeometryError(f"Tag {tag!r} is too long for a point name.")
    return f"{str(joint)[:keep]}{suffix}"


def ring_frame_name(joint: str, a: str, b: str, limit: int = MAX_NAME_LENGTH) -> str:
    suffix = f"_PZ_{a}-{b}"
    keep = limit - len(suffix)
    if keep <= 0:
        raise GeometryError(f"Tags {a!r}, {b!r} are too long for a frame name.")
    return f"{str(joint)[:keep]}{suffix}"


# --------------------------------------------------------------------------- #
# Loads on a shortened member
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class LoadSplit:
    """A linear line load cut to the part of the member that remains."""

    kept: Optional[Tuple[float, float, float, float]]  # (d1, d2, v1, v2) on the new member
    lost_start: float  # resultant that fell on the removed start length
    lost_end: float    # resultant that fell on the removed end length


def split_line_load(
    d1: float, d2: float, v1: float, v2: float, keep_from: float, keep_to: float
) -> LoadSplit:
    """Split a load that varies linearly from ``v1`` at ``d1`` to ``v2`` at ``d2``.

    Distances are measured on the old member from its I end. The member now
    runs from ``keep_from`` to ``keep_to`` on that axis. The returned ``kept``
    part is measured from the new I end.
    """

    if d2 < d1:
        d1, d2, v1, v2 = d2, d1, v2, v1
    span = d2 - d1

    def value(x: float) -> float:
        if span <= 0.0:
            return v1
        return v1 + (v2 - v1) * (x - d1) / span

    def resultant(a: float, b: float) -> float:
        a, b = max(a, d1), min(b, d2)
        if b <= a:
            return 0.0
        return 0.5 * (value(a) + value(b)) * (b - a)

    lost_start = resultant(-math.inf, keep_from)
    lost_end = resultant(keep_to, math.inf)
    a, b = max(d1, keep_from), min(d2, keep_to)
    kept = None if b <= a else (a - keep_from, b - keep_from, value(a), value(b))
    return LoadSplit(kept=kept, lost_start=lost_start, lost_end=lost_end)


# --------------------------------------------------------------------------- #
# Places where ETABS would join objects that the model does not join
# --------------------------------------------------------------------------- #
def point_inside_segment(
    p: Sequence[float], a: Sequence[float], b: Sequence[float], tol: float
) -> Optional[float]:
    """Distance from ``a`` when ``p`` lies on segment a-b away from its ends."""

    ab = sub(b, a)
    length = norm(ab)
    if length <= tol:
        return None
    t = dot(sub(p, a), ab) / length
    if t <= tol or t >= length - tol:
        return None
    off = norm(cross(sub(p, a), ab)) / length
    return t if off <= tol else None


def segments_cross(
    a1: Sequence[float], a2: Sequence[float], b1: Sequence[float], b2: Sequence[float], tol: float
) -> bool:
    """True when two segments meet away from all four ends (3D, within ``tol``)."""

    d1, d2, r = sub(a2, a1), sub(b2, b1), sub(a1, b1)
    a, e, f = dot(d1, d1), dot(d2, d2), dot(d2, r)
    if a <= tol * tol or e <= tol * tol:
        return False
    b, c = dot(d1, d2), dot(d1, r)
    denom = a * e - b * b
    if denom <= 1.0e-12 * a * e:
        return False  # parallel: overlaps are found by point_inside_segment
    s = (b * f - c * e) / denom
    t = (a * f - b * c) / denom
    la, lb = math.sqrt(a), math.sqrt(e)
    if not (tol / la < s < 1.0 - tol / la and tol / lb < t < 1.0 - tol / lb):
        return False
    pa = add(a1, scale(d1, s))
    pb = add(b1, scale(d2, t))
    return distance(pa, pb) <= tol
