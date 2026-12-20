"""Plain data records shared by the planner, the ETABS layer and the reports."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional, Tuple

from .geometry import CENTRED, Box, Vec

COLUMN = "column"
BEAM = "beam"
INCLINED = "inclined"


@dataclass
class Section:
    name: str
    shape: str              # "I", "Box", "Pipe", "Rectangular", ... or "Other"
    depth: float            # t3, mm: measured along the local 2 axis
    width: float            # t2, mm: measured along the local 3 axis
    tw: float = 0.0
    tf: float = 0.0
    area: float = 0.0
    as2: float = 0.0
    as3: float = 0.0
    torsion: float = 0.0
    i22: float = 0.0
    i33: float = 0.0
    material: str = ""
    e: float = 0.0          # N/mm2
    g: float = 0.0          # N/mm2
    unit_weight: float = 0.0  # N/mm3
    unit_mass: float = 0.0    # N s2/mm4 (tonne/mm3)


@dataclass
class Frame:
    name: str
    section: str
    story: str
    i: str
    j: str
    xi: Vec
    xj: Vec
    kind: str                       # COLUMN, BEAM or INCLINED (from geometry)
    release_i: Tuple[bool, ...] = (False,) * 6
    release_j: Tuple[bool, ...] = (False,) * 6
    local1: Vec = (0.0, 0.0, 0.0)
    local2: Vec = (0.0, 0.0, 0.0)
    local3: Vec = (0.0, 0.0, 0.0)
    cardinal: int = 10

    def other_end(self, point: str) -> str:
        return self.j if point == self.i else self.i

    def end_xyz(self, point: str) -> Vec:
        return self.xi if point == self.i else self.xj

    def end_of(self, point: str) -> str:
        return "i" if point == self.i else "j"

    def m3_released_at(self, point: str) -> bool:
        releases = self.release_i if point == self.i else self.release_j
        return bool(releases[5])


@dataclass
class PointInfo:
    name: str
    xyz: Vec
    story: str = ""
    restrained: bool = False
    spring: bool = False
    areas: int = 0
    links: int = 0
    others: int = 0
    selected: bool = False


@dataclass
class Snapshot:
    """What the planner needs to know about a model (lengths in mm)."""

    points: Dict[str, PointInfo]
    frames: Dict[str, Frame]
    sections: Dict[str, Section]
    model_path: str = ""
    etabs_version: str = ""
    groups: Dict[str, List[str]] = field(default_factory=dict)  # group -> point names


@dataclass
class Settings:
    placement: str = CENTRED
    scope: str = "all"              # "all", "selected" or "group"
    scope_group: str = ""
    stiffness_factor: float = 100.0
    keep_loads_and_mass: bool = True
    group_name: str = "PZBOX"
    section_name: str = "PZBOX_RIGID"
    material_name: str = "PZBOX_RIGID"
    tolerance: float = 1.0          # mm, for "same level" and "on a line" checks
    box_color: str = "#B2182B"      # display colour of the box section and the group
    depth_overrides: Dict[str, Tuple[float, float]] = field(default_factory=dict)


@dataclass
class MemberEnd:
    frame: str
    end: str            # "i" or "j"
    tag: str            # box point the end moves to
    role: str           # "beam", "column below", "column above"


@dataclass
class JointPlan:
    joint: str
    story: str
    box: Box
    names: Dict[str, str]           # box tag -> ETABS point name
    ring_frames: List[Tuple[str, str, str]]  # (frame name, tag a, tag b)
    member_ends: List[MemberEnd]
    column_below: str
    column_above: Optional[str]
    column_section: str
    beam_sections: List[str]
    kept_on_joint: List[str] = field(default_factory=list)  # objects left on N (top-flush)
    notes: List[str] = field(default_factory=list)

    @property
    def joint_is_n(self) -> bool:
        return self.names.get("N") == self.joint

    def to_row(self) -> Dict[str, object]:
        return {
            "joint": self.joint,
            "story": self.story,
            "x_mm": round(self.box.origin[0], 3),
            "y_mm": round(self.box.origin[1], 3),
            "z_mm": round(self.box.origin[2], 3),
            "width_mm": round(self.box.width, 3),
            "height_mm": round(self.box.height, 3),
            "placement": self.box.placement,
            "column_section": self.column_section,
            "beam_sections": " ".join(sorted(set(self.beam_sections))),
            "beams": " ".join(e.frame for e in self.member_ends if e.role == "beam"),
            "columns": " ".join(e.frame for e in self.member_ends if e.role != "beam"),
            "ring_points": len(self.box.points),
            "notes": "; ".join(self.notes),
        }


@dataclass
class SkippedJoint:
    joint: str
    code: str
    message: str

    def to_row(self) -> Dict[str, str]:
        return asdict(self)


@dataclass
class MemberChange:
    """How one beam or column changes: its new end points and the cut lengths."""

    frame: str
    old_i: str
    old_j: str
    new_i: str
    new_j: str
    old_xi: Vec
    old_xj: Vec
    new_xi: Vec
    new_xj: Vec
    keep_from: float    # mm along the old axis where the member now starts
    keep_to: float      # mm along the old axis where it now ends

    @property
    def old_length(self) -> float:
        from .geometry import distance

        return distance(self.old_xi, self.old_xj)

    @property
    def cut_start(self) -> float:
        return max(0.0, self.keep_from)

    @property
    def cut_end(self) -> float:
        return max(0.0, self.old_length - self.keep_to)


@dataclass
class Plan:
    settings: Settings
    joints: List[JointPlan]
    skipped: List[SkippedJoint]
    changes: Dict[str, MemberChange]
    rigid: Dict[str, float]          # properties of the box section
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors and bool(self.joints)
