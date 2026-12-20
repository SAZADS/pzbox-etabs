"""Everything that talks to ETABS through its COM API.

All lengths and forces handled here are in N and mm: ``Etabs.units`` switches
the model to N-mm while the tool works and switches it back afterwards.
"""

from __future__ import annotations

import os
import sys
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional, Sequence, Tuple

from . import geometry as g
from .model import BEAM, COLUMN, INCLINED, Frame, PointInfo, Section, Snapshot

PROGID = "CSI.ETABS.API.ETABSObject"
N_MM_C = 9            # eUnits_N_mm_C
NO_DESIGN = 7         # frame design procedure "No Design"
MAT_NO_DESIGN = 3     # eMatType_NoDesign
OBJ_POINT, OBJ_FRAME, OBJ_CABLE, OBJ_TENDON, OBJ_AREA, OBJ_SOLID, OBJ_LINK = 1, 2, 3, 4, 5, 6, 7

SHAPES = {1: "I", 2: "Channel", 3: "Tee", 4: "Angle", 5: "DoubleAngle", 6: "Box",
          7: "Pipe", 8: "Rectangular", 9: "Circle", 10: "General", 11: "DoubleChannel",
          12: "Auto", 13: "SectionDesigner"}

# Tables ETABS re-reads, unchanged, so that it redraws the members the tool
# moved (see Etabs.redraw_frames).
REDRAW_TABLES = ("Beam Object Connectivity", "Column Object Connectivity")
# Tables compared before and after that step: it must change nothing.
WATCHED_TABLES = ("Frame Assignments", "Frame Loads", "Joint Assignments", "Joint Loads",
                  "Group Assignments", "Point Object Connectivity", "Beam Object Connectivity",
                  "Column Object Connectivity", "Brace Object Connectivity")
# Fields ETABS derives itself and renumbers when it rebuilds its data (labels by
# plan position, the design section before any design): not compared.
DERIVED_FIELDS = ("Label", "BeamBay", "ColumnBay", "BraceBay", "PointBay", "DesignSect")
BOX_DRAW_SIZE = 1.0        # mm: drawn size of the box section, so extruded views add no false depth
BOX_MODULUS_DEPTH = 50.0   # mm: depth behind the box section's S and Z (not used by the analysis)


def color_int(colour: str) -> int:
    """'#RRGGBB' to the integer colour ETABS uses (R + 256 G + 65536 B); '' gives -1 (default)."""

    text = (colour or "").strip().lstrip("#")
    if not text:
        return -1
    if len(text) != 6:
        raise ValueError(f"Colour {colour!r} is not of the form #RRGGBB.")
    red, green, blue = int(text[0:2], 16), int(text[2:4], 16), int(text[4:6], 16)
    return red + 256 * green + 65536 * blue


class EtabsError(RuntimeError):
    """An ETABS call failed or ETABS is not in the state the tool needs."""


def ret(result: Any, label: str) -> List[Any]:
    """Return the output values of a comtypes call and check its return code."""

    if isinstance(result, (list, tuple)):
        values, code = list(result[:-1]), result[-1]
    else:
        values, code = [], result
    if code != 0:
        raise EtabsError(f"{label} failed (ETABS returned {code}).")
    return values


# --------------------------------------------------------------------------- #
# Finding ETABS and binding comtypes to the right type library
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class RunningEtabs:
    pid: int
    exe: Path


def running_etabs() -> List[RunningEtabs]:
    """Every running ETABS.exe with its full path (Windows process snapshot)."""

    if sys.platform != "win32":
        return []
    import ctypes
    from ctypes import wintypes

    class PROCESSENTRY32W(ctypes.Structure):
        _fields_ = [
            ("dwSize", wintypes.DWORD), ("cntUsage", wintypes.DWORD),
            ("th32ProcessID", wintypes.DWORD), ("th32DefaultHeapID", ctypes.c_void_p),
            ("th32ModuleID", wintypes.DWORD), ("cntThreads", wintypes.DWORD),
            ("th32ParentProcessID", wintypes.DWORD), ("pcPriClassBase", ctypes.c_long),
            ("dwFlags", wintypes.DWORD), ("szExeFile", wintypes.WCHAR * 260),
        ]

    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel32.CreateToolhelp32Snapshot.restype = wintypes.HANDLE
    kernel32.OpenProcess.restype = wintypes.HANDLE
    snapshot = kernel32.CreateToolhelp32Snapshot(0x2, 0)
    if not snapshot or snapshot == ctypes.c_void_p(-1).value:
        return []
    found: List[RunningEtabs] = []
    try:
        entry = PROCESSENTRY32W()
        entry.dwSize = ctypes.sizeof(PROCESSENTRY32W)
        more = kernel32.Process32FirstW(snapshot, ctypes.byref(entry))
        while more:
            if entry.szExeFile.lower() == "etabs.exe":
                handle = kernel32.OpenProcess(0x1000, False, entry.th32ProcessID)
                if handle:
                    try:
                        buffer = ctypes.create_unicode_buffer(32768)
                        size = wintypes.DWORD(32768)
                        if kernel32.QueryFullProcessImageNameW(handle, 0, buffer, ctypes.byref(size)):
                            found.append(RunningEtabs(int(entry.th32ProcessID), Path(buffer.value)))
                    finally:
                        kernel32.CloseHandle(handle)
            more = kernel32.Process32NextW(snapshot, ctypes.byref(entry))
    finally:
        kernel32.CloseHandle(snapshot)
    return found


def _typelib_for(install_dir: Path) -> Path:
    for candidate in (install_dir / "NativeAPI" / "x64" / "CSiAPIv1.tlb",
                      install_dir / "CSiAPIv1.tlb", install_dir / "ETABSv1.tlb"):
        if candidate.is_file():
            return candidate
    raise EtabsError(f"No ETABS API type library (CSiAPIv1.tlb) was found in {install_dir}.")


def bind_comtypes(install_dir: Path) -> None:
    """Make the cached comtypes wrapper come from this ETABS installation.

    Every ETABS release ships its API type library under the same GUID, so
    comtypes keeps one cached wrapper for all of them. A wrapper made from a
    different release can call the wrong methods, so it is rebuilt when the
    running release is not the one that made it.
    """

    import comtypes.client
    from comtypes.tools.codegenerator import name_friendly_module, name_wrapper_module
    from comtypes.typeinfo import LoadTypeLibEx

    tlb = _typelib_for(install_dir)
    lib = LoadTypeLibEx(str(tlb))
    wrapper = name_wrapper_module(lib)
    friendly = name_friendly_module(lib)
    gen_dir = comtypes.client.gen_dir
    stale = False
    if gen_dir:
        cached = Path(gen_dir) / f"{wrapper.rsplit('.', 1)[-1]}.py"
        if cached.is_file():
            text = cached.read_text(encoding="utf-8", errors="replace")[:4000]
            same_source = str(tlb).lower().replace("\\\\", "\\") in text.lower().replace("\\\\", "\\")
            newer_tlb = tlb.stat().st_mtime > cached.stat().st_mtime
            stale = (not same_source) or newer_tlb
        if stale:
            for module in (wrapper, friendly):
                if not module:
                    continue
                stem = module.rsplit(".", 1)[-1]
                for path in [Path(gen_dir) / f"{stem}.py",
                             *(Path(gen_dir) / "__pycache__").glob(f"{stem}.*.pyc")]:
                    try:
                        path.unlink()
                    except FileNotFoundError:
                        pass
                sys.modules.pop(module, None)
    comtypes.client.GetModule(str(tlb))


def _api_module():
    import importlib

    for name in ("comtypes.gen.CSiAPIv1", "comtypes.gen.ETABSv1"):
        try:
            return importlib.import_module(name)
        except ImportError:
            continue
    raise EtabsError("The ETABS API wrapper could not be loaded.")


def _helper():
    import comtypes.client as cc

    helper = cc.CreateObject("ETABSv1.Helper")
    last: Optional[Exception] = None
    for name in ("comtypes.gen.CSiAPIv1", "comtypes.gen.ETABSv1"):
        try:
            import importlib

            module = importlib.import_module(name)
            return helper.QueryInterface(module.cHelper)
        except Exception as exc:  # noqa: BLE001 - try the next wrapper
            last = exc
    raise EtabsError(f"The ETABS API helper is not available: {last}")


# --------------------------------------------------------------------------- #
# The connection
# --------------------------------------------------------------------------- #
class Etabs:
    """A connected ETABS instance and the calls the tool makes on its model."""

    def __init__(self, oapi: Any, sap: Any, pid: Optional[int] = None):
        self.oapi = oapi
        self.sap = sap
        self.pid = pid

    # ----- connecting ----------------------------------------------------- #
    @classmethod
    def attach(cls, pid: Optional[int] = None) -> "Etabs":
        """Attach to a running ETABS (the one with ``pid`` if given)."""

        procs = running_etabs()
        if not procs:
            raise EtabsError("ETABS is not running. Open ETABS and the model first.")
        if pid is not None:
            procs = [p for p in procs if p.pid == int(pid)]
            if not procs:
                raise EtabsError(f"No ETABS process has id {pid}.")
        installs = {str(p.exe.parent).lower() for p in procs}
        if len(installs) > 1:
            raise EtabsError("Two different ETABS versions are running. Close one of them, "
                             "or start the tool from the ETABS Tools menu.")
        bind_comtypes(procs[0].exe.parent)
        import comtypes.client as cc

        oapi = None
        if pid is None and len(procs) == 1:
            try:
                oapi = cc.GetActiveObject(PROGID)
            except Exception:  # noqa: BLE001 - fall back to the helper
                oapi = None
        if oapi is None:
            helper = _helper()
            errors = []
            for proc in procs:
                try:
                    candidate = helper.GetObjectProcess(PROGID, proc.pid)
                    candidate.SapModel.GetModelFilename(True)
                    oapi, pid = candidate, proc.pid
                    break
                except Exception as exc:  # noqa: BLE001 - try the next process
                    errors.append(f"{proc.pid}: {exc}")
            if oapi is None:
                raise EtabsError("Could not attach to ETABS (" + "; ".join(errors) + ").")
        return cls(oapi, oapi.SapModel, pid if pid is not None else procs[0].pid)

    @classmethod
    def start(cls, exe: Optional[str] = None, visible: bool = True) -> "Etabs":
        """Start a new ETABS instance (used by the examples)."""

        if exe is None:
            root = Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "Computers and Structures"
            found = sorted(root.glob("ETABS */ETABS.exe"))
            if not found:
                raise EtabsError("ETABS.exe was not found; pass its path.")
            exe = str(found[-1])
        bind_comtypes(Path(exe).parent)
        helper = _helper()
        oapi = helper.CreateObject(str(exe))
        ret(oapi.ApplicationStart(N_MM_C, bool(visible), ""), "ApplicationStart")
        return cls(oapi, oapi.SapModel)

    # ----- model state ---------------------------------------------------- #
    def exe_path(self) -> str:
        for proc in running_etabs():
            if self.pid is None or proc.pid == self.pid:
                return str(proc.exe)
        raise EtabsError("The ETABS process was not found.")

    def version(self) -> str:
        values = ret(self.sap.GetVersion("", 0.0), "GetVersion")
        return str(values[0])

    def model_path(self) -> str:
        """Path of the model's .EDB file ('' for a model never saved).

        ETABS may report the text file it writes next to the model (.$et);
        the .EDB with the same name is returned instead.
        """
        reported = str(self.sap.GetModelFilename(True) or "")
        if not reported:
            return ""
        path = Path(reported)
        if path.suffix.lower() != ".edb":
            for candidate in (path.with_suffix(".EDB"), path.with_suffix(".edb")):
                if candidate.exists():
                    return str(candidate)
        return str(path)

    def is_locked(self) -> bool:
        return bool(self.sap.GetModelIsLocked())

    def unlock(self) -> None:
        if self.is_locked():
            ret(self.sap.SetModelIsLocked(False), "SetModelIsLocked(False)")

    def save_as(self, path: str) -> None:
        ret(self.sap.File.Save(str(path)), f"File.Save({path})")
        now = os.path.normcase(os.path.splitext(os.path.abspath(self.model_path()))[0])
        if now != os.path.normcase(os.path.splitext(os.path.abspath(str(path)))[0]):
            raise EtabsError(f"ETABS did not switch to the saved copy {path} (it reports {now}).")

    def save(self) -> None:
        ret(self.sap.File.Save(), "File.Save")

    def refresh(self, keep_zoom: bool = True) -> None:
        """Redraw every view; with keep_zoom=False ETABS returns to its default zoom."""
        try:
            self.sap.View.RefreshView(0, bool(keep_zoom))
        except Exception:  # noqa: BLE001 - only the picture
            pass

    # ----- database tables ------------------------------------------------ #
    def table_keys(self) -> List[str]:
        """The tables ETABS offers for this model (only those that hold data)."""
        out = self.sap.DatabaseTables.GetAvailableTables(0, [], [], [])
        return [str(k) for k in out[1]]

    def read_table(self, key: str) -> Tuple[List[str], List[Tuple[str, ...]]]:
        """A table as ETABS shows it, for every object: field names and rows."""
        out = self.sap.DatabaseTables.GetTableForDisplayArray(key, [], "", 0, [], 0, [])
        # (FieldKeyList, TableVersion, FieldsKeysIncluded, NumberRecords, TableData, ret)
        if out[-1] != 0:
            raise EtabsError(f"Reading table {key!r} failed (ETABS returned {out[-1]}).")
        fields, rows, data = [str(f) for f in out[2]], int(out[3]), list(out[4])
        width = len(fields)
        return fields, [tuple(str(v) for v in data[i * width:(i + 1) * width]) for i in range(rows)]

    def watched_tables(self, drop_points: Sequence[str] = ()) -> Dict[str, Tuple[List[str], List[Tuple[str, ...]]]]:
        """Every frame, joint and group table, for a before/after check.

        Fields ETABS derives itself (labels, the design section) are left out,
        and so are the rows of ``drop_points``: old joints the tool has deleted,
        which ETABS may list until it next rebuilds its data. Rows are sorted.
        """
        gone = set(drop_points)
        tables = {}
        for key in self.table_keys():
            if not key.startswith(WATCHED_TABLES):
                continue
            try:
                fields, rows = self.read_table(key)
            except EtabsError:
                continue
            keep = [i for i, f in enumerate(fields) if f not in DERIVED_FIELDS]
            name = fields.index("UniqueName") if "UniqueName" in fields else None
            point_table = key.startswith(("Point Object", "Joint "))
            kept = [tuple(row[i] for i in keep) for row in rows
                    if not (point_table and name is not None and row[name] in gone)]
            tables[key] = ([fields[i] for i in keep], sorted(kept))
        return tables

    def redraw_frames(self) -> str:
        """Make ETABS redraw beams and columns from their present end points.

        After ``EditFrame.ChangeConnectivity`` ETABS 22 analyses a member between
        its new end points but keeps drawing it to the old ones in line views,
        so lines seem to cross each box. Re-reading the beam and column
        connectivity tables, unchanged, through the interactive database (what
        Edit > Edit Model Data Tables does) makes ETABS rebuild the drawing.
        Every row goes back exactly as read: a missing row would delete a member.
        """
        db = self.sap.DatabaseTables
        staged = 0
        try:
            for key in REDRAW_TABLES:
                out = db.GetTableForEditingArray(key, "", 0, [], 0, [])
                # (TableVersion, FieldsKeysIncluded, NumberRecords, TableData, ret)
                if out[-1] != 0:
                    raise EtabsError(f"Reading table {key!r} for editing failed (ETABS returned {out[-1]}).")
                version, fields, rows, data = int(out[0]), list(out[1]), int(out[2]), list(out[3])
                if rows == 0:
                    continue
                code = db.SetTableForEditingArray(key, version, fields, rows, data)
                code = code[-1] if isinstance(code, (list, tuple)) else code
                if code != 0:
                    raise EtabsError(f"Handing table {key!r} back failed (ETABS returned {code}).")
                staged += rows
            if not staged:
                return "nothing to redraw"
            out = db.ApplyEditedTables(True, 0, 0, 0, 0, "")
            # (NumFatalErrors, NumErrorMsgs, NumWarnMsgs, NumInfoMsgs, ImportLog, ret)
            fatal, errors, warnings = int(out[0]), int(out[1]), int(out[2])
            if out[-1] != 0 or fatal or errors:
                raise EtabsError(f"ETABS reported {fatal} fatal errors and {errors} errors while "
                                 "re-reading the connectivity tables:\n" + str(out[4])[-1500:])
        except Exception:
            try:
                db.CancelTableEditing()
            except Exception:  # noqa: BLE001 - nothing more to do
                pass
            raise
        return f"{staged} beams and columns re-read" + (f", {warnings} warnings" if warnings else "")

    @contextmanager
    def units(self, code: int = N_MM_C) -> Iterator[int]:
        original = int(self.sap.GetPresentUnits())
        if original != code:
            ret(self.sap.SetPresentUnits(int(code)), "SetPresentUnits")
        try:
            yield original
        finally:
            if int(self.sap.GetPresentUnits()) != original:
                self.sap.SetPresentUnits(original)

    # ----- reading the model ---------------------------------------------- #
    def all_points(self) -> Dict[str, g.Vec]:
        n, names, xs, ys, zs = ret(self.sap.PointObj.GetAllPoints(0, [], [], [], [], "Global"),
                                   "PointObj.GetAllPoints")
        return {str(names[k]): (float(xs[k]), float(ys[k]), float(zs[k])) for k in range(n)}

    def all_frames(self) -> List[Dict[str, Any]]:
        out = ret(self.sap.FrameObj.GetAllFrames(0, *([[]] * 19), "Global"), "FrameObj.GetAllFrames")
        n, names, props, stories, p1, p2, x1, y1, z1, x2, y2, z2, angle = out[:13]
        cardinal = out[19]
        rows = []
        for k in range(n):
            rows.append({
                "name": str(names[k]), "section": str(props[k]), "story": str(stories[k]),
                "i": str(p1[k]), "j": str(p2[k]),
                "xi": (float(x1[k]), float(y1[k]), float(z1[k])),
                "xj": (float(x2[k]), float(y2[k]), float(z2[k])),
                "angle": float(angle[k]), "cardinal": int(cardinal[k]),
            })
        return rows

    def local_axes(self, frame: str) -> Tuple[g.Vec, g.Vec, g.Vec]:
        """Local axes 1, 2, 3 of a frame as global unit vectors."""

        (values,) = ret(self.sap.FrameObj.GetTransformationMatrix(frame, [], True),
                        f"GetTransformationMatrix({frame})")
        c = [float(v) for v in values]
        # global = T * local, T stored by rows: local axis k is column k of T.
        return ((c[0], c[3], c[6]), (c[1], c[4], c[7]), (c[2], c[5], c[8]))

    def releases(self, frame: str) -> Tuple[Tuple[bool, ...], Tuple[bool, ...], Tuple[float, ...], Tuple[float, ...]]:
        ii, jj, si, sj = ret(self.sap.FrameObj.GetReleases(frame, [], [], [], []), f"GetReleases({frame})")
        return tuple(bool(v) for v in ii), tuple(bool(v) for v in jj), tuple(float(v) for v in si), tuple(float(v) for v in sj)

    def point_connectivity(self, point: str) -> List[Tuple[int, str]]:
        n, types, names, _ = ret(self.sap.PointObj.GetConnectivity(point, 0, [], [], []),
                                 f"GetConnectivity({point})")
        return [(int(types[k]), str(names[k])) for k in range(n)]

    def restrained(self, point: str) -> bool:
        (values,) = ret(self.sap.PointObj.GetRestraint(point, []), f"GetRestraint({point})")
        return any(bool(v) for v in values)

    def has_spring(self, point: str) -> bool:
        try:
            (values,) = ret(self.sap.PointObj.GetSpring(point, []), f"GetSpring({point})")
        except EtabsError:
            return False
        return any(abs(float(v)) > 0.0 for v in values)

    def selected_points(self) -> List[str]:
        n, types, names = ret(self.sap.SelectObj.GetSelected(0, [], []), "SelectObj.GetSelected")
        return [str(names[k]) for k in range(n) if int(types[k]) == OBJ_POINT]

    def group_names(self) -> List[str]:
        n, names = ret(self.sap.GroupDef.GetNameList(0, []), "GroupDef.GetNameList")
        return [str(v) for v in names[:n]]

    def group_points(self, group: str) -> List[str]:
        n, types, names = ret(self.sap.GroupDef.GetAssignments(group, 0, [], []),
                              f"GroupDef.GetAssignments({group})")
        return [str(names[k]) for k in range(n) if int(types[k]) == OBJ_POINT]

    def section(self, name: str) -> Section:
        prop = self.sap.PropFrame
        (kind,) = ret(prop.GetTypeOAPI(name, 0), f"GetTypeOAPI({name})")
        shape = SHAPES.get(int(kind), "Other")
        depth = width = tw = tf = 0.0

        def first_ok(*calls):
            for label, fn in calls:
                try:
                    return ret(fn(), label)
                except Exception:  # noqa: BLE001 - older/newer API spelling
                    continue
            return None

        if shape == "I":
            v = first_ok(("GetISection_1", lambda: prop.GetISection_1(name, "", "", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, "", "")),
                         ("GetISection", lambda: prop.GetISection(name, "", "", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, "", "")))
            if v:
                depth, width, tf, tw = (float(x) for x in v[2:6])
        elif shape == "Box":
            v = first_ok(("GetTube_1", lambda: prop.GetTube_1(name, "", "", 0.0, 0.0, 0.0, 0.0, 0.0, 0, "", "")),
                         ("GetTube", lambda: prop.GetTube(name, "", "", 0.0, 0.0, 0.0, 0.0, 0, "", "")))
            if v:
                depth, width, tf, tw = (float(x) for x in v[2:6])
        elif shape == "Channel":
            v = first_ok(("GetChannel", lambda: prop.GetChannel(name, "", "", 0.0, 0.0, 0.0, 0.0, 0, "", "")))
            if v:
                depth, width, tf, tw = (float(x) for x in v[2:6])
        elif shape == "Pipe":
            v = first_ok(("GetPipe", lambda: prop.GetPipe(name, "", "", 0.0, 0.0, 0, "", "")))
            if v:
                depth = width = float(v[2])
                tw = float(v[3])
        elif shape == "Rectangular":
            v = first_ok(("GetRectangle", lambda: prop.GetRectangle(name, "", "", 0.0, 0.0, 0, "", "")))
            if v:
                depth, width = float(v[2]), float(v[3])
        elif shape == "Circle":
            v = first_ok(("GetCircle", lambda: prop.GetCircle(name, "", "", 0.0, 0, "", "")))
            if v:
                depth = width = float(v[2])
        elif shape == "General":
            v = first_ok(("GetGeneral", lambda: prop.GetGeneral(name, "", "", *([0.0] * 14), 0, "", "")))
            if v:
                depth, width = float(v[2]), float(v[3])
        area, as2, as3, torsion, i22, i33 = (float(x) for x in ret(
            prop.GetSectProps(name, *([0.0] * 12)), f"GetSectProps({name})")[:6])
        (material,) = ret(prop.GetMaterial(name, ""), f"GetMaterial({name})")
        e = gmod = w = m = 0.0
        if material:
            try:
                e, _, _, gmod = (float(x) for x in ret(
                    self.sap.PropMaterial.GetMPIsotropic(material, 0.0, 0.0, 0.0, 0.0),
                    f"GetMPIsotropic({material})")[:4])
            except EtabsError:
                pass
            w, m = (float(x) for x in ret(self.sap.PropMaterial.GetWeightAndMass(material, 0.0, 0.0),
                                          f"GetWeightAndMass({material})")[:2])
        return Section(name=name, shape=shape, depth=depth, width=width, tw=tw, tf=tf,
                       area=area, as2=as2, as3=as3, torsion=torsion, i22=i22, i33=i33,
                       material=str(material), e=e, g=gmod, unit_weight=w, unit_mass=m)

    def snapshot(self, tol: float = 1.0, scope_group: str = "") -> Snapshot:
        """Read what the planner needs. Call inside ``units(N_MM_C)``."""

        coords = self.all_points()
        rows = self.all_frames()
        frames: Dict[str, Frame] = {}
        for row in rows:
            xi, xj = row["xi"], row["xj"]
            if g.is_vertical(xi, xj, tol):
                kind = COLUMN
            elif g.is_horizontal(xi, xj, tol):
                kind = BEAM
            else:
                kind = INCLINED
            frames[row["name"]] = Frame(
                name=row["name"], section=row["section"], story=row["story"],
                i=row["i"], j=row["j"], xi=xi, xj=xj, kind=kind, cardinal=row["cardinal"],
            )
        ends: Dict[str, set] = {}
        for f in frames.values():
            ends.setdefault(f.i, set()).add(f.kind)
            ends.setdefault(f.j, set()).add(f.kind)
        joints = {p for p, kinds in ends.items() if COLUMN in kinds and BEAM in kinds}
        involved = {f.name for f in frames.values() if f.i in joints or f.j in joints}
        for name in involved:
            frame = frames[name]
            ii, jj, _, _ = self.releases(name)
            frame.release_i, frame.release_j = ii, jj
            frame.local1, frame.local2, frame.local3 = self.local_axes(name)
        story_of: Dict[str, str] = {}
        for f in frames.values():
            if f.kind == COLUMN:
                top = f.i if f.xi[2] > f.xj[2] else f.j
                story_of[top] = f.story
        try:
            selected = set(self.selected_points())
        except EtabsError:
            selected = set()
        points: Dict[str, PointInfo] = {}
        for name, xyz in coords.items():
            info = PointInfo(name=name, xyz=xyz, story=story_of.get(name, ""),
                             selected=name in selected)
            if name in joints:
                info.restrained = self.restrained(name)
                info.spring = self.has_spring(name)
                for kind, _ in self.point_connectivity(name):
                    if kind == OBJ_AREA:
                        info.areas += 1
                    elif kind == OBJ_LINK:
                        info.links += 1
                    elif kind in (OBJ_CABLE, OBJ_TENDON, OBJ_SOLID):
                        info.others += 1
            points[name] = info
        sections: Dict[str, Section] = {}
        for name in sorted({frames[n].section for n in involved}):
            try:
                sections[name] = self.section(name)
            except EtabsError:
                continue
        groups: Dict[str, List[str]] = {}
        if scope_group:
            groups[scope_group] = self.group_points(scope_group)
        return Snapshot(points=points, frames=frames, sections=sections,
                        model_path=self.model_path(), etabs_version=self.version(), groups=groups)

    # ----- loads, masses and other assignments ---------------------------- #
    def frame_distributed_loads(self, frame: str) -> List[Dict[str, Any]]:
        try:
            out = ret(self.sap.FrameObj.GetLoadDistributed(frame, 0, *([[]] * 11), 0),
                      f"GetLoadDistributed({frame})")
        except EtabsError:
            return []
        n = out[0]
        keys = ("frame", "pattern", "type", "csys", "dir", "rd1", "rd2", "d1", "d2", "v1", "v2")
        return [{key: out[1 + k][row] for k, key in enumerate(keys)} for row in range(n)]

    def frame_point_loads(self, frame: str) -> List[Dict[str, Any]]:
        try:
            out = ret(self.sap.FrameObj.GetLoadPoint(frame, 0, *([[]] * 8), 0),
                      f"GetLoadPoint({frame})")
        except EtabsError:
            return []
        n = out[0]
        keys = ("frame", "pattern", "type", "csys", "dir", "rd", "d", "v")
        return [{key: out[1 + k][row] for k, key in enumerate(keys)} for row in range(n)]

    def delete_frame_loads(self, frame: str, pattern: str) -> None:
        self.sap.FrameObj.DeleteLoadDistributed(frame, pattern, 0)
        self.sap.FrameObj.DeleteLoadPoint(frame, pattern, 0)

    def add_distributed_load(self, frame: str, pattern: str, kind: int, direction: int,
                             d1: float, d2: float, v1: float, v2: float, csys: str) -> None:
        ret(self.sap.FrameObj.SetLoadDistributed(frame, pattern, int(kind), int(direction),
                                                 float(d1), float(d2), float(v1), float(v2),
                                                 str(csys), False, False, 0),
            f"SetLoadDistributed({frame}, {pattern})")

    def add_frame_point_load(self, frame: str, pattern: str, kind: int, direction: int,
                             d: float, v: float, csys: str) -> None:
        ret(self.sap.FrameObj.SetLoadPoint(frame, pattern, int(kind), int(direction), float(d),
                                           float(v), str(csys), False, False, 0),
            f"SetLoadPoint({frame}, {pattern})")

    def point_forces(self, point: str) -> List[Dict[str, Any]]:
        try:
            out = ret(self.sap.PointObj.GetLoadForce(point, 0, *([[]] * 10), 0),
                      f"GetLoadForce({point})")
        except EtabsError:
            return []
        n = out[0]
        rows = []
        for k in range(n):
            rows.append({"pattern": str(out[2][k]), "csys": str(out[4][k]),
                         "values": [float(out[5 + c][k]) for c in range(6)]})
        return rows

    def add_point_force(self, point: str, pattern: str, values: Sequence[float],
                        csys: str = "Global") -> None:
        ret(self.sap.PointObj.SetLoadForce(point, pattern, [float(v) for v in values], False, csys, 0),
            f"SetLoadForce({point}, {pattern})")

    def delete_point_forces(self, point: str, pattern: str) -> None:
        self.sap.PointObj.DeleteLoadForce(point, pattern, 0)

    def point_mass(self, point: str) -> List[float]:
        try:
            (values,) = ret(self.sap.PointObj.GetMass(point, []), f"GetMass({point})")
        except EtabsError:
            return [0.0] * 6
        return [float(v) for v in values]

    def add_point_mass(self, point: str, values: Sequence[float], replace: bool = False) -> None:
        ret(self.sap.PointObj.SetMass(point, [float(v) for v in values], 0, False, bool(replace)),
            f"SetMass({point})")

    def diaphragm(self, point: str) -> Tuple[int, str]:
        try:
            option, name = ret(self.sap.PointObj.GetDiaphragm(point, 0, ""), f"GetDiaphragm({point})")
        except EtabsError:
            return 1, ""
        return int(option), str(name)

    def set_diaphragm(self, point: str, option: int, name: str) -> None:
        ret(self.sap.PointObj.SetDiaphragm(point, int(option), str(name)), f"SetDiaphragm({point})")

    def point_groups(self, point: str) -> List[str]:
        try:
            n, groups = ret(self.sap.PointObj.GetGroupAssign(point, 0, []), f"GetGroupAssign({point})")
        except EtabsError:
            return []
        return [str(v) for v in groups[:n]]

    def self_weight_patterns(self) -> Dict[str, float]:
        n, names = ret(self.sap.LoadPatterns.GetNameList(0, []), "LoadPatterns.GetNameList")
        out = {}
        for name in names[:n]:
            (m,) = ret(self.sap.LoadPatterns.GetSelfWTMultiplier(name, 0.0), f"GetSelfWTMultiplier({name})")
            if float(m) != 0.0:
                out[str(name)] = float(m)
        return out

    def mass_source(self) -> Dict[str, Any]:
        try:
            (name,) = ret(self.sap.SourceMass.GetDefault(""), "SourceMass.GetDefault")
            elements, masses, loads, _, n, pats, factors = ret(
                self.sap.SourceMass.GetMassSource(name, False, False, False, False, 0, [], []),
                f"GetMassSource({name})")
            return {"name": str(name), "elements": bool(elements), "masses": bool(masses),
                    "loads": bool(loads), "patterns": {str(pats[k]): float(factors[k]) for k in range(n)}}
        except Exception:  # noqa: BLE001 - models with a single, unnamed mass source
            pass
        try:
            elements, masses, loads, n, pats, factors = ret(
                self.sap.PropMaterial.GetMassSource_1(False, False, False, 0, [], []), "GetMassSource_1")
            return {"name": "", "elements": bool(elements), "masses": bool(masses), "loads": bool(loads),
                    "patterns": {str(pats[k]): float(factors[k]) for k in range(n)}}
        except Exception:  # noqa: BLE001
            return {"name": "", "elements": True, "masses": True, "loads": False, "patterns": {}}

    def frame_modifiers(self, frame: str) -> List[float]:
        (values,) = ret(self.sap.FrameObj.GetModifiers(frame, []), f"GetModifiers({frame})")
        values = [float(v) for v in values]
        return values + [1.0] * (8 - len(values))

    def end_offsets(self, frame: str) -> Tuple[bool, float, float, float]:
        auto, l1, l2, rz = ret(self.sap.FrameObj.GetEndLengthOffset(frame, False, 0.0, 0.0, 0.0),
                               f"GetEndLengthOffset({frame})")
        return bool(auto), float(l1), float(l2), float(rz)

    def set_end_offsets(self, frame: str, l1: float, l2: float, rz: float) -> None:
        ret(self.sap.FrameObj.SetEndLengthOffset(frame, False, float(l1), float(l2), float(rz), 0),
            f"SetEndLengthOffset({frame})")

    def insertion(self, frame: str) -> int:
        for call in (lambda: self.sap.FrameObj.GetInsertionPoint_1(frame, 0, False, False, False, [], [], ""),
                     lambda: self.sap.FrameObj.GetInsertionPoint(frame, 0, False, False, [], [], "")):
            try:
                return int(ret(call(), f"GetInsertionPoint({frame})")[0])
            except Exception:  # noqa: BLE001 - other API spelling
                continue
        return 10

    def set_insertion_centroid(self, frame: str) -> None:
        zero = [0.0, 0.0, 0.0]
        for call in (lambda: self.sap.FrameObj.SetInsertionPoint_1(frame, 10, False, False, False, zero, zero, "Local", 0),
                     lambda: self.sap.FrameObj.SetInsertionPoint(frame, 10, False, False, zero, zero, "Local", 0)):
            try:
                ret(call(), f"SetInsertionPoint({frame})")
                return
            except Exception:  # noqa: BLE001 - other API spelling
                continue
        raise EtabsError(f"Could not set the insertion point of {frame}.")

    # ----- writing the model ---------------------------------------------- #
    def ensure_group(self, name: str, color: int = -1) -> None:
        """Define the group (or set its colour); its assignments are kept."""
        ret(self.sap.GroupDef.SetGroup(name, int(color)), f"GroupDef.SetGroup({name})")

    def ensure_rigid_section(self, section: str, material: str, rigid: Dict[str, float],
                             color: int = -1) -> None:
        """The box section: rigid in the analysis, drawn 1 mm thick, in its own colour."""
        mats = ret(self.sap.PropMaterial.GetNameList(0, []), "PropMaterial.GetNameList")[1]
        if material not in [str(m) for m in mats]:
            ret(self.sap.PropMaterial.SetMaterial(material, MAT_NO_DESIGN), f"SetMaterial({material})")
        ret(self.sap.PropMaterial.SetMPIsotropic(material, float(rigid["e"]), 0.3, 1.17e-5),
            f"SetMPIsotropic({material})")
        ret(self.sap.PropMaterial.SetWeightAndMass(material, 1, 0.0), f"SetWeightAndMass({material}, weight)")
        ret(self.sap.PropMaterial.SetWeightAndMass(material, 2, 0.0), f"SetWeightAndMass({material}, mass)")
        a, inertia = float(rigid["area"]), float(rigid["i33"])
        s = inertia / (BOX_MODULUS_DEPTH / 2.0)
        r = (inertia / a) ** 0.5 if a > 0 else 0.0
        ret(self.sap.PropFrame.SetGeneral(section, material, BOX_DRAW_SIZE, BOX_DRAW_SIZE, a,
                                          float(rigid["as2"]), float(rigid["as3"]), float(rigid["torsion"]),
                                          float(rigid["i22"]), inertia, s, s, 1.5 * s, 1.5 * s, r, r,
                                          int(color), "Panel-zone box member (PZ Box)", ""),
            f"PropFrame.SetGeneral({section})")

    def add_point(self, xyz: Sequence[float], name: str) -> str:
        created, = ret(self.sap.PointObj.AddCartesian(float(xyz[0]), float(xyz[1]), float(xyz[2]),
                                                      "", name, "Global", True, 0),
                       f"AddCartesian({name})")
        created = str(created)
        if created != name:
            raise EtabsError(f"ETABS named the new point {created!r}, not {name!r}.")
        x, y, z = ret(self.sap.PointObj.GetCoordCartesian(name, 0.0, 0.0, 0.0, "Global"),
                      f"GetCoordCartesian({name})")
        if not g.same_point((x, y, z), xyz, 0.01):
            raise EtabsError(f"Point {name} reads back at {(x, y, z)}, not {tuple(xyz)}.")
        return created

    def add_frame(self, p1: str, p2: str, section: str, name: str) -> Tuple[str, str]:
        """Add a frame between two points; returns its (I, J) points.

        ETABS turns vertical members so that they run upwards, so the order may
        come back reversed; a ring member has no releases, so that is harmless.
        """
        created, = ret(self.sap.FrameObj.AddByPoint(p1, p2, "", section, name), f"AddByPoint({name})")
        created = str(created)
        if created != name:
            raise EtabsError(f"ETABS named the new frame {created!r}, not {name!r}.")
        ends = self.frame_points(name)
        if set(ends) != {p1, p2}:
            raise EtabsError(f"Frame {name} connects {ends[0]}-{ends[1]}, not {p1}-{p2}.")
        return ends

    def check_frame_points(self, frame: str, p1: str, p2: str) -> None:
        a, b = ret(self.sap.FrameObj.GetPoints(frame, "", ""), f"GetPoints({frame})")
        if (str(a), str(b)) != (p1, p2):
            raise EtabsError(f"Frame {frame} connects {a}-{b}, not {p1}-{p2}.")

    def frame_points(self, frame: str) -> Tuple[str, str]:
        a, b = ret(self.sap.FrameObj.GetPoints(frame, "", ""), f"GetPoints({frame})")
        return str(a), str(b)

    def change_connectivity(self, frame: str, p1: str, p2: str) -> None:
        ret(self.sap.EditFrame.ChangeConnectivity(frame, p1, p2), f"ChangeConnectivity({frame})")
        self.check_frame_points(frame, p1, p2)

    def no_releases(self, frame: str) -> None:
        ret(self.sap.FrameObj.SetReleases(frame, [False] * 6, [False] * 6, [0.0] * 6, [0.0] * 6, 0),
            f"SetReleases({frame})")

    def no_design(self, frame: str) -> None:
        ret(self.sap.FrameObj.SetDesignProcedure(frame, NO_DESIGN, 0), f"SetDesignProcedure({frame})")

    def assign_group(self, kind: str, name: str, group: str) -> None:
        obj = self.sap.PointObj if kind == "point" else self.sap.FrameObj
        ret(obj.SetGroupAssign(name, group, False, 0), f"SetGroupAssign({name}, {group})")

    def delete_point(self, point: str) -> bool:
        """Delete a point that nothing connects to any more."""

        try:
            self.sap.PointObj.SetSpecialPoint(point, True, 0)
            code = self.sap.PointObj.DeleteSpecialPoint(point, 0)
        except Exception:  # noqa: BLE001 - leave it in place
            return False
        return code == 0
