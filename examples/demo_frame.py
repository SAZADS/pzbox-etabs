"""Build a small demo model in ETABS: a planar steel moment frame.

Three storeys (4.0 m, then 3.5 m), three bays of 6.0 m, fixed bases.
Columns W14X132; beams W24X76 on floors 1-2 and W21X57 at the roof.
Gravity: self-weight, 20 kN/m superimposed dead and 10 kN/m live on every beam.
Mass: element self mass plus the superimposed dead load.
Analysis: planar (UX, UZ, RY), 9 eigen modes.
Groups BEAMS (blue) and COLUMNS (grey): with View by Colors of = Groups, beams,
columns and the red PZ boxes are drawn in three colours.

    python examples/demo_frame.py C:\\path\\to\\demo_frame.edb [--attach]

Without --attach a new ETABS window is started.
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pzbox.etabs import Etabs, EtabsError, color_int, ret  # noqa: E402

KN_M_C = 6
STOREYS = [("Story1", 4.0), ("Story2", 3.5), ("Story3", 3.5)]
BAYS = [6.0, 6.0, 6.0]
COLUMN = "W14X132"
BEAMS = {"Story1": "W24X76", "Story2": "W24X76", "Story3": "W21X57"}
SDL, LIVE = 20.0, 10.0   # kN/m
GROUP_COLOURS = {"BEAMS": "#2166AC", "COLUMNS": "#5A5A5A"}


def build_demo(etabs: Etabs, path: str) -> None:
    sap = etabs.sap
    ret(sap.InitializeNewModel(KN_M_C), "InitializeNewModel")
    heights = [h for _, h in STOREYS]
    ret(sap.File.NewGridOnly(len(STOREYS), heights[1], heights[0], len(BAYS) + 1, 2, BAYS[0], 6.0),
        "NewGridOnly")
    _, materials = ret(sap.PropMaterial.GetNameList(0, []), "PropMaterial.GetNameList")
    if "A992Fy50" in materials:
        steel = "A992Fy50"
    else:
        (steel,) = ret(sap.PropMaterial.AddMaterial("", 1, "United States", "ASTM A992", "Grade 50", ""),
                       "AddMaterial")
    library = os.path.join(os.path.dirname(etabs.exe_path()), "Property Libraries", "AISC16.xml")
    for name in sorted({COLUMN, *BEAMS.values()}):
        _, before = ret(sap.PropFrame.GetNameList(0, []), "PropFrame.GetNameList")
        if name in before:
            continue
        ret(sap.PropFrame.ImportProp(name, steel, library, name), f"ImportProp({name})")
        _, after = ret(sap.PropFrame.GetNameList(0, []), "PropFrame.GetNameList")
        added = [x for x in after if x not in before]
        if added and added[0] != name:   # ETABS may add a suffix such as -1
            ret(sap.PropFrame.ChangeName(added[0], name), f"ChangeName({added[0]})")

    xs = [0.0]
    for bay in BAYS:
        xs.append(xs[-1] + bay)
    zs = [0.0]
    for _, h in STOREYS:
        zs.append(zs[-1] + h)

    frames = []
    groups = {"COLUMNS": [], "BEAMS": []}
    for level, (story, _) in enumerate(STOREYS, start=1):
        for x in xs:
            name, = ret(sap.FrameObj.AddByCoord(x, 0.0, zs[level - 1], x, 0.0, zs[level], "", COLUMN, "", "Global"),
                        "AddByCoord(column)")
            frames.append(name)
            groups["COLUMNS"].append(name)
        for a, b in zip(xs[:-1], xs[1:]):
            name, = ret(sap.FrameObj.AddByCoord(a, 0.0, zs[level], b, 0.0, zs[level], "", BEAMS[story], "", "Global"),
                        "AddByCoord(beam)")
            frames.append(name)
            groups["BEAMS"].append(name)

    # Colour groups for the pictures (View by Colors of: Groups).
    for group, members in groups.items():
        etabs.ensure_group(group, color_int(GROUP_COLOURS[group]))
        for name in members:
            etabs.assign_group("frame", name, group)

    # Supports.
    n, names, _, _, z = ret(sap.PointObj.GetAllPoints(0, [], [], [], [], "Global"), "GetAllPoints")
    for k in range(n):
        if abs(z[k]) < 1e-6:
            ret(sap.PointObj.SetRestraint(names[k], [True] * 6, 0), f"SetRestraint({names[k]})")

    # Every frame on its centroid, no end offsets: a plain centre-line model.
    for name in frames:
        etabs.set_insertion_centroid(name)
        ret(sap.FrameObj.SetEndLengthOffset(name, False, 0.0, 0.0, 0.0, 0), f"SetEndLengthOffset({name})")

    # Gravity loads.
    _, patterns = ret(sap.LoadPatterns.GetNameList(0, []), "LoadPatterns.GetNameList")
    ret(sap.LoadPatterns.Add("SDL", 2, 0.0, True), "LoadPatterns.Add(SDL)")
    if "Live" not in [str(x) for x in patterns]:
        ret(sap.LoadPatterns.Add("Live", 3, 0.0, True), "LoadPatterns.Add(Live)")
    for name in frames:
        i, j = etabs.frame_points(name)
        zi = ret(sap.PointObj.GetCoordCartesian(i, 0.0, 0.0, 0.0, "Global"), "coord")[2]
        zj = ret(sap.PointObj.GetCoordCartesian(j, 0.0, 0.0, 0.0, "Global"), "coord")[2]
        if abs(zi - zj) < 1e-6:   # a beam
            for pattern, value in (("SDL", SDL), ("Live", LIVE)):
                ret(sap.FrameObj.SetLoadDistributed(name, pattern, 1, 10, 0.0, 1.0, value, value,
                                                    "Global", True, True, 0),
                    f"SetLoadDistributed({name}, {pattern})")

    # Mass: element self mass + SDL.
    try:
        (source,) = ret(sap.SourceMass.GetDefault(""), "SourceMass.GetDefault")
        ret(sap.SourceMass.SetMassSource(source, True, True, True, True, 1, ["SDL"], [1.0]), "SetMassSource")
    except (EtabsError, AttributeError):   # ETABS 22's API has no SourceMass object
        ret(sap.PropMaterial.SetMassSource_1(True, True, True, 1, ["SDL"], [1.0]), "SetMassSource_1")

    # Planar analysis and nine eigen modes.
    ret(sap.Analyze.SetActiveDOF([True, False, True, False, True, False]), "SetActiveDOF")
    ret(sap.LoadCases.ModalEigen.SetNumberModes("Modal", 9, 1), "SetNumberModes")
    etabs.save_as(path)
    etabs.refresh(keep_zoom=False)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("path")
    parser.add_argument("--attach", action="store_true")
    args = parser.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(args.path)), exist_ok=True)
    etabs = Etabs.attach() if args.attach else Etabs.start()
    build_demo(etabs, os.path.abspath(args.path))
    print(f"Saved {etabs.model_path()} (ETABS process {etabs.pid})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
