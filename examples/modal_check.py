"""Check a boxed model: ETABS before and after, and ETABS against OpenSees.

For a planar frame (in the global X-Z plane) this script

1. runs the ETABS analysis of the original model, of a copy with rigid end
   offsets of the same size as the boxes (the lengths the tool removed from
   each member, rigid-zone factor 1, self-weight over the full length, so that
   all three models have the same mass) and of the boxed model;
2. reads periods, mode shapes, assembled joint masses and gravity base
   reactions;
3. builds an OpenSeesPy model of the boxed ETABS model, node for node: the
   same points, members, section properties (shear deformation included) and
   the joint masses ETABS assembled; then compares periods and mode shapes
   (modal assurance criterion, MAC).

    python examples/modal_check.py ORIGINAL.EDB BOXED.EDB [--out FOLDER] [--modes 6]

ETABS must be open; the script opens each model in turn. Only frames without
end releases are supported in the OpenSees part.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Dict, List

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pzbox.etabs import Etabs, EtabsError, ret  # noqa: E402

GROUP_ELM = 2


def self_weight_full_length(etabs: Etabs) -> None:
    """Give every end offset the self-weight option "Full Length".

    With the default option (Auto) ETABS leaves out the self-weight and mass of
    the beam offsets inside the columns, so the offset copy would be lighter
    than the original and the boxed model. Every row of the table goes back
    with only this field changed.
    """
    key = "Frame Assignments - End Length Offsets"
    db = etabs.sap.DatabaseTables
    out = db.GetTableForEditingArray(key, "", 0, [], 0, [])
    ret(out[-1], f"GetTableForEditingArray({key})")
    version, fields, rows, data = int(out[0]), list(out[1]), int(out[2]), list(out[3])
    col, width = fields.index("SelfWtOpt"), len(fields)
    for k in range(rows):
        data[k * width + col] = "Full Length"
    code = db.SetTableForEditingArray(key, version, fields, rows, data)
    ret(code[-1] if isinstance(code, (list, tuple)) else code, f"SetTableForEditingArray({key})")
    out = db.ApplyEditedTables(True, 0, 0, 0, 0, "")
    if out[-1] != 0 or int(out[0]) or int(out[1]):
        raise EtabsError(f"ETABS did not take the self-weight option:\n{str(out[4])[-1500:]}")


def run_etabs(etabs: Etabs, path: str, n_modes: int, rigid_zones_copy: str = "",
              offsets: Dict[str, List[float]] = None) -> Dict:
    sap = etabs.sap
    time.sleep(2.0)   # let ETABS finish writing the previous model's results
    ret(sap.File.OpenFile(str(path)), f"OpenFile({path})")
    if rigid_zones_copy:
        # Manual offsets: with automatic offsets ETABS ignores the rigid-zone factor.
        etabs.save_as(rigid_zones_copy)
        etabs.unlock()
        with etabs.units():
            for name, (l1, l2) in offsets.items():
                ret(sap.FrameObj.SetEndLengthOffset(name, False, l1, l2, 1.0, 0),
                    f"SetEndLengthOffset({name})")
        self_weight_full_length(etabs)
        path = rigid_zones_copy
    etabs.save()
    ret(sap.Analyze.RunAnalysis(), "RunAnalysis")
    out: Dict = {"model": str(path)}
    with etabs.units():
        res, setup = sap.Results, sap.Results.Setup
        ret(setup.DeselectAllCasesAndCombosForOutput(), "Deselect")
        ret(setup.SetCaseSelectedForOutput("Modal"), "Select Modal")
        ret(setup.SetOptionModeShape(1, n_modes, True), "SetOptionModeShape")
        n, _, _, step, period, *_ = ret(res.ModalPeriod(0, [], [], [], [], [], [], []), "ModalPeriod")
        out["periods"] = [float(period[k]) for k in range(min(n, n_modes))]
        n, obj, elm, _, _, step, u1, u2, u3, r1, r2, r3 = ret(
            res.ModeShape("All", GROUP_ELM, 0, *([[]] * 11)), "ModeShape")
        shapes: Dict[int, Dict[str, List[float]]] = {}
        for k in range(n):
            mode = int(round(float(step[k])))
            if mode <= n_modes:
                shapes.setdefault(mode, {})[str(obj[k])] = [float(u1[k]), float(u3[k])]
        out["shapes"] = shapes
        out["analysis_points"] = sorted({str(e) for e in elm})
        n, pts, m1, m2, m3, *_ = ret(res.AssembledJointMass("All", GROUP_ELM, 0, *([[]] * 7)),
                                     "AssembledJointMass")
        out["mass"] = {str(pts[k]): [float(m1[k]), float(m3[k])] for k in range(n)}
        out["total_mass_x"] = sum(v[0] for v in out["mass"].values())
        ret(setup.DeselectAllCasesAndCombosForOutput(), "Deselect")
        for case in ("Dead", "SDL", "Live"):
            ret(setup.SetCaseSelectedForOutput(case), f"Select {case}")
        n, cases, _, _, fx, fy, fz, *_ = ret(res.BaseReact(0, *([[]] * 9), 0.0, 0.0, 0.0), "BaseReact")
        out["base_fz"] = {str(cases[k]): float(fz[k]) for k in range(n)}
    return out


def opensees_model(etabs: Etabs, masses: Dict[str, List[float]], n_modes: int) -> Dict:
    import openseespy.opensees as ops

    sap = etabs.sap
    with etabs.units():
        points = etabs.all_points()
        frames = etabs.all_frames()
        sections = {}
        for row in frames:
            if row["section"] not in sections:
                sections[row["section"]] = etabs.section(row["section"])
        restraints = {}
        for name in points:
            (values,) = ret(sap.PointObj.GetRestraint(name, []), f"GetRestraint({name})")
            restraints[name] = [bool(v) for v in values]

    ys = {round(xyz[1], 3) for xyz in points.values()}
    if len(ys) != 1:
        raise EtabsError("The OpenSees check handles one planar frame in the X-Z plane.")
    ops.wipe()
    ops.model("basic", "-ndm", 2, "-ndf", 3)
    tags = {name: k + 1 for k, name in enumerate(sorted(points))}
    for name, (x, _, z) in points.items():
        ops.node(tags[name], x, z)
        r = restraints[name]
        if r[0] or r[2] or r[4]:
            ops.fix(tags[name], int(r[0]), int(r[2]), int(r[4]))
        m = masses.get(name, [0.0, 0.0])
        if m[0] > 0.0 or m[1] > 0.0:
            ops.mass(tags[name], m[0], m[1], 0.0)
    ops.geomTransf("Linear", 1)
    for k, row in enumerate(frames, start=1):
        ii, jj, _, _ = etabs.releases(row["name"])
        if any(ii) or any(jj):
            raise EtabsError(f"Frame {row['name']} has end releases; not supported here.")
        s = sections[row["section"]]
        mods = etabs.frame_modifiers(row["name"])
        g = s.g if s.g > 0 else s.e / 2.6
        ops.element("ElasticTimoshenkoBeam", k, tags[row["i"]], tags[row["j"]], s.e, g,
                    s.area * mods[0], s.i33 * mods[5], s.as2 * mods[1], 1)
    try:
        values = ops.eigen(n_modes)
    except Exception:  # noqa: BLE001
        values = ops.eigen("-fullGenLapack", n_modes)
    periods = [2.0 * math.pi / math.sqrt(v) for v in values]
    shapes = {}
    for mode in range(1, n_modes + 1):
        shapes[mode] = {name: [ops.nodeEigenvector(tag, mode, 1), ops.nodeEigenvector(tag, mode, 2)]
                        for name, tag in tags.items()}
    n_nodes, n_elements = len(tags), len(frames)
    ops.wipe()
    return {"periods": periods, "shapes": shapes, "nodes": n_nodes, "elements": n_elements}


def mac(a: Dict[str, List[float]], b: Dict[str, List[float]]) -> float:
    names = sorted(set(a) & set(b))
    va = [v for n in names for v in a[n]]
    vb = [v for n in names for v in b[n]]
    dot = sum(x * y for x, y in zip(va, vb))
    return dot * dot / (sum(x * x for x in va) * sum(y * y for y in vb))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("original")
    parser.add_argument("boxed")
    parser.add_argument("--out", default="")
    parser.add_argument("--modes", type=int, default=6)
    args = parser.parse_args()
    out_dir = Path(args.out or Path(args.boxed).parent / "check")
    out_dir.mkdir(parents=True, exist_ok=True)

    etabs = Etabs.attach()
    original, boxed_path = Path(args.original), Path(args.boxed)
    rz_copy = str(original.with_name(original.stem + "_RZ1" + original.suffix))
    report = json.loads((boxed_path.parent / f"{boxed_path.stem}_pzbox.json").read_text(encoding="utf-8"))
    offsets = {name: [m["cut_at_i_mm"], m["cut_at_j_mm"]] for name, m in report["members"].items()}
    results = {
        "centre-line": run_etabs(etabs, args.original, args.modes),
        "rigid end zones": run_etabs(etabs, args.original, args.modes, rigid_zones_copy=rz_copy,
                                     offsets=offsets),
        "box (ETABS)": run_etabs(etabs, args.boxed, args.modes),
    }
    boxed = results["box (ETABS)"]
    results["box (OpenSees)"] = opensees_model(etabs, boxed["mass"], args.modes)
    ops_res = results["box (OpenSees)"]
    macs = [mac(boxed["shapes"][m], ops_res["shapes"][m]) for m in range(1, args.modes + 1)]

    lines = ["| Mode | Centre-line T (s) | Rigid end offsets, same size T (s) | Box, ETABS T (s) | Box, OpenSees T (s) "
             "| Box: ETABS vs OpenSees | MAC |", "|---|---|---|---|---|---|---|"]
    for m in range(args.modes):
        t = [results[k]["periods"][m] for k in ("centre-line", "rigid end zones", "box (ETABS)", "box (OpenSees)")]
        diff = 100.0 * (t[3] - t[2]) / t[2]
        lines.append(f"| {m + 1} | {t[0]:.4f} | {t[1]:.4f} | {t[2]:.4f} | {t[3]:.4f} | {diff:+.3f} % | {macs[m]:.3f} |")
    lines += ["", "| ETABS model | Total mass X (N-s2/mm) | Base reaction FZ, Dead (N) |", "|---|---|---|"]
    for k in ("centre-line", "rigid end zones", "box (ETABS)"):
        lines.append(f"| {k} | {results[k]['total_mass_x']:.6f} | {results[k]['base_fz'].get('Dead', float('nan')):.1f} |")
    lines += ["",
              "Gravity base reaction FZ (N): centre-line "
              + ", ".join(f"{k} {v:.1f}" for k, v in results["centre-line"]["base_fz"].items())
              + "; box " + ", ".join(f"{k} {v:.1f}" for k, v in boxed["base_fz"].items()),
              f"Analysis points: centre-line {len(results['centre-line']['analysis_points'])}, "
              f"box {len(boxed['analysis_points'])}; OpenSees nodes {ops_res['nodes']}, "
              f"elements {ops_res['elements']}"]
    text = "\n".join(lines)
    print(text)
    (out_dir / "modal_check.md").write_text(text + "\n", encoding="utf-8")
    keep = {k: {kk: vv for kk, vv in v.items() if kk not in ("shapes",)} for k, v in results.items()}
    keep["mac_box_etabs_vs_opensees"] = macs
    (out_dir / "modal_check.json").write_text(json.dumps(keep, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
