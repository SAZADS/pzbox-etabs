"""Command line and window entry point.

    python -m pzbox                      open the window (attaches to ETABS)
    python -m pzbox --cli                preview in text, change nothing
    python -m pzbox --cli --build        save a copy of the model, then build the boxes
    python -m pzbox --write-plugin-config
                                         point the ETABS plugin at this Python
"""

from __future__ import annotations

import argparse
import sys

from . import __version__
from .geometry import CENTRED, PLACEMENTS


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="pzbox", description=f"PZ Box {__version__}: "
                                     "explicit panel-zone boxes for ETABS frame models.")
    parser.add_argument("--cli", action="store_true", help="text mode instead of the window")
    parser.add_argument("--pid", type=int, help="process id of the ETABS to attach to")
    parser.add_argument("--placement", choices=PLACEMENTS, default=CENTRED)
    parser.add_argument("--scope", choices=["all", "selected", "group"], default="all")
    parser.add_argument("--group", default="", help="group name when --scope group")
    parser.add_argument("--factor", type=float, default=100.0,
                        help="box stiffness as a multiple of the largest member (default 100)")
    parser.add_argument("--no-keep", action="store_true",
                        help="do not keep the self-weight and mass of the removed lengths")
    parser.add_argument("--build", action="store_true", help="change the model (default: preview)")
    parser.add_argument("--suffix", default="_PZBOX", help="name suffix of the saved copy")
    parser.add_argument("--in-place", action="store_true",
                        help="change the open model itself instead of a saved copy")
    parser.add_argument("--write-plugin-config", action="store_true",
                        help="write plugin/PZBoxPlugin.ini for the ETABS plugin")
    args = parser.parse_args(argv)

    if args.write_plugin_config:
        from .plugin_config import write_config

        print(f"Wrote {write_config()}")
        return 0
    if not args.cli:
        from .gui import run

        run(pid=args.pid)
        return 0

    from .etabs import Etabs, EtabsError
    from .model import Settings
    from .report import plan_text
    from .workflow import build_model, preview

    settings = Settings(placement=args.placement, scope=args.scope, scope_group=args.group,
                        stiffness_factor=args.factor, keep_loads_and_mass=not args.no_keep)
    try:
        etabs = Etabs.attach(args.pid)
        snap, plan = preview(etabs, settings)
        print(f"Model: {snap.model_path}\nETABS {snap.etabs_version}\n")
        print(plan_text(plan))
        if not args.build:
            print("\nPreview only. Add --build to change the model.")
            return 0 if plan.ok else 1
        if not plan.ok:
            print("\nNothing was changed.")
            return 1
        outcome = build_model(etabs, snap, plan, suffix=args.suffix, in_place=args.in_place)
    except EtabsError as exc:
        print(f"ERROR: {exc}")
        return 2
    result = outcome.result
    print(f"\nBuilt {result.joints} boxes in {result.seconds:.1f} s.")
    for check, ok, detail in result.checks:
        print(f"  {'PASS' if ok else 'FAIL'}  {check}: {detail}")
    for text in result.warnings:
        print(f"  Warning: {text}")
    print(f"Model: {outcome.model}\nReport: {outcome.reports['md']}")
    return 0 if result.passed else 3


if __name__ == "__main__":
    sys.exit(main())
