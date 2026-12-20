"""Tell the ETABS plugin which Python to start.

``python -m pzbox --write-plugin-config`` writes plugin/PZBoxPlugin.ini next
to the plugin DLL. The plugin reads it each time it starts, so run this again
after moving the folder or changing Python. Without the file the plugin starts
``pythonw.exe`` from PATH in the folder above the plugin.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Optional

INI_NAME = "PZBoxPlugin.ini"


def package_root() -> Path:
    """The folder that holds the ``pzbox`` package (and the ``plugin`` folder)."""

    return Path(__file__).resolve().parent.parent


def windowless_python(python: Optional[str] = None) -> Path:
    """pythonw.exe next to the given (or the running) python.exe, if it exists."""

    exe = Path(python or sys.executable).resolve()
    quiet = exe.with_name("pythonw.exe")
    return quiet if quiet.exists() else exe


def write_config(python: Optional[str] = None, folder: Optional[Path] = None) -> Path:
    try:
        import comtypes  # noqa: F401 - the tool needs it; say so now, not inside ETABS
    except ImportError as exc:
        raise SystemExit("comtypes is missing. Install it first:  python -m pip install comtypes") from exc
    root = package_root()
    target = Path(folder) if folder else root / "plugin"
    target.mkdir(parents=True, exist_ok=True)
    ini = target / INI_NAME
    ini.write_text(
        "; Written by: python -m pzbox --write-plugin-config\n"
        "[pzbox]\n"
        f"python={windowless_python(python)}\n"
        f"package_dir={root}\n",
        encoding="utf-8",
    )
    return ini
