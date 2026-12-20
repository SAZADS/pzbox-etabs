"""The PZ Box window.

ETABS opens it from its Tools menu (see the plugin folder), or run
``python -m pzbox`` with ETABS and the model open. The window is a separate
program: ETABS stays usable while it is open, and Preview always reads the
model as it is at that moment (selection included).

Every ETABS call runs on the window's own thread. During a build the window
redraws after each step, and its buttons stay disabled until the build ends.
"""

from __future__ import annotations

import os
import tempfile
import time
import tkinter as tk
import traceback
from pathlib import Path
from tkinter import messagebox, ttk
from typing import Optional

from . import __version__
from .etabs import Etabs, EtabsError
from .geometry import CENTRED, TOP_FLUSH
from .model import JointPlan, Settings
from .report import plan_text
from .workflow import build_model, copy_path, preview

TITLE = "PZ Box"
PLACEMENTS = (
    (CENTRED, "Centred on the joint (beam axis at mid-height)"),
    (TOP_FLUSH, "Top at the floor level (box hangs below the joint)"),
)
SCOPES = (("all", "All joints"), ("selected", "Selected joints"), ("group", "Joints in the group"))
FACTOR_RANGE = (1.0, 10000.0)


class PZBoxWindow:
    def __init__(self, root: tk.Tk, pid: Optional[int] = None):
        self.root = root
        self.pid = pid
        self.etabs: Optional[Etabs] = None
        self.report_folder: Optional[Path] = None
        self.busy = False
        self.done_joints = 0

        root.title(f"{TITLE} {__version__}")
        root.minsize(640, 560)
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.report_callback_exception = self._unexpected

        self.placement = tk.StringVar(value=CENTRED)
        self.scope = tk.StringVar(value="all")
        self.group = tk.StringVar(value="")
        self.factor = tk.StringVar(value="100")
        self.keep = tk.BooleanVar(value=True)
        self.output = tk.StringVar(value="copy")
        self.suffix = tk.StringVar(value="_PZBOX")
        self.model_line = tk.StringVar(value="Not connected to ETABS")
        self.status = tk.StringVar(value="")

        self._layout()
        root.after(100, self.connect)

    # ----- layout -------------------------------------------------------- #
    def _layout(self) -> None:
        root = self.root
        pad = {"padx": 8, "pady": 3}

        top = ttk.Frame(root)
        top.pack(fill="x", **pad)
        ttk.Label(top, textvariable=self.model_line).pack(side="left")
        self.connect_button = ttk.Button(top, text="Reconnect", command=self.connect)
        self.connect_button.pack(side="right")

        opts = ttk.LabelFrame(root, text="Options")
        opts.pack(fill="x", **pad)
        opts.columnconfigure(2, weight=1)
        row = 0
        ttk.Label(opts, text="Box position").grid(row=row, column=0, sticky="nw", **pad)
        for k, (value, label) in enumerate(PLACEMENTS):
            ttk.Radiobutton(opts, text=label, value=value, variable=self.placement).grid(
                row=row + k, column=1, columnspan=2, sticky="w", padx=8)
        row += len(PLACEMENTS)

        ttk.Label(opts, text="Joints").grid(row=row, column=0, sticky="nw", **pad)
        for k, (value, label) in enumerate(SCOPES):
            ttk.Radiobutton(opts, text=label, value=value, variable=self.scope,
                            command=self._scope_changed).grid(row=row + k, column=1, sticky="w", padx=8)
        self.group_box = ttk.Combobox(opts, textvariable=self.group, state="disabled", width=28)
        self.group_box.grid(row=row + 2, column=2, sticky="w", padx=8)
        row += len(SCOPES)

        ttk.Label(opts, text="Box stiffness").grid(row=row, column=0, sticky="w", **pad)
        line = ttk.Frame(opts)
        line.grid(row=row, column=1, columnspan=2, sticky="w", padx=8, pady=3)
        ttk.Entry(line, textvariable=self.factor, width=8, justify="right").pack(side="left")
        ttk.Label(line, text="  x the largest member framing into the boxes (area and inertia)").pack(side="left")
        row += 1

        ttk.Label(opts, text="Weight, mass").grid(row=row, column=0, sticky="w", **pad)
        ttk.Checkbutton(opts, text="Keep them: the cut member ends hand their weight and mass to the box",
                        variable=self.keep).grid(row=row, column=1, columnspan=2, sticky="w", padx=8)
        row += 1

        ttk.Label(opts, text="Result").grid(row=row, column=0, sticky="nw", **pad)
        line = ttk.Frame(opts)
        line.grid(row=row, column=1, columnspan=2, sticky="w", padx=8)
        ttk.Radiobutton(line, text="Save a copy of the model, name ending", value="copy",
                        variable=self.output).pack(side="left")
        ttk.Entry(line, textvariable=self.suffix, width=14).pack(side="left", padx=6)
        row += 1
        ttk.Radiobutton(opts, text="Change the open model itself (ETABS cannot undo this)",
                        value="in_place", variable=self.output).grid(
            row=row, column=1, columnspan=2, sticky="w", padx=8, pady=(0, 6))

        buttons = ttk.Frame(root)
        buttons.pack(fill="x", **pad)
        self.preview_button = ttk.Button(buttons, text="Preview", command=self.on_preview)
        self.build_button = ttk.Button(buttons, text="Build", command=self.on_build)
        self.folder_button = ttk.Button(buttons, text="Open report folder", command=self.open_folder,
                                        state="disabled")
        self.close_button = ttk.Button(buttons, text="Close", command=self.close)
        self.preview_button.pack(side="left")
        self.build_button.pack(side="left", padx=6)
        self.folder_button.pack(side="left")
        self.close_button.pack(side="right")

        self.progress = ttk.Progressbar(root, mode="determinate")
        self.progress.pack(fill="x", padx=8, pady=(4, 0))
        ttk.Label(root, textvariable=self.status).pack(fill="x", padx=8)

        box = ttk.Frame(root)
        box.pack(fill="both", expand=True, **pad)
        box.rowconfigure(0, weight=1)
        box.columnconfigure(0, weight=1)
        self.text = tk.Text(box, wrap="none", height=16, font=("Consolas", 9), state="disabled")
        ys = ttk.Scrollbar(box, orient="vertical", command=self.text.yview)
        xs = ttk.Scrollbar(box, orient="horizontal", command=self.text.xview)
        self.text.configure(yscrollcommand=ys.set, xscrollcommand=xs.set)
        self.text.grid(row=0, column=0, sticky="nsew")
        ys.grid(row=0, column=1, sticky="ns")
        xs.grid(row=1, column=0, sticky="ew")

    # ----- small helpers -------------------------------------------------- #
    def _write(self, text: str, clear: bool = False) -> None:
        self.text.configure(state="normal")
        if clear:
            self.text.delete("1.0", "end")
        self.text.insert("end", text)
        self.text.see("end")
        self.text.configure(state="disabled")

    def _log(self, text: str) -> None:
        self._write(text + "\n")
        self.root.update()

    def _set_busy(self, busy: bool, message: Optional[str] = None) -> None:
        self.busy = busy
        state = "disabled" if busy else "normal"
        for button in (self.preview_button, self.build_button, self.connect_button, self.close_button):
            button.configure(state=state)
        self.root.configure(cursor="watch" if busy else "")
        if message is not None:
            self.status.set(message)
        self.root.update()

    def _scope_changed(self) -> None:
        self.group_box.configure(state="readonly" if self.scope.get() == "group" else "disabled")

    def _settings(self) -> Settings:
        try:
            factor = float(self.factor.get().replace(",", ""))
        except ValueError:
            raise EtabsError("Box stiffness must be a number, for example 100.") from None
        low, high = FACTOR_RANGE
        if not low <= factor <= high:
            raise EtabsError(f"Box stiffness must be between {low:g} and {high:g}.")
        scope = self.scope.get()
        group = self.group.get().strip()
        if scope == "group" and not group:
            raise EtabsError("Choose a group, or another Joints option.")
        return Settings(placement=self.placement.get(), scope=scope,
                        scope_group=group if scope == "group" else "",
                        stiffness_factor=factor, keep_loads_and_mass=bool(self.keep.get()))

    def _show_model(self) -> None:
        path = self.etabs.model_path() if self.etabs else ""
        name = Path(path).name if path else "model not saved yet"
        self.model_line.set(f"ETABS {self.etabs.version()}   |   {name}" if self.etabs
                            else "Not connected to ETABS")

    def _connected(self) -> bool:
        if self.etabs is None:
            self.connect()
        return self.etabs is not None

    def _failed(self, exc: BaseException) -> None:
        text = str(exc) or exc.__class__.__name__
        if not isinstance(exc, EtabsError):
            text += "\n\nIs ETABS still open? Press Reconnect and try again."
        self._write(f"\nERROR: {text}\n")
        self.status.set("Stopped with an error (see the text below).")
        messagebox.showerror(TITLE, text, parent=self.root)

    # ----- actions -------------------------------------------------------- #
    def connect(self) -> None:
        self._set_busy(True, "Connecting to ETABS ...")
        try:
            self.etabs = Etabs.attach(self.pid)
            self._show_model()
            self.group_box.configure(values=self.etabs.group_names())
            path = self.etabs.model_path()
            self._write(f"Connected to ETABS (process {self.etabs.pid}).\n"
                        f"Model: {path or 'not saved yet'}\n\n"
                        "Preview lists the boxes the tool would build; it changes nothing.\n"
                        "Build asks once more, then builds them.\n", clear=True)
            self.status.set("Ready.")
        except Exception as exc:  # noqa: BLE001 - shown to the user
            self.etabs = None
            self._show_model()
            self._write(f"Could not connect to ETABS: {exc}\n\n"
                        "Open ETABS and the model, then press Reconnect.\n", clear=True)
            self.status.set("Not connected.")
        finally:
            self._set_busy(False)

    def on_preview(self) -> None:
        if not self._connected():
            return
        self._set_busy(True, "Reading the model ...")
        try:
            snap, plan = preview(self.etabs, self._settings())
            self._show_model()
            self._write(f"Model: {snap.model_path or '(not saved yet)'}\n\n{plan_text(plan)}\n\n"
                        "Preview only: nothing was changed.\n", clear=True)
            self.status.set(f"{len(plan.joints)} boxes planned, {len(plan.skipped)} joints skipped."
                            if plan.ok else "Nothing can be built: see the text below.")
        except Exception as exc:  # noqa: BLE001 - shown to the user
            self._failed(exc)
        finally:
            self._set_busy(False)

    def on_build(self) -> None:
        if not self._connected():
            return
        self._set_busy(True, "Reading the model ...")
        try:
            settings = self._settings()
            in_place = self.output.get() == "in_place"
            suffix = self.suffix.get().strip() or "_PZBOX"
            snap, plan = preview(self.etabs, settings)
            self._write(plan_text(plan) + "\n", clear=True)
            if not plan.ok:
                self.status.set("Nothing can be built: see the text below.")
                return
            if in_place:
                where = "on the OPEN model itself. ETABS cannot undo this."
            elif not snap.model_path:
                raise EtabsError("Save the model first: the tool works on a saved copy of it.")
            else:
                target = copy_path(snap.model_path, suffix)
                where = (f"on a copy of the model:\n{target}\n\nThe copy stays open in ETABS. "
                         "Your original file is not changed.")
            question = (f"Build {len(plan.joints)} boxes and reconnect {len(plan.changes)} members "
                        f"{where}\n\nAnalysis results in that model will be deleted.\n\nContinue?")
            if not messagebox.askyesno(TITLE, question, parent=self.root):
                self.status.set("Cancelled. Nothing was changed.")
                return
            self.done_joints = 0
            self.progress.configure(maximum=max(1, len(plan.joints)), value=0)
            self._write("\n")
            outcome = build_model(self.etabs, snap, plan, suffix=suffix, in_place=in_place,
                                  on_step=self._on_step, log=self._log)
        except Exception as exc:  # noqa: BLE001 - shown to the user
            self._failed(exc)
            return
        finally:
            self._set_busy(False)
        self._report(outcome)

    def _on_step(self, joint: JointPlan, stage: str) -> None:
        if stage == "columns":
            self.done_joints += 1
            self.progress.configure(value=self.done_joints)
            self.status.set(f"Joint {joint.joint}: box built ({self.done_joints} of "
                            f"{int(self.progress['maximum'])}).")
        elif stage == "done":
            self.status.set("Moving loads and mass, then checking the model ...")
        self.root.update()

    def _report(self, outcome) -> None:
        r = outcome.result
        lines = ["",
                 f"Built {r.joints} boxes in {r.seconds:.1f} s: {r.ring_members} box members, "
                 f"{r.members_reconnected} members reconnected, {r.loads_moved} loads moved, "
                 f"{r.old_points_removed} old joint points removed.",
                 "",
                 "Checks (ETABS read back after the build):"]
        lines += [f"  {'PASS' if ok else 'FAIL'}  {name}: {detail}" for name, ok, detail in r.checks]
        lines += [f"  Warning: {text}" for text in r.warnings]
        lines += ["", f"Model:  {outcome.model}", f"Report: {outcome.reports['md']}"]
        self._write("\n".join(lines) + "\n")
        self.report_folder = outcome.model.parent
        self.folder_button.configure(state="normal")
        self._show_model()
        self.progress.configure(value=self.progress["maximum"])
        self.status.set("Done. Every check passed." if r.passed
                        else "Done, but a check failed: read the text below before using the model.")

    def open_folder(self) -> None:
        if self.report_folder and self.report_folder.exists():
            os.startfile(str(self.report_folder))  # noqa: S606 - Windows only, a folder

    def close(self) -> None:
        if self.busy:
            self.status.set("Please wait: a build is running.")
            return
        self.root.destroy()

    def _unexpected(self, exc_type, exc, tb) -> None:
        text = "".join(traceback.format_exception(exc_type, exc, tb))
        log = Path(tempfile.gettempdir()) / "pzbox_error.log"
        try:
            with open(log, "a", encoding="utf-8") as handle:
                handle.write(f"\n--- {time.strftime('%Y-%m-%d %H:%M:%S')} PZ Box {__version__}\n{text}")
        except OSError:
            pass
        self._write(f"\nUNEXPECTED ERROR (also written to {log}):\n{text}\n")
        try:
            self._set_busy(False, "Stopped with an unexpected error.")
        except tk.TclError:
            return
        messagebox.showerror(TITLE, f"{exc}\n\nDetails were written to {log}.", parent=self.root)


def _sharp_text_on_high_dpi() -> None:
    try:
        import ctypes

        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:  # noqa: BLE001 - only the look of the text
        pass


def run(pid: Optional[int] = None) -> None:
    """Open the window and attach to ETABS (the process ``pid`` if given)."""

    _sharp_text_on_high_dpi()
    root = tk.Tk()
    PZBoxWindow(root, pid)
    root.lift()
    root.attributes("-topmost", True)
    root.after(800, lambda: root.attributes("-topmost", False))
    root.focus_force()
    root.mainloop()
