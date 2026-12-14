#!/usr/bin/env python
"""Tkinter operator interface for LJ-X8400 acquisition and reconstruction."""

from __future__ import annotations

import json
import math
import os
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk
from typing import Any

from config import AcquisitionConfig, ConnectionConfig, SUPPORTED_FREQUENCIES_HZ
from ljx_device import LJXDevice
from machine_calibration import load_machine_axis_calibration
from overlap import OverlapConfig
from plot_scan_session import render_session
from rotation_scan import configure_sdk_search_path
from scan_data import RotationScanSession


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_MACHINE_AXIS_CALIBRATION = (
    SCRIPT_DIR / "calibrations" / "ljx8400_straight_housing_20260909.json")

MOUNTING_PRESETS = {
    "Straight (0°)": {"scanner_tilt_degrees": 0.0, "axis_height_sign": 1},
    "Angled (+14°)": {"scanner_tilt_degrees": 14.0, "axis_height_sign": 1},
    "Legacy upside-down (0°)": {
        "scanner_tilt_degrees": 0.0, "axis_height_sign": -1},
}
DEFAULT_MACHINE_AXIS_CALIBRATIONS = {
    "Straight (0°)": DEFAULT_MACHINE_AXIS_CALIBRATION,
    "Angled (+14°)": (
        SCRIPT_DIR / "calibrations"
        / "ljx8400_angled_14deg_housing_20260909.json"),
}
ROTATION_DIRECTIONS = {
    "Clockwise (viewed from above)": "clockwise",
    "Counter-clockwise (viewed from above)": "counter-clockwise",
}


def mounting_parameters(name: str) -> dict[str, float | int]:
    try:
        return dict(MOUNTING_PRESETS[name])
    except KeyError as error:
        raise ValueError(f"unknown scanner mounting preset: {name}") from error


def physical_calibration_freshness(
        reconstruction_config: dict[str, Any]) -> str | None:
    """Explain when a saved reconstruction embeds a superseded calibration."""

    if reconstruction_config.get(
            "axis_coordinate_source") != "physical_distance_calibration":
        return None
    provenance = reconstruction_config.get("physical_axis_calibration")
    if not isinstance(provenance, dict):
        return "physical-distance calibration provenance is missing"
    mounting = reconstruction_config.get("mounting_preset")
    current_path = DEFAULT_MACHINE_AXIS_CALIBRATIONS.get(mounting)
    if current_path is None:
        return f"no current physical-distance calibration for {mounting!r}"
    try:
        current = load_machine_axis_calibration(current_path)
    except (OSError, TypeError, ValueError) as error:
        return f"current physical-distance calibration cannot be loaded: {error}"
    if provenance.get("calibration_file_sha256") != current.file_sha256:
        return (
            "superseded physical-distance calibration; rebuild this "
            "reconstruction with the current mounting-specific calibration")
    return None


def rotation_direction_value(name: str) -> str:
    try:
        return ROTATION_DIRECTIONS[name]
    except KeyError as error:
        raise ValueError(f"unknown turntable rotation direction: {name}") from error


def optional_positive_float(value: str, label: str) -> float | None:
    text = value.strip()
    if not text:
        return None
    number = float(text)
    if not math.isfinite(number) or not number > 0:
        raise ValueError(f"{label} must be positive")
    return number


def scanner_x_range_to_roi(
        low_mm: float,
        high_mm: float,
        x_start_mm: float,
        x_pitch_mm: float,
        x_points: int) -> tuple[int, int]:
    """Convert an inclusive metric scanner-X range to array slice indices."""

    values = (low_mm, high_mm, x_start_mm, x_pitch_mm)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("scanner X range and profile calibration must be finite")
    if high_mm <= low_mm:
        raise ValueError("manual scanner X maximum must exceed its minimum")
    if x_pitch_mm <= 0 or x_points < 1:
        raise ValueError("profile X pitch and point count must be positive")
    start = max(0, math.ceil((low_mm - x_start_mm) / x_pitch_mm - 1e-9))
    stop = min(
        x_points,
        math.floor((high_mm - x_start_mm) / x_pitch_mm + 1e-9) + 1)
    if stop <= start:
        raise ValueError("manual scanner X range is outside the profile")
    return start, stop


def normalized_display_name(value: str, allow_empty: bool = False) -> str:
    """Validate an operator label without coupling it to a filesystem path."""

    name = value.strip()
    if not name and not allow_empty:
        raise ValueError("name cannot be empty")
    if len(name) > 120:
        raise ValueError("name must contain at most 120 characters")
    if any(ord(character) < 32 for character in name):
        raise ValueError("name cannot contain line breaks or control characters")
    return name


class CleanupDialog(tk.Toplevel):
    """Configure cleanup while a separate Open3D process previews changes."""

    def __init__(
            self,
            parent: tk.Misc,
            source: Path,
            bounds: dict[str, Any],
            callback: Any):
        super().__init__(parent)
        self.title("Create derived cleaned point cloud")
        self.resizable(False, False)
        self.transient(parent)
        self.callback = callback
        self.source = source
        self._preview_process: subprocess.Popen[str] | None = None
        self._preview_job: str | None = None
        self._preview_sequence = 0
        self._preview_cleaned = False
        self._temporary_directory = tempfile.TemporaryDirectory(
            prefix="volscan_cleanup_")
        self._command_path = Path(self._temporary_directory.name) / "operation.json"
        minimum = bounds.get("minimum", [-120.0, 0.0, -60.0])
        maximum = bounds.get("maximum", [120.0, 1.0, 60.0])
        rotational = False
        try:
            with source.with_suffix(".json").open("r", encoding="utf-8") as handle:
                rotational = json.load(handle).get("kind") == "rotational_point_cloud"
        except Exception:
            pass
        coordinate_text = (
            "Coordinates: X/Y = turntable plane in mm, Z = vertical mm."
            if rotational else
            "Coordinates: X = scanner mm, Y = profile index, Z = scanner mm.")

        root = ttk.Frame(self, padding=12)
        root.pack(fill="both", expand=True)
        ttk.Label(
            root,
            text=(
                f"{coordinate_text}\n"
                "The Open3D window updates from a display-only sample. Apply creates a "
                "new full-resolution file."),
        ).pack(anchor="w")
        tabs = ttk.Notebook(root)
        tabs.pack(fill="both", expand=True, pady=(10, 0))

        self.box_values = [
            tk.StringVar(value=f"{float(value):.6g}")
            for value in (*minimum, *maximum)
        ]
        self.keep_inside_var = tk.BooleanVar(value=True)
        box = ttk.Frame(tabs, padding=8)
        tabs.add(box, text="Box crop")
        labels = ("Min X", "Min profile", "Min Z", "Max X", "Max profile", "Max Z")
        for index, (label, variable) in enumerate(zip(labels, self.box_values)):
            ttk.Label(box, text=label).grid(row=index // 3 * 2, column=index % 3, sticky="w")
            ttk.Entry(box, textvariable=variable, width=14).grid(
                row=index // 3 * 2 + 1, column=index % 3, padx=(0, 8), pady=(0, 8))
        ttk.Checkbutton(
            box, text="Keep inside box", variable=self.keep_inside_var).grid(
                row=4, column=0, columnspan=3, sticky="w")

        self.stat_neighbors_var = tk.StringVar(value="20")
        self.stat_ratio_var = tk.StringVar(value="2.0")
        statistical = ttk.Frame(tabs, padding=8)
        tabs.add(statistical, text="Statistical")
        ttk.Label(statistical, text="Neighbors").grid(row=0, column=0, sticky="w")
        ttk.Entry(statistical, textvariable=self.stat_neighbors_var).grid(
            row=1, column=0, padx=(0, 8))
        ttk.Label(statistical, text="Std. ratio").grid(row=0, column=1, sticky="w")
        ttk.Entry(statistical, textvariable=self.stat_ratio_var).grid(row=1, column=1)

        self.radius_neighbors_var = tk.StringVar(value="8")
        self.radius_var = tk.StringVar(value="1.0")
        radius = ttk.Frame(tabs, padding=8)
        tabs.add(radius, text="Radius")
        ttk.Label(radius, text="Minimum neighbors").grid(row=0, column=0, sticky="w")
        ttk.Entry(radius, textvariable=self.radius_neighbors_var).grid(
            row=1, column=0, padx=(0, 8))
        ttk.Label(radius, text="Radius (cloud units)").grid(row=0, column=1, sticky="w")
        ttk.Entry(radius, textvariable=self.radius_var).grid(row=1, column=1)

        self.component_eps_var = tk.StringVar(value="1.5")
        self.component_min_var = tk.StringVar(value="20")
        component = ttk.Frame(tabs, padding=8)
        tabs.add(component, text="Largest component")
        ttk.Label(component, text="DBSCAN eps (cloud units)").grid(
            row=0, column=0, sticky="w")
        ttk.Entry(component, textvariable=self.component_eps_var).grid(
            row=1, column=0, padx=(0, 8))
        ttk.Label(component, text="Minimum points").grid(row=0, column=1, sticky="w")
        ttk.Entry(component, textvariable=self.component_min_var).grid(row=1, column=1)

        buttons = ttk.Frame(root)
        buttons.pack(fill="x", pady=(10, 0))
        ttk.Button(
            buttons,
            text="Save as new cleaned cloud",
            command=self._apply,
        ).pack(side="left")
        self.preview_status = ttk.Label(
            buttons, text="Opening live preview...")
        self.preview_status.pack(side="left", padx=12)
        ttk.Button(buttons, text="Cancel", command=self.destroy).pack(
            side="right")
        self.tabs = tabs
        self.tabs.bind("<<NotebookTabChanged>>", self._schedule_preview)
        variables = [
            *self.box_values,
            self.keep_inside_var,
            self.stat_neighbors_var,
            self.stat_ratio_var,
            self.radius_neighbors_var,
            self.radius_var,
            self.component_eps_var,
            self.component_min_var,
        ]
        for variable in variables:
            variable.trace_add("write", self._schedule_preview)
        self.protocol("WM_DELETE_WINDOW", self.destroy)
        self.bind("<Destroy>", self._on_destroy_event, add="+")
        self.after(50, self._start_preview)
        self.grab_set()

    def _current_operation(self) -> dict[str, Any]:
        tab = self.tabs.index("current")
        if tab == 0:
            values = [float(value.get()) for value in self.box_values]
            if any(high <= low for low, high in zip(values[:3], values[3:])):
                raise ValueError("Every maximum must be greater than its minimum")
            return {
                "kind": "box",
                "minimum": values[:3],
                "maximum": values[3:],
                "keep_inside": self.keep_inside_var.get(),
            }
        if tab == 1:
            operation = {
                "kind": "statistical",
                "neighbors": int(self.stat_neighbors_var.get()),
                "std_ratio": float(self.stat_ratio_var.get()),
            }
            if operation["neighbors"] < 2 or operation["std_ratio"] <= 0:
                raise ValueError("Neighbors must be at least 2 and ratio must be positive")
            return operation
        if tab == 2:
            operation = {
                "kind": "radius",
                "neighbors": int(self.radius_neighbors_var.get()),
                "radius": float(self.radius_var.get()),
            }
            if operation["neighbors"] < 1 or operation["radius"] <= 0:
                raise ValueError("Neighbors must be at least 1 and radius must be positive")
            return operation
        operation = {
            "kind": "component",
            "eps": float(self.component_eps_var.get()),
            "min_points": int(self.component_min_var.get()),
        }
        if operation["eps"] <= 0 or operation["min_points"] < 1:
            raise ValueError("DBSCAN eps and minimum points must be positive")
        return operation

    def _start_preview(self) -> None:
        try:
            self._write_preview_command()
            self._preview_process = subprocess.Popen(
                [
                    sys.executable,
                    str(SCRIPT_DIR / "pointcloud_cleanup_preview.py"),
                    str(self.source),
                    str(self._command_path),
                ],
                cwd=str(SCRIPT_DIR),
            )
            self.preview_status.configure(text="Live preview active (sampled)")
        except Exception as error:
            self.preview_status.configure(text=f"Preview unavailable: {error}")

    def _schedule_preview(self, *_args: Any) -> None:
        if self._preview_job is not None:
            self.after_cancel(self._preview_job)
        self._preview_job = self.after(200, self._write_preview_command)

    def _write_preview_command(self) -> None:
        self._preview_job = None
        try:
            operation = self._current_operation()
        except (ValueError, tk.TclError):
            self.preview_status.configure(text="Enter valid values to update preview")
            return
        self._preview_sequence += 1
        temporary = self._command_path.with_suffix(".tmp")
        try:
            with temporary.open("w", encoding="utf-8") as handle:
                json.dump({
                    "sequence": self._preview_sequence,
                    "operation": operation,
                }, handle)
            temporary.replace(self._command_path)
            self.preview_status.configure(text="Live preview updated (sampled)")
        except OSError as error:
            self.preview_status.configure(text=f"Preview update failed: {error}")

    def _apply(self) -> None:
        try:
            operation = self._current_operation()
        except ValueError as error:
            messagebox.showerror("Invalid cleanup", str(error), parent=self)
            return
        self.destroy()
        self.callback(operation)

    def _cleanup_preview_resources(self) -> None:
        if self._preview_cleaned:
            return
        self._preview_cleaned = True
        if self._preview_job is not None:
            try:
                self.after_cancel(self._preview_job)
            except tk.TclError:
                pass
            self._preview_job = None
        if self._preview_process is not None and self._preview_process.poll() is None:
            self._preview_process.terminate()
        self._temporary_directory.cleanup()

    def _on_destroy_event(self, event: tk.Event) -> None:
        if event.widget is self:
            self._cleanup_preview_resources()

    def destroy(self) -> None:
        self._cleanup_preview_resources()
        super().destroy()


class OverlapDialog(tk.Toplevel):
    """Collect safe search bounds without exposing confidence thresholds."""

    def __init__(
            self,
            parent: tk.Misc,
            callback: Any,
            selection_description: str | None = None):
        super().__init__(parent)
        self.title("Detect one revolution")
        self.resizable(False, False)
        self.transient(parent)
        self.callback = callback
        self.minimum_period_var = tk.StringVar(value="115")
        self.maximum_period_var = tk.StringVar(value="125")
        self.reference_window_var = tk.StringVar(value="100")
        self.automatic_roi_var = tk.BooleanVar(value=True)
        self.roi_start_var = tk.StringVar(value="0")
        self.roi_stop_var = tk.StringVar(value="3200")

        root = ttk.Frame(self, padding=12)
        root.pack(fill="both", expand=True)
        ttk.Label(
            root,
            text=(
                "Search an existing raw scan offline. The printed luminance image finds "
                "a candidate; height and valid pixels verify it.\n"
                "Rejected results remain reviewable but are never trimmed automatically."
                + (
                    f"\nSelection mask: {selection_description}. Retained cloud points "
                    "select samples; all compared values still come from raw data."
                    if selection_description else "")),
        ).grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 10))
        labels = (
            ("Minimum revolution time (s)", self.minimum_period_var),
            ("Maximum revolution time (s)", self.maximum_period_var),
            ("Matching window (profiles)", self.reference_window_var),
        )
        for row, (label, variable) in enumerate(labels, 1):
            ttk.Label(root, text=label).grid(row=row, column=0, sticky="w", pady=3)
            ttk.Entry(root, textvariable=variable, width=14).grid(
                row=row, column=1, sticky="w", padx=(8, 0), pady=3)
        ttk.Checkbutton(
            root,
            text="Automatically select the longest consistently valid product ROI",
            variable=self.automatic_roi_var,
            command=self._update_roi_state,
        ).grid(row=4, column=0, columnspan=3, sticky="w", pady=(10, 4))
        ttk.Label(root, text="Manual X ROI (pixel start, stop exclusive)").grid(
            row=5, column=0, sticky="w")
        self.roi_start_entry = ttk.Entry(
            root, textvariable=self.roi_start_var, width=10)
        self.roi_start_entry.grid(row=5, column=1, sticky="w", padx=(8, 0))
        self.roi_stop_entry = ttk.Entry(
            root, textvariable=self.roi_stop_var, width=10)
        self.roi_stop_entry.grid(row=5, column=2, sticky="w", padx=(8, 0))

        buttons = ttk.Frame(root)
        buttons.grid(row=6, column=0, columnspan=3, sticky="ew", pady=(12, 0))
        ttk.Button(buttons, text="Run detection", command=self._apply).pack(side="left")
        ttk.Button(buttons, text="Cancel", command=self.destroy).pack(side="right")
        self._update_roi_state()
        self.protocol("WM_DELETE_WINDOW", self.destroy)
        self.grab_set()

    def _update_roi_state(self) -> None:
        state = "disabled" if self.automatic_roi_var.get() else "normal"
        self.roi_start_entry.configure(state=state)
        self.roi_stop_entry.configure(state=state)

    def _config(self) -> OverlapConfig:
        automatic = self.automatic_roi_var.get()
        return OverlapConfig(
            minimum_period_seconds=float(self.minimum_period_var.get()),
            maximum_period_seconds=float(self.maximum_period_var.get()),
            reference_window_profiles=int(self.reference_window_var.get()),
            roi_start_x=None if automatic else int(self.roi_start_var.get()),
            roi_stop_x_exclusive=(
                None if automatic else int(self.roi_stop_var.get())),
        ).validate()

    def _apply(self) -> None:
        try:
            config = self._config()
        except (TypeError, ValueError) as error:
            messagebox.showerror("Invalid overlap settings", str(error), parent=self)
            return
        self.destroy()
        self.callback(config)


class ReconstructionDialog(tk.Toplevel):
    """Collect explicit geometry assumptions for one Phase 4 reconstruction."""

    AXIS_METHODS = (
        "Provisional zero shift",
        "Use processed-axis estimate",
        "Use calibrated housing-to-centre distance",
        "Estimate from known cylinder reference",
    )

    def __init__(
            self,
            parent: tk.Misc,
            callback: Any,
            default_mounting: str = "Straight (0°)",
            default_rotation_direction: str = "Clockwise (viewed from above)",
            default_sensor_distance: str = "",
            physical_calibration_paths: dict[str, Path] | None = None,
            default_roi: tuple[int, int] = (0, 3200),
            profile_x_start_mm: float = -120.0,
            profile_x_pitch_mm: float = 0.075,
            profile_x_points: int = 3200):
        super().__init__(parent)
        self.title("Build rotational 3D point cloud")
        self.resizable(False, False)
        self.transient(parent)
        self.callback = callback
        calibration_paths = (
            DEFAULT_MACHINE_AXIS_CALIBRATIONS
            if physical_calibration_paths is None else physical_calibration_paths)
        self.physical_calibrations = {
            mounting: (
                Path(path), load_machine_axis_calibration(Path(path)))
            for mounting, path in calibration_paths.items()
        }
        self.mounting_var = tk.StringVar(value=default_mounting)
        self.rotation_direction_var = tk.StringVar(
            value=default_rotation_direction)
        default_axis_method = (
            self.AXIS_METHODS[2]
            if (default_sensor_distance.strip()
                and default_mounting in self.physical_calibrations)
            else self.AXIS_METHODS[0])
        self.axis_method_var = tk.StringVar(value=default_axis_method)
        self.axis_coordinate_var = tk.StringVar(value="")
        self.reference_session_var = tk.StringVar(value="")
        self.reference_diameter_var = tk.StringVar(value="76")
        self.reference_mounting_var = tk.StringVar(value=default_mounting)
        self.sensor_distance_var = tk.StringVar(value=default_sensor_distance)
        self.validation_diameter_var = tk.StringVar(value="")
        self.minimum_coverage_var = tk.StringVar(value="0.90")
        self.axis_summary_var = tk.StringVar(value="")
        self.profile_x_start_mm = float(profile_x_start_mm)
        self.profile_x_pitch_mm = float(profile_x_pitch_mm)
        self.profile_x_points = int(profile_x_points)
        roi_low_mm = self.profile_x_start_mm + default_roi[0] * self.profile_x_pitch_mm
        roi_high_mm = (
            self.profile_x_start_mm
            + max(default_roi[1] - 1, default_roi[0]) * self.profile_x_pitch_mm)
        self.phase3_roi_var = tk.BooleanVar(value=True)
        self.roi_start_var = tk.StringVar(value=f"{roi_low_mm:.6g}")
        self.roi_stop_var = tk.StringVar(value=f"{roi_high_mm:.6g}")
        self.write_cloud_var = tk.BooleanVar(value=True)
        self.open_review_var = tk.BooleanVar(value=True)

        root = ttk.Frame(self, padding=12)
        root.pack(fill="both", expand=True)
        ttk.Label(
            root,
            text=(
                "Product diameter and shape are not reconstruction inputs. A known "
                "cylinder may anchor the machine axis only.\nThe physical housing-to-"
                "centre distance affects geometry only through the selected, "
                "traceable machine calibration."),
        ).grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 10))

        ttk.Label(root, text="Scanner mounting").grid(row=1, column=0, sticky="w", pady=3)
        mounting_combo = ttk.Combobox(
            root, textvariable=self.mounting_var,
            values=tuple(MOUNTING_PRESETS), state="readonly", width=37,
        )
        mounting_combo.grid(
            row=1, column=1, columnspan=2, sticky="ew", padx=(8, 0), pady=3)
        mounting_combo.bind(
            "<<ComboboxSelected>>", lambda _event: self._update_axis_summary())

        ttk.Label(root, text="Turntable direction").grid(
            row=2, column=0, sticky="w", pady=3)
        ttk.Combobox(
            root, textvariable=self.rotation_direction_var,
            values=tuple(ROTATION_DIRECTIONS), state="readonly", width=37,
        ).grid(row=2, column=1, columnspan=2, sticky="ew", padx=(8, 0), pady=3)

        ttk.Label(root, text="Turntable-axis method").grid(
            row=3, column=0, sticky="w", pady=3)
        axis_combo = ttk.Combobox(
            root, textvariable=self.axis_method_var,
            values=self.AXIS_METHODS, state="readonly", width=48)
        axis_combo.grid(row=3, column=1, columnspan=2, sticky="ew", padx=(8, 0), pady=3)
        axis_combo.bind("<<ComboboxSelected>>", lambda _event: self._update_axis_state())

        ttk.Label(root, text="Processed axis coordinate (mm)").grid(
            row=4, column=0, sticky="w", pady=3)
        self.axis_entry = ttk.Entry(root, textvariable=self.axis_coordinate_var, width=16)
        self.axis_entry.grid(row=4, column=1, sticky="w", padx=(8, 0), pady=3)
        ttk.Label(root, textvariable=self.axis_summary_var).grid(
            row=4, column=2, sticky="w", padx=(8, 0), pady=3)

        ttk.Label(root, text="Known-cylinder reference session").grid(
            row=5, column=0, sticky="w", pady=3)
        self.reference_entry = ttk.Entry(
            root, textvariable=self.reference_session_var, width=42)
        self.reference_entry.grid(row=5, column=1, sticky="ew", padx=(8, 0), pady=3)
        self.reference_button = ttk.Button(
            root, text="Browse", command=self._browse_reference)
        self.reference_button.grid(row=5, column=2, sticky="w", padx=(8, 0), pady=3)

        ttk.Label(root, text="Reference cylinder diameter (mm)").grid(
            row=6, column=0, sticky="w", pady=3)
        self.reference_diameter_entry = ttk.Entry(
            root, textvariable=self.reference_diameter_var, width=16)
        self.reference_diameter_entry.grid(
            row=6, column=1, sticky="w", padx=(8, 0), pady=3)
        self.reference_mounting_combo = ttk.Combobox(
            root, textvariable=self.reference_mounting_var,
            values=tuple(MOUNTING_PRESETS), state="readonly", width=28)
        self.reference_mounting_combo.grid(
            row=6, column=2, sticky="w", padx=(8, 0), pady=3)

        ttk.Separator(root).grid(row=7, column=0, columnspan=3, sticky="ew", pady=8)
        optional_fields = (
            ("Measured housing-to-centre distance (mm)", self.sensor_distance_var,
             "same housing point; used only with physical calibration"),
            ("Known product diameter for comparison (mm)", self.validation_diameter_var,
             "optional; never changes geometry"),
            ("Minimum angular coverage per height", self.minimum_coverage_var,
             "0–1; default 0.90"),
        )
        for row, (label, variable, note) in enumerate(optional_fields, 8):
            ttk.Label(root, text=label).grid(row=row, column=0, sticky="w", pady=3)
            ttk.Entry(root, textvariable=variable, width=16).grid(
                row=row, column=1, sticky="w", padx=(8, 0), pady=3)
            ttk.Label(root, text=note).grid(
                row=row, column=2, sticky="w", padx=(8, 0), pady=3)

        ttk.Checkbutton(
            root, text=(
                f"Use Phase 3 product-height ROI ({default_roi[0]} to "
                f"{default_roi[1]} pixels; {roi_low_mm:.3f} to "
                f"{roi_high_mm:.3f} mm)"),
            variable=self.phase3_roi_var,
            command=self._update_roi_state,
        ).grid(row=11, column=0, columnspan=3, sticky="w", pady=(8, 2))
        ttk.Label(root, text="Manual scanner X range (mm, inclusive)").grid(
            row=12, column=0, sticky="w", pady=3)
        roi_fields = ttk.Frame(root)
        roi_fields.grid(row=12, column=1, columnspan=2, sticky="w", padx=(8, 0))
        self.roi_start_entry = ttk.Entry(
            roi_fields, textvariable=self.roi_start_var, width=10)
        self.roi_start_entry.pack(side="left")
        ttk.Label(roi_fields, text="to").pack(side="left", padx=5)
        self.roi_stop_entry = ttk.Entry(
            roi_fields, textvariable=self.roi_stop_var, width=10)
        self.roi_stop_entry.pack(side="left")

        ttk.Checkbutton(
            root, text="Create and verify the full-resolution PLY",
            variable=self.write_cloud_var).grid(
                row=13, column=0, columnspan=3, sticky="w", pady=(8, 2))
        ttk.Checkbutton(
            root, text="Open the visual review when complete",
            variable=self.open_review_var).grid(
                row=14, column=0, columnspan=3, sticky="w")
        ttk.Label(
            root,
            text=(
                "All results remain provisional until lateral laser-plane offset and "
                "full alignment are calibrated."),
            foreground="darkorange",
        ).grid(row=15, column=0, columnspan=3, sticky="w", pady=(8, 0))

        buttons = ttk.Frame(root)
        buttons.grid(row=16, column=0, columnspan=3, sticky="ew", pady=(12, 0))
        ttk.Button(buttons, text="Build 3D reconstruction", command=self._apply).pack(
            side="left")
        ttk.Button(buttons, text="Cancel", command=self.destroy).pack(side="right")
        root.columnconfigure(1, weight=1)
        self.sensor_distance_var.trace_add(
            "write", lambda *_args: self._update_axis_summary())
        self._update_axis_state()
        self._update_roi_state()
        self.protocol("WM_DELETE_WINDOW", self.destroy)
        self.grab_set()

    def _browse_reference(self) -> None:
        selected = filedialog.askdirectory(
            title="Select known-cylinder session or accepted overlap result",
            parent=self)
        if selected:
            self.reference_session_var.set(selected)

    def _update_axis_state(self) -> None:
        method = self.axis_method_var.get()
        manual = method == self.AXIS_METHODS[1]
        reference = method == self.AXIS_METHODS[3]
        self.axis_entry.configure(state="normal" if manual else "disabled")
        for widget in (
                self.reference_entry, self.reference_button,
                self.reference_diameter_entry, self.reference_mounting_combo):
            widget.configure(state="normal" if reference else "disabled")
        if reference:
            self.reference_mounting_combo.configure(state="readonly")
        self._update_axis_summary()

    def _update_axis_summary(self) -> None:
        calibration_entry = self.physical_calibrations.get(
            self.mounting_var.get())
        if calibration_entry is None:
            self.axis_summary_var.set(
                "No physical-distance calibration for this mounting")
            return
        _calibration_path, calibration = calibration_entry
        if self.axis_method_var.get() != self.AXIS_METHODS[2]:
            self.axis_summary_var.set(
                f"Current {calibration.mounting_preset} reference: "
                f"{calibration.reference_processed_axis_coordinate_mm:.3f} mm")
            return
        try:
            distance = optional_positive_float(
                self.sensor_distance_var.get(), "physical housing-to-centre distance")
            if distance is None:
                self.axis_summary_var.set("Enter the current measured distance")
                return
            mounting = mounting_parameters(self.mounting_var.get())
            coordinate = calibration.processed_axis_coordinate(
                distance,
                self.mounting_var.get(),
                float(mounting["scanner_tilt_degrees"]),
            )
            self.axis_summary_var.set(
                f"Resolved axis: {coordinate:.3f} mm "
                f"(reference {calibration.reference_physical_distance_mm:.3f} mm)")
        except (OSError, TypeError, ValueError) as error:
            self.axis_summary_var.set(str(error))

    def _update_roi_state(self) -> None:
        state = "disabled" if self.phase3_roi_var.get() else "normal"
        self.roi_start_entry.configure(state=state)
        self.roi_stop_entry.configure(state=state)

    def _request(self) -> dict[str, Any]:
        method = self.axis_method_var.get()
        mounting = self.mounting_var.get()
        mounting_parameters(mounting)
        rotation_direction = rotation_direction_value(
            self.rotation_direction_var.get())
        request: dict[str, Any] = {
            "mounting": mounting,
            "rotation_direction": rotation_direction,
            "axis_method": method,
            "axis_coordinate_mm": None,
            "physical_axis_calibration": None,
            "reference_session": None,
            "reference_diameter_mm": None,
            "reference_mounting": self.reference_mounting_var.get(),
            "estimated_sensor_axis_distance_mm": optional_positive_float(
                self.sensor_distance_var.get(),
                "physical housing-to-centre distance"),
            "validation_radius_mm": None,
            "minimum_slice_coverage": float(self.minimum_coverage_var.get()),
            "roi_start_x": None,
            "roi_stop_x_exclusive": None,
            "write_cloud": self.write_cloud_var.get(),
            "open_review": self.open_review_var.get(),
        }
        if not 0 < request["minimum_slice_coverage"] <= 1:
            raise ValueError("minimum angular coverage must be in (0, 1]")
        if not self.phase3_roi_var.get():
            low_mm = float(self.roi_start_var.get())
            high_mm = float(self.roi_stop_var.get())
            (request["roi_start_x"], request["roi_stop_x_exclusive"]) = (
                scanner_x_range_to_roi(
                    low_mm, high_mm,
                    self.profile_x_start_mm, self.profile_x_pitch_mm,
                    self.profile_x_points))
        if method == self.AXIS_METHODS[1]:
            value = self.axis_coordinate_var.get().strip()
            if not value:
                raise ValueError("enter the processed axis coordinate")
            request["axis_coordinate_mm"] = float(value)
        elif method == self.AXIS_METHODS[2]:
            distance = request["estimated_sensor_axis_distance_mm"]
            if distance is None:
                raise ValueError(
                    "enter the measured scanner-housing-to-centre distance")
            mounting_values = mounting_parameters(mounting)
            calibration_entry = self.physical_calibrations.get(mounting)
            if calibration_entry is None:
                raise ValueError(
                    f"no physical-distance calibration is available for {mounting!r}")
            calibration_path, calibration = calibration_entry
            calibration.processed_axis_coordinate(
                distance, mounting,
                float(mounting_values["scanner_tilt_degrees"]))
            request["physical_axis_calibration"] = str(
                calibration_path.resolve())
        elif method == self.AXIS_METHODS[3]:
            reference = self.reference_session_var.get().strip()
            if not reference:
                raise ValueError("select a known-cylinder reference session")
            request["reference_session"] = str(Path(reference).resolve())
            request["reference_diameter_mm"] = optional_positive_float(
                self.reference_diameter_var.get(), "reference cylinder diameter")
            if request["reference_diameter_mm"] is None:
                raise ValueError("enter the known reference-cylinder diameter")
            mounting_parameters(request["reference_mounting"])
        elif method != self.AXIS_METHODS[0]:
            raise ValueError("select a valid turntable-axis method")
        validation_diameter = optional_positive_float(
            self.validation_diameter_var.get(), "comparison diameter")
        if validation_diameter is not None:
            request["validation_radius_mm"] = validation_diameter / 2.0
        return request

    def _apply(self) -> None:
        try:
            request = self._request()
        except (TypeError, ValueError) as error:
            messagebox.showerror(
                "Invalid reconstruction settings", str(error), parent=self)
            return
        self.destroy()
        self.callback(request)


class RotationScanApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("KEYENCE LJ-X8400 Rotation Scanner - Phase 4")
        self.geometry("1220x800")
        self.minsize(1000, 680)

        self.events: queue.Queue[tuple[str, Any]] = queue.Queue()
        self.worker: threading.Thread | None = None
        self.cancel_event: threading.Event | None = None
        self.item_records: dict[str, dict[str, Any]] = {}
        self._closing = False

        self.ip_var = tk.StringVar(value="192.168.0.1")
        self.command_port_var = tk.StringVar(value="24691")
        self.high_speed_port_var = tk.StringVar(value="24692")
        self.frequency_var = tk.StringVar(value="20")
        self.duration_var = tk.StringVar(value="5")
        self.max_memory_var = tk.StringVar(value="512")
        self.scan_name_var = tk.StringVar(value="")
        self.mounting_var = tk.StringVar(value="Straight (0°)")
        self.rotation_direction_var = tk.StringVar(
            value="Clockwise (viewed from above)")
        self.sensor_distance_var = tk.StringVar(value="")
        self.sdk_var = tk.StringVar(value="")
        self.output_var = tk.StringVar(value=str(SCRIPT_DIR / "sessions"))
        self.status_var = tk.StringVar(value="Disconnected")
        self.request_var = tk.StringVar(value="")
        self.progress_var = tk.DoubleVar(value=0.0)

        self._build_ui()
        self._refresh_request()
        self._load_existing_sessions()
        self.after(100, self._poll_events)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        outer = ttk.Frame(self, padding=10)
        outer.pack(fill="both", expand=True)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(2, weight=1)

        connection = ttk.LabelFrame(outer, text="Connection", padding=8)
        connection.grid(row=0, column=0, sticky="ew")
        for column in range(8):
            connection.columnconfigure(column, weight=1 if column in (1, 3, 5) else 0)
        ttk.Label(connection, text="IP").grid(row=0, column=0, sticky="w")
        ttk.Entry(connection, textvariable=self.ip_var, width=16).grid(
            row=0, column=1, sticky="ew", padx=(4, 12))
        ttk.Label(connection, text="Command port").grid(row=0, column=2, sticky="w")
        ttk.Entry(connection, textvariable=self.command_port_var, width=8).grid(
            row=0, column=3, sticky="ew", padx=(4, 12))
        ttk.Label(connection, text="High-speed port").grid(row=0, column=4, sticky="w")
        ttk.Entry(connection, textvariable=self.high_speed_port_var, width=8).grid(
            row=0, column=5, sticky="ew", padx=(4, 12))
        self.test_button = ttk.Button(
            connection, text="Connect / Test", command=self._test_connection)
        self.test_button.grid(row=0, column=6, padx=4)
        ttk.Label(connection, textvariable=self.status_var).grid(
            row=0, column=7, sticky="w", padx=4)

        ttk.Label(connection, text="SDK directory (optional)").grid(
            row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(connection, textvariable=self.sdk_var).grid(
            row=1, column=1, columnspan=5, sticky="ew", padx=(4, 12), pady=(8, 0))
        ttk.Button(connection, text="Browse", command=self._choose_sdk).grid(
            row=1, column=6, padx=4, pady=(8, 0))

        acquisition = ttk.LabelFrame(outer, text="Acquisition", padding=8)
        acquisition.grid(row=1, column=0, sticky="ew", pady=(10, 0))
        for column in range(10):
            acquisition.columnconfigure(column, weight=1 if column in (1, 3, 5, 7) else 0)
        ttk.Label(acquisition, text="Frequency (Hz)").grid(row=0, column=0, sticky="w")
        frequency = ttk.Combobox(
            acquisition,
            textvariable=self.frequency_var,
            values=SUPPORTED_FREQUENCIES_HZ,
            state="readonly",
            width=9,
        )
        frequency.grid(row=0, column=1, sticky="ew", padx=(4, 12))
        frequency.bind("<<ComboboxSelected>>", lambda _event: self._refresh_request())
        ttk.Label(acquisition, text="Maximum duration (s)").grid(
            row=0, column=2, sticky="w")
        duration_entry = ttk.Entry(
            acquisition, textvariable=self.duration_var, width=10)
        duration_entry.grid(row=0, column=3, sticky="ew", padx=(4, 12))
        duration_entry.bind("<KeyRelease>", lambda _event: self._refresh_request())
        ttk.Label(acquisition, text="RAM limit (MiB)").grid(
            row=0, column=4, sticky="w")
        memory_entry = ttk.Entry(
            acquisition, textvariable=self.max_memory_var, width=10)
        memory_entry.grid(row=0, column=5, sticky="ew", padx=(4, 12))
        memory_entry.bind("<KeyRelease>", lambda _event: self._refresh_request())
        self.start_button = ttk.Button(
            acquisition, text="Start (apply + verify)", command=self._start_capture)
        self.start_button.grid(row=0, column=6, padx=4)
        self.cancel_button = ttk.Button(
            acquisition, text="Cancel", command=self._cancel, state="disabled")
        self.cancel_button.grid(row=0, column=7, padx=4)

        ttk.Label(acquisition, text="Session folder").grid(
            row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(acquisition, textvariable=self.output_var).grid(
            row=1, column=1, columnspan=5, sticky="ew", padx=(4, 12), pady=(8, 0))
        ttk.Button(acquisition, text="Browse", command=self._choose_output).grid(
            row=1, column=6, padx=4, pady=(8, 0))
        ttk.Label(acquisition, text="Scan name (optional)").grid(
            row=2, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(acquisition, textvariable=self.scan_name_var).grid(
            row=2, column=1, columnspan=5, sticky="ew", padx=(4, 12), pady=(8, 0))
        ttk.Label(acquisition, text="Scanner mounting").grid(
            row=3, column=0, sticky="w", pady=(8, 0))
        ttk.Combobox(
            acquisition, textvariable=self.mounting_var,
            values=("Straight (0°)", "Angled (+14°)"),
            state="readonly", width=18,
        ).grid(row=3, column=1, sticky="ew", padx=(4, 12), pady=(8, 0))
        ttk.Label(acquisition, text="Measured housing-to-table-centre distance (mm)").grid(
            row=3, column=2, sticky="w", pady=(8, 0))
        ttk.Entry(
            acquisition, textvariable=self.sensor_distance_var, width=12,
        ).grid(row=3, column=3, sticky="ew", padx=(4, 12), pady=(8, 0))
        ttk.Label(
            acquisition, text="use the same marked scanner-housing point",
        ).grid(row=3, column=4, columnspan=3, sticky="w", pady=(8, 0))
        ttk.Label(acquisition, text="Turntable rotation").grid(
            row=4, column=0, sticky="w", pady=(8, 0))
        ttk.Combobox(
            acquisition, textvariable=self.rotation_direction_var,
            values=tuple(ROTATION_DIRECTIONS), state="readonly", width=30,
        ).grid(row=4, column=1, columnspan=2, sticky="ew", padx=(4, 12), pady=(8, 0))
        ttk.Label(acquisition, text="always interpreted while looking from above").grid(
            row=4, column=3, columnspan=4, sticky="w", pady=(8, 0))
        ttk.Label(acquisition, textvariable=self.request_var).grid(
            row=5, column=0, columnspan=8, sticky="w", pady=(8, 0))
        self.progress = ttk.Progressbar(
            acquisition, variable=self.progress_var, maximum=100)
        self.progress.grid(row=6, column=0, columnspan=8, sticky="ew", pady=(8, 0))

        body = ttk.Panedwindow(outer, orient="vertical")
        body.grid(row=2, column=0, sticky="nsew", pady=(10, 0))

        results_frame = ttk.LabelFrame(
            body, text="Raw sessions and derived results", padding=8)
        results_frame.columnconfigure(0, weight=1)
        results_frame.rowconfigure(0, weight=1)
        self.results = ttk.Treeview(
            results_frame,
            columns=("kind", "status", "size", "details"),
            show="tree headings",
            height=8,
        )
        self.results.heading("#0", text="Session / point cloud")
        self.results.heading("kind", text="Type")
        self.results.heading("status", text="Status")
        self.results.heading("size", text="Profiles / points")
        self.results.heading("details", text="Frequency, calibration, volume, or history")
        self.results.column("#0", width=280)
        self.results.column("kind", width=120, anchor="center")
        self.results.column("status", width=100, anchor="center")
        self.results.column("size", width=130, anchor="e")
        self.results.column("details", width=420, anchor="w")
        self.results.grid(row=0, column=0, sticky="nsew")
        scrollbar = ttk.Scrollbar(
            results_frame, orient="vertical", command=self.results.yview)
        scrollbar.grid(row=0, column=1, sticky="ns")
        self.results.configure(yscrollcommand=scrollbar.set)
        self.action_buttons = []
        raw_actions = ttk.Frame(results_frame)
        raw_actions.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        ttk.Label(raw_actions, text="Raw:").pack(side="left", padx=(0, 5))
        for text, command in (
                ("Preview raw", self._preview),
                ("Export raw copy", self._export_raw),
                ("Detect overlap...", self._detect_overlap),
                ("Review overlap", self._review_overlap),
                ("Build flat cloud", self._build_flat_cloud),
                ("Import cloud", self._import_point_cloud)):
            button = ttk.Button(raw_actions, text=text, command=command)
            button.pack(side="left", padx=(0, 5))
            self.action_buttons.append(button)
        cloud_actions = ttk.Frame(results_frame)
        cloud_actions.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(5, 0))
        ttk.Label(cloud_actions, text="Cloud:").pack(side="left", padx=(0, 5))
        for text, command in (
                ("Preview cloud", self._preview_flat_cloud),
                ("Cleanup...", self._cleanup_flat_cloud),
                ("Detect overlap using cloud...", self._detect_overlap),
                ("Undo cleanup", self._undo_cleanup),
                ("Export cloud", self._export_point_cloud),
                ("Rename selected", self._rename_selected),
                ("Delete selected", self._delete_selected)):
            button = ttk.Button(cloud_actions, text=text, command=command)
            button.pack(side="left", padx=(0, 5))
            self.action_buttons.append(button)
        reconstruction_actions = ttk.Frame(results_frame)
        reconstruction_actions.grid(
            row=3, column=0, columnspan=2, sticky="ew", pady=(5, 0))
        ttk.Label(reconstruction_actions, text="Rotational 3D:").pack(
            side="left", padx=(0, 5))
        for text, command in (
                ("Build 3D...", self._build_reconstruction),
                ("Review", self._review_reconstruction),
                ("Preview cloud", self._preview_reconstruction),
                ("Result details", self._reconstruction_details)):
            button = ttk.Button(reconstruction_actions, text=text, command=command)
            button.pack(side="left", padx=(0, 5))
            self.action_buttons.append(button)

        log_frame = ttk.LabelFrame(body, text="Log", padding=8)
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(log_frame, height=10, state="disabled", wrap="word")
        self.log_text.grid(row=0, column=0, sticky="nsew")
        log_scroll = ttk.Scrollbar(
            log_frame, orient="vertical", command=self.log_text.yview)
        log_scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=log_scroll.set)
        body.add(results_frame, weight=1)
        body.add(log_frame, weight=1)

    def _connection_config(self) -> ConnectionConfig:
        return ConnectionConfig(
            ip=self.ip_var.get().strip(),
            command_port=int(self.command_port_var.get()),
            high_speed_port=int(self.high_speed_port_var.get()),
        ).validate()

    def _acquisition_config(self) -> AcquisitionConfig:
        return AcquisitionConfig(
            frequency_hz=int(self.frequency_var.get()),
            duration_seconds=float(self.duration_var.get()),
            max_memory_mb=float(self.max_memory_var.get()),
        ).validate()

    def _sdk_path(self) -> Path | None:
        value = self.sdk_var.get().strip()
        return Path(value) if value else None

    def _refresh_request(self) -> None:
        try:
            config = self._acquisition_config()
            memory = config.estimated_memory_bytes() / 1024**2
            self.request_var.set(
                f"{config.expected_profiles} profiles; estimated raw RAM "
                f"{memory:.1f} MiB; watchdog {config.host_deadline_seconds:.1f} s")
        except Exception as error:
            self.request_var.set(f"Invalid request: {error}")

    def _choose_sdk(self) -> None:
        selected = filedialog.askdirectory(title="Select KEYENCE SDK directory")
        if selected:
            self.sdk_var.set(selected)

    def _choose_output(self) -> None:
        selected = filedialog.askdirectory(title="Select session parent folder")
        if selected:
            self.output_var.set(selected)
            self._load_existing_sessions()

    def _set_busy(self, busy: bool, cancellable: bool = False) -> None:
        self.start_button.configure(state="disabled" if busy else "normal")
        self.test_button.configure(state="disabled" if busy else "normal")
        self.cancel_button.configure(
            state="normal" if busy and cancellable else "disabled")
        for button in self.action_buttons:
            button.configure(state="disabled" if busy else "normal")

    def _queue_log(self, message: str) -> None:
        self.events.put(("log", message))

    def _append_log(self, message: str) -> None:
        self.log_text.configure(state="normal")
        self.log_text.insert("end", f"[{time.strftime('%H:%M:%S')}] {message}\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _launch(self, target: Any, cancellable: bool = False) -> None:
        if self.worker is not None and self.worker.is_alive():
            return
        self._set_busy(True, cancellable=cancellable)
        self.worker = threading.Thread(target=target, daemon=True)
        self.worker.start()

    def _test_connection(self) -> None:
        try:
            connection = self._connection_config()
            sdk_path = self._sdk_path()
        except Exception as error:
            messagebox.showerror("Invalid connection", str(error))
            return

        def work() -> None:
            try:
                configure_sdk_search_path(sdk_path)
                with LJXDevice(connection, logger=self._queue_log) as device:
                    identity = device.read_identity_and_status()
                model = identity.get("head_model") or "unknown"
                errors = identity.get("controller_error_codes") or []
                self.events.put((
                    "connection",
                    f"{model}; errors={'none' if not errors else ', '.join(errors)}"))
            except Exception as error:
                self.events.put(("error", f"Connection test failed: {error}"))
            finally:
                self.events.put(("idle", None))

        self.status_var.set("Testing...")
        self._launch(work)

    def _start_capture(self) -> None:
        try:
            connection = self._connection_config()
            acquisition = self._acquisition_config()
            sdk_path = self._sdk_path()
            output = Path(self.output_var.get().strip()).resolve()
            scan_display_name = normalized_display_name(
                self.scan_name_var.get(), allow_empty=True)
            mounting_name = self.mounting_var.get()
            mounting = mounting_parameters(mounting_name)
            rotation_direction_name = self.rotation_direction_var.get()
            rotation_direction = rotation_direction_value(rotation_direction_name)
            sensor_distance = optional_positive_float(
                self.sensor_distance_var.get(),
                "measured housing-to-table-centre distance")
        except Exception as error:
            messagebox.showerror("Invalid acquisition", str(error))
            return
        sensor_distance_text = (
            f"{sensor_distance:g} mm" if sensor_distance is not None
            else "not supplied")
        if not messagebox.askokcancel(
                "Start acquisition",
                f"Activate the scanner at {acquisition.frequency_hz} Hz for "
                f"up to {acquisition.duration_seconds:.3f} seconds?\n"
                f"Scan name: {scan_display_name or '(automatic timestamp)'}\n\n"
                f"Mounting: {mounting_name}; measured housing-to-centre distance: "
                f"{sensor_distance_text}\n"
                f"Turntable: {rotation_direction_name}\n\n"
                "RUNNING settings will be verified and restored; SAVE is not written."):
            return
        self.cancel_event = threading.Event()
        self.progress_var.set(0)

        def progress(received: int, expected: int) -> None:
            self.events.put(("progress", 100.0 * received / expected))

        def work() -> None:
            device: LJXDevice | None = None
            session: RotationScanSession | None = None
            try:
                configure_sdk_search_path(sdk_path)
                device = LJXDevice(
                    connection,
                    callback_profile_count=acquisition.callback_profile_count,
                    logger=self._queue_log,
                )
                with device:
                    device.configure_timed_capture(acquisition)
                    device.prepare_timed_capture(acquisition)
                    session = device.acquire_timed(
                        acquisition,
                        cancel_event=self.cancel_event,
                        progress_callback=progress,
                    )
                session.metadata["settings"] = device.settings_report()
                session.metadata["cleanup_warnings"] = list(device.cleanup_warnings)
                if scan_display_name:
                    session.metadata["display_name"] = scan_display_name
                session.metadata["scanner_mounting"] = {
                    "preset": mounting_name,
                    **mounting,
                    "recorded_at_acquisition": True,
                }
                session.metadata["turntable_rotation"] = {
                    "direction": rotation_direction,
                    "viewpoint": "viewed from above",
                    "operator_selection": rotation_direction_name,
                    "recorded_at_acquisition": True,
                }
                session.metadata["estimated_sensor_to_turntable_center_distance_mm"] = (
                    sensor_distance)
                session.metadata["physical_sensor_to_turntable_center_distance"] = {
                    "distance_mm": sensor_distance,
                    "from": "turntable rotation centre",
                    "to": "operator-selected scanner-housing point",
                    "repeatability_requirement": (
                        "use exactly the same housing point and measurement direction"),
                }
                session.metadata["estimated_sensor_distance_usage"] = (
                    "usable_only_through_matching_machine_axis_calibration")
                if (not session.metadata["settings"][
                        "all_changed_settings_restored"] or device.cleanup_warnings):
                    session.metadata["complete"] = False
                    session.metadata["stop_reason"] = "cleanup_failed"
                directory = session.save(output)
                loaded = RotationScanSession.load(directory)
                if loaded.content_sha256() != session.content_sha256():
                    raise RuntimeError("saved raw session failed reload verification")
                metadata_path = directory / "metadata.json"
                with metadata_path.open("r", encoding="utf-8") as handle:
                    metadata = json.load(handle)
                metadata["reload_verified"] = True
                with metadata_path.open("w", encoding="utf-8") as handle:
                    json.dump(metadata, handle, indent=2, allow_nan=False)
                    handle.write("\n")
                self.events.put(("session", directory))
                self.events.put((
                    "log",
                    f"Capture {session.metadata['stop_reason']}; saved to {directory}"))
            except Exception as error:
                self.events.put(("error", f"Acquisition failed: {error}"))
            finally:
                self.events.put(("idle", None))

        self.status_var.set("Acquiring...")
        self._launch(work, cancellable=True)

    def _cancel(self) -> None:
        if self.cancel_event is not None:
            self.cancel_event.set()
            self._append_log("Cancellation requested; waiting for safe shutdown")

    def _poll_events(self) -> None:
        try:
            while True:
                event, payload = self.events.get_nowait()
                if event == "log":
                    self._append_log(str(payload))
                elif event == "progress":
                    self.progress_var.set(float(payload))
                elif event == "connection":
                    self.status_var.set(str(payload))
                    self._append_log(f"Connection test passed: {payload}")
                elif event == "session":
                    self._add_session(Path(payload))
                elif event == "cloud":
                    self._load_existing_sessions()
                    self._append_log(str(payload))
                elif event == "overlap":
                    self._handle_overlap_result(payload)
                elif event == "reconstruction":
                    self._handle_reconstruction_result(payload)
                elif event == "error":
                    self.status_var.set("Error")
                    self._append_log(str(payload))
                    messagebox.showerror("Rotation scanner", str(payload))
                elif event == "idle":
                    self._set_busy(False)
                    if self.status_var.get() in ("Acquiring...", "Processing..."):
                        self.status_var.set("Ready")
                    if self._closing:
                        self.destroy()
        except queue.Empty:
            pass
        if self.winfo_exists():
            self.after(100, self._poll_events)

    def _load_existing_sessions(self) -> None:
        if not hasattr(self, "results"):
            return
        expanded = {
            str(self.item_records[item].get("path"))
            for item in self.results.get_children()
            if self.results.item(item, "open") and item in self.item_records
        }
        for item in self.results.get_children():
            self.results.delete(item)
        self.item_records.clear()
        root = Path(self.output_var.get().strip())
        if not root.is_dir():
            return
        for directory in sorted(root.iterdir(), reverse=True):
            if (directory / "metadata.json").is_file() and (
                    directory / "raw_scan.npz").is_file():
                self._add_session(directory)
        imported = root / "imported_clouds"
        if imported.is_dir():
            self._add_cloud_collection("", imported, None)
        for item, record in self.item_records.items():
            if str(record.get("path")) in expanded:
                self.results.item(item, open=True)

    def _add_session(self, directory: Path) -> None:
        try:
            with (directory / "metadata.json").open("r", encoding="utf-8") as handle:
                metadata = json.load(handle)
            analysis = metadata.get("analysis", {})
            actual = analysis.get("actual_frequency_hz")
            display_name = metadata.get("display_name") or directory.name
            details = (
                f"{actual:.3f} Hz; {analysis.get('valid_percent', 0):.2f}% valid"
                if actual is not None else
                f"{analysis.get('valid_percent', 0):.2f}% valid")
            if metadata.get("display_name"):
                details = f"Folder: {directory.name}; {details}"
            values = (
                "Raw session",
                "complete" if metadata.get("complete") else metadata.get(
                    "stop_reason", "incomplete"),
                f"{analysis.get('received_profiles', '?')}/"
                f"{analysis.get('expected_profiles', '?')}",
                details,
            )
            item = self.results.insert(
                "", "end", text=display_name, values=values, open=True)
            self.item_records[item] = {
                "kind": "session", "path": directory, "session": directory}
            self._add_overlap_collection(item, directory)
            self._add_cloud_collection(item, directory, directory)
        except Exception as error:
            self._append_log(f"Could not load {directory}: {error}")

    def _add_overlap_collection(self, parent: str, directory: Path) -> None:
        candidates = [
            path for path in directory.iterdir()
            if path.is_dir() and (path / "overlap_result.json").is_file()
        ]
        for path in sorted(candidates, key=lambda value: value.stat().st_mtime):
            try:
                with (path / "overlap_result.json").open(
                        "r", encoding="utf-8") as handle:
                    result = json.load(handle)
                accepted = bool(result.get("accepted"))
                period_profiles = result.get("period_profiles")
                period_seconds = result.get("period_seconds")
                metrics = result.get("metrics", {})
                primary = metrics.get("luminance_gradient_correlation")
                margin = metrics.get("peak_margin")
                distance_error = metrics.get(
                    "binned_height_median_absolute_error_mm")
                distance_contrast = metrics.get(
                    "binned_height_error_median_to_candidate_ratio")
                gradient_windows = metrics.get("gradient_subwindows_passed")
                direct_windows = metrics.get("direct_subwindows_passed")
                subwindow_total = len(metrics.get("subwindows", []))
                details = result.get("reason", "No decision reason recorded")
                selection = result.get("selection_provenance")
                if selection:
                    details = (
                        f"cleaned mask {int(selection['selected_point_count']):,} "
                        f"points / {int(selection['cleanup_step_count'])} step(s); "
                        f"{details}")
                if primary is not None and margin is not None:
                    details = (
                        f"unique score {float(primary):.3f}; margin "
                        f"{float(margin):.3f}; {details}")
                if distance_error is not None:
                    details = (
                        f"distance error {float(distance_error):.3f} mm"
                        + (f" ({float(distance_contrast):.1f}x contrast)"
                           if distance_contrast is not None else "")
                        + f"; {details}")
                if (gradient_windows is not None and direct_windows is not None
                        and subwindow_total):
                    details = (
                        f"windows gradient {int(gradient_windows)}/"
                        f"{subwindow_total}, direct {int(direct_windows)}/"
                        f"{subwindow_total}; {details}")
                size = (
                    f"{int(period_profiles):,} / {float(period_seconds):.2f} s"
                    if period_profiles is not None and period_seconds is not None
                    else "no candidate")
                item = self.results.insert(
                    parent,
                    "end",
                    text=(
                        f"One revolution: {float(period_seconds):.2f} s"
                        if accepted and period_seconds is not None
                        else f"Rejected overlap candidate: "
                        f"{float(period_seconds):.2f} s"
                        if period_seconds is not None else "Rejected overlap"),
                    values=(
                        "Overlap result",
                        "accepted" if accepted else "rejected",
                        size,
                        details,
                    ),
                )
                self.item_records[item] = {
                    "kind": "overlap",
                    "path": path,
                    "session": directory,
                    "accepted": accepted,
                }
                self._add_reconstruction_collection(item, path, directory)
                self._add_cylinder_validation_collection(item, path, directory)
            except Exception as error:
                self._append_log(f"Could not load overlap result {path}: {error}")

    def _add_reconstruction_collection(
            self, parent: str, overlap: Path, session: Path) -> None:
        candidates = [
            path for path in overlap.iterdir()
            if path.is_dir() and (path / "reconstruction_metadata.json").is_file()
        ]
        for path in sorted(candidates, key=lambda value: value.stat().st_mtime):
            try:
                with (path / "reconstruction_metadata.json").open(
                        "r", encoding="utf-8") as handle:
                    metadata = json.load(handle)
                volume = metadata.get("volume", {})
                volume_ml = volume.get("provisional_volume_ml")
                axis = metadata.get("configuration", {}).get("axis_coordinate_mm")
                calibration = metadata.get("calibration_status", "provisional")
                mounting = metadata.get("configuration", {}).get(
                    "scanner_tilt_degrees", 0.0)
                direction = metadata.get("configuration", {}).get(
                    "rotation_direction", "clockwise")
                stale_calibration = physical_calibration_freshness(
                    metadata.get("configuration", {}))
                if stale_calibration is not None:
                    calibration = "superseded_calibration"
                details = (
                    f"{direction} from above; tilt {float(mounting):+g}°; "
                    + (f"axis {float(axis):.3f} mm; " if axis is not None else
                       "zero-shift assumption; ")
                    + (f"volume {float(volume_ml):.3f} mL; "
                       if volume_ml is not None else "volume unavailable; ")
                    + (stale_calibration or "not fully alignment-calibrated"))
                cloud_candidates = sorted(path.glob("rotational_cloud*.ply"))
                cloud = cloud_candidates[-1] if cloud_candidates else None
                item = self.results.insert(
                    parent, "end",
                    text=metadata.get("display_name") or "Rotational 3D reconstruction",
                    values=(
                        "3D reconstruction",
                        calibration,
                        f"{int(metadata.get('point_count', 0)):,}",
                        details,
                    ),
                    open=True,
                )
                self.item_records[item] = {
                    "kind": "reconstruction",
                    "path": path,
                    "session": session,
                    "overlap": overlap,
                    "cloud": cloud,
                }
                self._add_cloud_collection(item, path, session)
            except Exception as error:
                self._append_log(f"Could not load 3D reconstruction {path}: {error}")

    def _add_cylinder_validation_collection(
            self, parent: str, overlap: Path, session: Path) -> None:
        candidates = [
            path for path in overlap.iterdir()
            if path.is_dir() and (path / "cylinder_offset_metadata.json").is_file()
        ]
        for path in sorted(candidates, key=lambda value: value.stat().st_mtime):
            try:
                with (path / "cylinder_offset_metadata.json").open(
                        "r", encoding="utf-8") as handle:
                    metadata = json.load(handle)
                fit = metadata.get("eccentricity_fit", metadata.get("fit", {}))
                volume = metadata.get("volume", {})
                direction = metadata.get("turntable_rotation", {}).get(
                    "direction", "clockwise")
                cloud_metadata = metadata.get("cloud") or {}
                cloud_path = path / "recentered_measured_cylinder.ply"
                item = self.results.insert(
                    parent, "end",
                    text=metadata.get("display_name") or "Known-cylinder validation",
                    values=(
                        "Cylinder-only check",
                        "product-specific",
                        f"{int(cloud_metadata.get('point_count', 0)):,}",
                        f"{direction} from above; "
                        f"axis {float(fit.get('axis_coordinate_mm', 0)):.3f} mm; "
                        f"eccentricity {float(fit.get('eccentricity_mm', 0)):.3f} mm; "
                        f"volume {float(volume.get('measured_robust_volume_ml', 0)):.3f} mL",
                    ),
                )
                self.item_records[item] = {
                    "kind": "cylinder_validation",
                    "path": path,
                    "session": session,
                    "overlap": overlap,
                    "cloud": cloud_path if cloud_path.is_file() else None,
                }
            except Exception as error:
                self._append_log(f"Could not load cylinder validation {path}: {error}")

    def _add_cloud_collection(
            self, root_item: str, directory: Path, session: Path | None) -> None:
        item_by_filename: dict[str, str] = {}
        for path in self._point_cloud_files(directory):
            parent = root_item
            try:
                with path.with_suffix(".json").open("r", encoding="utf-8") as handle:
                    sidecar = json.load(handle)
                parent_name = sidecar.get("cleanup_source_export")
                if parent_name in item_by_filename:
                    parent = item_by_filename[parent_name]
            except Exception:
                pass
            cloud_item = self._add_cloud(parent, path, session)
            if cloud_item is not None:
                item_by_filename[path.name] = cloud_item

    def _add_cloud(
            self, parent: str, path: Path, session: Path | None) -> str | None:
        try:
            with path.with_suffix(".json").open("r", encoding="utf-8") as handle:
                sidecar = json.load(handle)
            history = sidecar.get("cleanup_history", [])
            kind_value = sidecar.get("kind", "")
            if history:
                type_label = "Cleaned cloud"
            elif kind_value == "imported_point_cloud":
                type_label = "Imported cloud"
            elif kind_value == "rotational_point_cloud":
                type_label = "Rotational cloud"
            else:
                type_label = "Flat cloud"
            status = f"{len(history)} cleanup step{'s' if len(history) != 1 else ''}"
            if not history:
                status = "source"
            details = self._history_summary(history)
            if kind_value == "imported_point_cloud" and not history:
                details = f"Imported from {sidecar.get('source_file', 'external file')}"
            elif kind_value == "rotational_point_cloud" and not history:
                details = (
                    f"3D object frame; {sidecar.get('calibration_status', 'provisional')}")
            labels = {
                "box_crop": "box crop",
                "statistical_outlier_removal": "statistical cleanup",
                "radius_outlier_removal": "radius cleanup",
                "keep_largest_component": "largest component",
            }
            if sidecar.get("display_name"):
                display_name = sidecar["display_name"]
            elif history:
                chain = " -> ".join(
                    labels.get(step.get("operation"), step.get("operation", "cleanup"))
                    for step in history)
                display_name = f"Cleaned: {chain}"
            elif kind_value == "imported_point_cloud":
                source_name = Path(sidecar.get("source_file", path.name)).name
                display_name = f"Imported: {source_name}"
            elif kind_value == "rotational_point_cloud":
                display_name = "Rotational 3D cloud"
            else:
                display_name = "Flat cloud"
            details = f"File: {path.name}; {details}"
            item = self.results.insert(
                parent,
                "end",
                text=display_name,
                values=(
                    type_label,
                    status,
                    f"{int(sidecar.get('point_count', 0)):,}",
                    details,
                ),
            )
            self.item_records[item] = {
                "kind": "cloud", "path": path, "session": session,
                "history": history,
                "reconstruction": sidecar.get("source_reconstruction"),
            }
            return item
        except Exception as error:
            self._append_log(f"Could not load point cloud {path}: {error}")
            return None

    @staticmethod
    def _history_summary(history: list[dict[str, Any]]) -> str:
        if not history:
            return "Original full-resolution point cloud"
        labels = {
            "box_crop": "box crop",
            "statistical_outlier_removal": "statistical cleanup",
            "radius_outlier_removal": "radius cleanup",
            "keep_largest_component": "largest component",
        }
        steps = []
        for index, entry in enumerate(history, 1):
            name = labels.get(entry.get("operation"), entry.get("operation", "cleanup"))
            before = entry.get("input_points", "?")
            after = entry.get("output_points", "?")
            steps.append(f"{index}. {name} ({before:,}->{after:,})"
                         if isinstance(before, int) and isinstance(after, int)
                         else f"{index}. {name} ({before}->{after})")
        return "; ".join(steps)

    def _selected_record(self) -> dict[str, Any] | None:
        selection = self.results.selection()
        if not selection:
            messagebox.showinfo(
                "Select an item", "Select a session or derived result first.")
            return None
        return self.item_records.get(selection[0])

    def _selected_session(self) -> Path | None:
        record = self._selected_record()
        if record is None:
            return None
        session = record.get("session")
        if session is None:
            messagebox.showinfo(
                "Raw session required", "This action requires a raw scan session.")
            return None
        return Path(session)

    def _selected_cloud(self) -> Path | None:
        record = self._selected_record()
        if record is None:
            return None
        if record["kind"] == "cloud":
            return Path(record["path"])
        if record["kind"] in ("reconstruction", "cylinder_validation"):
            cloud = record.get("cloud")
            if cloud is None or not Path(cloud).is_file():
                messagebox.showinfo(
                    "No 3D cloud",
                    "This result contains diagnostics only; rebuild it with full PLY output.")
                return None
            return Path(cloud)
        return self._latest_point_cloud(Path(record["path"]))

    @staticmethod
    def _point_cloud_files(directory: Path) -> list[Path]:
        files = [
            path for path in directory.iterdir()
            if path.is_file()
            and path.suffix.lower() in (".ply", ".pcd")
            and path.with_suffix(".json").is_file()
        ]
        return sorted(files, key=lambda path: path.stat().st_mtime)

    def _latest_point_cloud(self, directory: Path) -> Path | None:
        files = self._point_cloud_files(directory)
        if not files:
            messagebox.showinfo(
                "No flat point cloud",
                "Build the selected session's flat point cloud first.")
            return None
        return files[-1]

    @staticmethod
    def _unique_overlap_directory(directory: Path) -> Path:
        base = directory / "phase3_overlap"
        candidate = base
        suffix = 1
        while candidate.exists():
            candidate = directory / f"{base.name}_{suffix}"
            suffix += 1
        return candidate

    @staticmethod
    def _overlap_worker_result(
            arguments: list[str], output_directory: Path) -> dict[str, Any]:
        completed = subprocess.run(
            [sys.executable, str(SCRIPT_DIR / "phase3_overlap.py"), *arguments],
            cwd=str(SCRIPT_DIR),
            capture_output=True,
            text=True,
        )
        result_path = output_directory / "overlap_result.json"
        if completed.returncode not in (0, 2) or not result_path.is_file():
            detail = completed.stderr.strip() or completed.stdout.strip()
            raise RuntimeError(detail or "overlap worker failed without a result")
        with result_path.open("r", encoding="utf-8") as handle:
            result = json.load(handle)
        if not isinstance(result.get("accepted"), bool):
            raise RuntimeError("overlap worker returned an invalid decision")
        return result

    def _detect_overlap(self) -> None:
        record = self._selected_record()
        if record is None:
            return
        directory = self._selected_session()
        if directory is None:
            return
        selection_cloud: Path | None = None
        selection_description: str | None = None
        if record.get("kind") == "cloud":
            selection_cloud = Path(record["path"])
            try:
                with selection_cloud.with_suffix(".json").open(
                        "r", encoding="utf-8") as handle:
                    sidecar = json.load(handle)
                if sidecar.get("kind") != "flat_unwrapped_point_cloud":
                    raise ValueError(
                        "Only a flat/unwrapped cloud created from this raw scan can "
                        "select overlap samples. Imported or rotational 3D clouds "
                        "do not preserve the required raw profile/pixel mapping.")
                cleanup_steps = len(sidecar.get("cleanup_history", []))
                selection_description = (
                    f"{selection_cloud.name} ({cleanup_steps} cleanup step"
                    f"{'s' if cleanup_steps != 1 else ''})")
            except Exception as error:
                messagebox.showerror("Invalid overlap selection cloud", str(error))
                return
        try:
            with (directory / "metadata.json").open("r", encoding="utf-8") as handle:
                metadata = json.load(handle)
            if not metadata.get("complete", False):
                messagebox.showerror(
                    "Incomplete session",
                    "Automatic overlap detection requires a complete raw session.")
                return
        except Exception as error:
            messagebox.showerror("Cannot read session", str(error))
            return
        OverlapDialog(
            self,
            lambda config: self._start_overlap_detection(
                directory, config, selection_cloud),
            selection_description=selection_description,
        )

    def _start_overlap_detection(
            self,
            directory: Path,
            config: OverlapConfig,
            selection_cloud: Path | None = None) -> None:
        output = self._unique_overlap_directory(directory)

        def work() -> None:
            try:
                self._queue_log(
                    f"Searching {directory.name} offline for one revolution in "
                    f"{config.minimum_period_seconds:.2f}-"
                    f"{config.maximum_period_seconds:.2f} seconds"
                    + (f" using {selection_cloud.name}" if selection_cloud else ""))
                arguments = [
                    str(directory),
                    "--minimum-period", str(config.minimum_period_seconds),
                    "--maximum-period", str(config.maximum_period_seconds),
                    "--reference-window", str(config.reference_window_profiles),
                    "--output", str(output),
                ]
                if selection_cloud is not None:
                    arguments.extend([
                        "--selection-cloud", str(selection_cloud),
                    ])
                if config.roi_start_x is not None:
                    arguments.extend([
                        "--roi-start", str(config.roi_start_x),
                        "--roi-stop", str(config.roi_stop_x_exclusive),
                    ])
                result = self._overlap_worker_result(arguments, output)
                self.events.put(("overlap", {
                    "output": output,
                    "result": result,
                }))
            except Exception as error:
                self.events.put(("error", f"Overlap detection failed: {error}"))
            finally:
                self.events.put(("idle", None))

        self.status_var.set("Processing...")
        self._launch(work)

    def _handle_overlap_result(self, payload: dict[str, Any]) -> None:
        output = Path(payload["output"])
        result = payload["result"]
        self._load_existing_sessions()
        self._select_path(output)
        accepted = bool(result["accepted"])
        period_profiles = result.get("period_profiles")
        period_seconds = result.get("period_seconds")
        candidate = (
            f"{int(period_profiles):,} profiles / {float(period_seconds):.2f} seconds"
            if period_profiles is not None and period_seconds is not None
            else "no usable candidate")
        metrics = result.get("metrics", {})
        distance_error = metrics.get(
            "binned_height_median_absolute_error_mm")
        distance_contrast = metrics.get(
            "binned_height_error_median_to_candidate_ratio")
        detail = metrics.get("detailed_best_shift", {})
        full_height_error = detail.get("height_median_absolute_error_mm")
        full_height_p95 = detail.get("height_p95_absolute_error_mm")
        gradient_windows = metrics.get("gradient_subwindows_passed")
        direct_windows = metrics.get("direct_subwindows_passed")
        subwindow_total = len(metrics.get("subwindows", []))
        distance_text = (
            f"\nDistance-period error: {float(distance_error):.3f} mm"
            + (f" ({float(distance_contrast):.1f}x better than typical candidates)"
               if distance_contrast is not None else "")
            + (f"\nFull-resolution distance error: median "
               f"{float(full_height_error):.3f} mm"
               if full_height_error is not None else "")
            + (f", P95 {float(full_height_p95):.3f} mm"
               if full_height_p95 is not None else "")
            if distance_error is not None else "")
        window_text = (
            f"\nAdjacent windows: gradient {int(gradient_windows)}/"
            f"{subwindow_total}; direct raw colour+distance "
            f"{int(direct_windows)}/{subwindow_total}"
            if (gradient_windows is not None and direct_windows is not None
                and subwindow_total) else "")
        self._append_log(
            f"Overlap {'accepted' if accepted else 'rejected'}: {candidate}; "
            f"{result['reason']}")
        review = output / "overlap_review.png"
        if review.is_file():
            try:
                os.startfile(review)  # type: ignore[attr-defined]
            except OSError as error:
                self._append_log(f"Could not open overlap review automatically: {error}")
        message = (
            f"Decision: {'ACCEPTED' if accepted else 'REJECTED'}\n"
            f"Candidate: {candidate}{distance_text}{window_text}\n\n"
            f"{result['reason']}\n\n"
            f"The visual review was saved to:\n{review}"
        )
        selection = result.get("selection_provenance")
        if selection:
            message += (
                f"\n\nCleaned-cloud mask: "
                f"{int(selection['selected_point_count']):,} retained samples "
                f"({100.0 * float(selection['selected_fraction_of_raw_valid']):.2f}% "
                "of raw-valid points). Raw height and luminance were used for "
                "the actual comparisons and saved revolution.")
        if accepted:
            messagebox.showinfo("One revolution detected", message)
        else:
            messagebox.showwarning(
                "Overlap candidate rejected",
                message + "\n\nNo one-revolution file was created.")

    def _selected_overlap_directory(self) -> Path | None:
        record = self._selected_record()
        if record is None:
            return None
        if record["kind"] == "overlap":
            return Path(record["path"])
        if record.get("overlap"):
            return Path(record["overlap"])
        session = record.get("session")
        if session is None:
            messagebox.showinfo(
                "No overlap result", "Select a raw session or overlap result first.")
            return None
        candidates = [
            path for path in Path(session).iterdir()
            if path.is_dir() and (path / "overlap_result.json").is_file()
        ]
        if not candidates:
            messagebox.showinfo(
                "No overlap result", "Run Detect overlap on this session first.")
            return None
        accepted = []
        for candidate in candidates:
            try:
                with (candidate / "overlap_result.json").open(
                        "r", encoding="utf-8") as handle:
                    if json.load(handle).get("accepted"):
                        accepted.append(candidate)
            except Exception:
                continue
        return max(accepted or candidates, key=lambda value: value.stat().st_mtime)

    def _review_overlap(self) -> None:
        directory = self._selected_overlap_directory()
        if directory is None:
            return
        review = directory / "overlap_review.png"
        if not review.is_file():
            messagebox.showerror(
                "Review unavailable", f"Missing visual review: {review}")
            return
        try:
            os.startfile(review)  # type: ignore[attr-defined]
            self._append_log(f"Opened overlap review {review}")
        except OSError as error:
            messagebox.showerror("Review failed", str(error))

    @staticmethod
    def _unique_reconstruction_directory(overlap: Path) -> Path:
        base = overlap / "phase4_reconstruction"
        candidate = base
        suffix = 1
        while candidate.exists():
            candidate = overlap / f"{base.name}_{suffix}"
            suffix += 1
        return candidate

    @staticmethod
    def _reconstruction_worker_result(arguments: list[str]) -> dict[str, Any]:
        completed = subprocess.run(
            [sys.executable, str(SCRIPT_DIR / "phase4_reconstruct.py"), *arguments],
            cwd=str(SCRIPT_DIR), capture_output=True, text=True)
        result: dict[str, Any] | None = None
        for line in reversed(completed.stdout.splitlines()):
            try:
                candidate = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(candidate, dict) and candidate.get("ok") is True:
                result = candidate
                break
        if completed.returncode != 0 or result is None:
            detail = completed.stderr.strip() or completed.stdout.strip()
            raise RuntimeError(detail or "reconstruction worker failed without a result")
        output = Path(result["output"])
        if not (output / "reconstruction_metadata.json").is_file():
            raise RuntimeError("reconstruction worker did not create metadata")
        return result

    def _accepted_overlap_for_reconstruction(self) -> Path | None:
        overlap = self._selected_overlap_directory()
        if overlap is None:
            return None
        try:
            with (overlap / "overlap_result.json").open(
                    "r", encoding="utf-8") as handle:
                decision = json.load(handle)
            if not decision.get("accepted") or not (
                    overlap / "one_revolution.npz").is_file():
                messagebox.showerror(
                    "Accepted revolution required",
                    "Select an accepted overlap result containing one_revolution.npz.")
                return None
        except Exception as error:
            messagebox.showerror("Cannot inspect overlap result", str(error))
            return None
        return overlap

    def _build_reconstruction(self) -> None:
        overlap = self._accepted_overlap_for_reconstruction()
        if overlap is None:
            return
        record = self._selected_record()
        session = Path(record["session"]) if record and record.get("session") else None
        default_mounting = self.mounting_var.get()
        default_rotation_direction = self.rotation_direction_var.get()
        # Never borrow the acquisition form's current value for an older scan.
        # A physical distance is safe to preselect only when that scan recorded it.
        default_distance = ""
        default_roi = (0, 3200)
        profile_x_start_mm = -120.0
        profile_x_pitch_mm = 0.075
        profile_x_points = 3200
        try:
            with (overlap / "overlap_result.json").open(
                    "r", encoding="utf-8") as handle:
                overlap_result = json.load(handle)
            default_roi = (
                int(overlap_result.get("roi_start_x", 0)),
                int(overlap_result.get("roi_stop_x_exclusive", 3200)),
            )
        except Exception:
            pass
        if session is not None:
            try:
                with (session / "metadata.json").open("r", encoding="utf-8") as handle:
                    metadata = json.load(handle)
                recorded_mounting = metadata.get("scanner_mounting", {}).get("preset")
                if recorded_mounting in MOUNTING_PRESETS:
                    default_mounting = recorded_mounting
                recorded_rotation = metadata.get("turntable_rotation", {})
                recorded_rotation_label = recorded_rotation.get("operator_selection")
                if recorded_rotation_label in ROTATION_DIRECTIONS:
                    default_rotation_direction = recorded_rotation_label
                else:
                    recorded_rotation_value = recorded_rotation.get("direction")
                    default_rotation_direction = next(
                        (
                            label for label, value in ROTATION_DIRECTIONS.items()
                            if value == recorded_rotation_value
                        ),
                        default_rotation_direction,
                    )
                recorded_distance = metadata.get(
                    "physical_sensor_to_turntable_center_distance", {}).get(
                        "distance_mm")
                if recorded_distance is None:
                    recorded_distance = metadata.get(
                        "estimated_sensor_to_turntable_center_distance_mm")
                if recorded_distance is not None:
                    default_distance = f"{float(recorded_distance):.9g}"
                profile = metadata.get("profile_metadata", {})
                profile_x_start_mm = float(
                    profile.get("x_start_mm", profile_x_start_mm))
                profile_x_pitch_mm = float(
                    profile.get("x_pitch_mm", profile_x_pitch_mm))
                profile_x_points = int(
                    profile.get("x_points", profile_x_points))
            except Exception:
                pass
        ReconstructionDialog(
            self,
            lambda request: self._start_reconstruction(overlap, request),
            default_mounting=default_mounting,
            default_rotation_direction=default_rotation_direction,
            default_sensor_distance=default_distance,
            default_roi=default_roi,
            profile_x_start_mm=profile_x_start_mm,
            profile_x_pitch_mm=profile_x_pitch_mm,
            profile_x_points=profile_x_points,
        )

    def _start_reconstruction(
            self, overlap: Path, request: dict[str, Any]) -> None:
        output = self._unique_reconstruction_directory(overlap)

        def work() -> None:
            try:
                target_mounting = mounting_parameters(request["mounting"])
                arguments = [
                    str(overlap),
                    "--output-directory", str(output),
                    "--scanner-tilt-degrees",
                    str(target_mounting["scanner_tilt_degrees"]),
                    "--mounting-preset", request["mounting"],
                    "--rotation-direction", request["rotation_direction"],
                    "--axis-height-sign", str(target_mounting["axis_height_sign"]),
                    "--minimum-slice-coverage",
                    str(request["minimum_slice_coverage"]),
                ]
                if request["axis_coordinate_mm"] is not None:
                    arguments.extend([
                        "--axis-coordinate-mm", str(request["axis_coordinate_mm"]),
                    ])
                if request["physical_axis_calibration"] is not None:
                    arguments.extend([
                        "--physical-axis-calibration",
                        request["physical_axis_calibration"],
                    ])
                if request["reference_session"] is not None:
                    reference_mounting = mounting_parameters(
                        request["reference_mounting"])
                    arguments.extend([
                        "--axis-reference-session", request["reference_session"],
                        "--axis-reference-diameter-mm",
                        str(request["reference_diameter_mm"]),
                        "--axis-reference-tilt-degrees",
                        str(reference_mounting["scanner_tilt_degrees"]),
                        "--axis-reference-mounting-preset",
                        request["reference_mounting"],
                    ])
                if request["estimated_sensor_axis_distance_mm"] is not None:
                    arguments.extend([
                        "--estimated-sensor-axis-distance-mm",
                        str(request["estimated_sensor_axis_distance_mm"]),
                    ])
                if request["validation_radius_mm"] is not None:
                    arguments.extend([
                        "--validation-reference-radius-mm",
                        str(request["validation_radius_mm"]),
                    ])
                if request["roi_start_x"] is not None:
                    arguments.extend([
                        "--roi-start", str(request["roi_start_x"]),
                        "--roi-stop", str(request["roi_stop_x_exclusive"]),
                    ])
                if not request["write_cloud"]:
                    arguments.append("--skip-cloud")
                self._queue_log(
                    f"Building rotational 3D reconstruction from {overlap.name}; "
                    f"mounting {request['mounting']}; rotation "
                    f"{request['rotation_direction']} viewed from above; axis method "
                    f"{request['axis_method']}")
                result = self._reconstruction_worker_result(arguments)
                self.events.put(("reconstruction", {
                    "result": result,
                    "open_review": request["open_review"],
                }))
            except Exception as error:
                self.events.put(("error", f"3D reconstruction failed: {error}"))
            finally:
                self.events.put(("idle", None))

        self.status_var.set("Processing...")
        self._launch(work)

    def _handle_reconstruction_result(self, payload: dict[str, Any]) -> None:
        result = payload["result"]
        output = Path(result["output"])
        self._load_existing_sessions()
        self._select_path(output)
        volume = result.get("volume_ml")
        volume_text = "unavailable" if volume is None else f"{float(volume):.3f} mL"
        axis = result.get("axis_coordinate_mm")
        axis_text = "zero-shift assumption" if axis is None else f"{float(axis):.3f} mm"
        direction = result.get("rotation_direction", "clockwise")
        self._append_log(
            f"Created {output.name}: {int(result['point_count']):,} points; "
            f"{direction} viewed from above; axis {axis_text}; "
            f"provisional volume {volume_text}")
        review = Path(result["review"])
        if payload.get("open_review") and review.is_file():
            try:
                os.startfile(review)  # type: ignore[attr-defined]
            except OSError as error:
                self._append_log(f"Could not open reconstruction review: {error}")
        messagebox.showinfo(
            "3D reconstruction complete",
            f"Turntable: {direction} viewed from above\n"
            f"Axis treatment: {axis_text}\n"
            f"Provisional volume: {volume_text}\n"
            f"Eligible height slices: {float(result['eligible_slice_percent']):.2f}%\n"
            f"Points: {int(result['point_count']):,}\n\n"
            "The result remains provisional until full machine alignment is calibrated.\n\n"
            f"Artifacts: {output}")

    def _selected_reconstruction_directory(self) -> Path | None:
        record = self._selected_record()
        if record is None:
            return None
        if record["kind"] in ("reconstruction", "cylinder_validation"):
            return Path(record["path"])
        if record["kind"] == "cloud" and record.get("reconstruction"):
            candidate = Path(record["reconstruction"])
            if candidate.is_dir():
                return candidate
        overlap = self._selected_overlap_directory()
        if overlap is None:
            return None
        candidates = [
            path for path in overlap.iterdir()
            if path.is_dir() and (
                (path / "reconstruction_metadata.json").is_file()
                or (path / "cylinder_offset_metadata.json").is_file())
        ]
        if not candidates:
            messagebox.showinfo(
                "No 3D reconstruction",
                "Build a rotational 3D reconstruction from an accepted overlap first.")
            return None
        return max(candidates, key=lambda value: value.stat().st_mtime)

    def _review_reconstruction(self) -> None:
        directory = self._selected_reconstruction_directory()
        if directory is None:
            return
        review = directory / (
            "cylinder_offset_review.png"
            if (directory / "cylinder_offset_metadata.json").is_file()
            else "reconstruction_review.png")
        if not review.is_file():
            messagebox.showerror("Review unavailable", f"Missing review: {review}")
            return
        try:
            os.startfile(review)  # type: ignore[attr-defined]
            self._append_log(f"Opened 3D review {review}")
        except OSError as error:
            messagebox.showerror("Review failed", str(error))

    def _preview_reconstruction(self) -> None:
        directory = self._selected_reconstruction_directory()
        if directory is None:
            return
        clouds = sorted(directory.glob("rotational_cloud*.ply"))
        cylinder_cloud = directory / "recentered_measured_cylinder.ply"
        if cylinder_cloud.is_file():
            clouds.append(cylinder_cloud)
        if not clouds:
            messagebox.showinfo(
                "No 3D cloud", "This result was created without full PLY output.")
            return
        try:
            subprocess.Popen([
                sys.executable, str(SCRIPT_DIR / "pointcloud_preview.py"),
                str(clouds[-1]), "--max-points", "1000000", "--point-size", "2.0",
            ], cwd=str(SCRIPT_DIR))
            self._append_log(f"Opened 3D cloud preview for {clouds[-1].name}")
        except Exception as error:
            messagebox.showerror("3D preview failed", str(error))

    def _reconstruction_details(self) -> None:
        directory = self._selected_reconstruction_directory()
        if directory is None:
            return
        metadata_path = directory / "reconstruction_metadata.json"
        cylinder = False
        if not metadata_path.is_file():
            metadata_path = directory / "cylinder_offset_metadata.json"
            cylinder = True
        try:
            with metadata_path.open("r", encoding="utf-8") as handle:
                metadata = json.load(handle)
            if cylinder:
                fit = metadata.get("eccentricity_fit", metadata.get("fit"))
                if fit is None:
                    raise ValueError("cylinder validation metadata has no fit")
                volume = metadata["volume"]
                direction = metadata.get("turntable_rotation", {}).get(
                    "direction", "clockwise")
                text = (
                    "Known-cylinder validation (not valid for arbitrary products)\n\n"
                    f"Turntable: {direction} viewed from above\n"
                    f"Axis coordinate: {fit['axis_coordinate_mm']:.3f} mm\n"
                    f"Cylinder centre: ({fit['center_x_mm']:.3f}, "
                    f"{fit['center_y_mm']:.3f}) mm\n"
                    f"Eccentricity: {fit['eccentricity_mm']:.3f} mm\n"
                    f"Axis clearance: {fit['axis_clearance_mm']:.3f} mm\n"
                    f"Measured volume: {volume['measured_robust_volume_ml']:.3f} mL")
            else:
                config = metadata["configuration"]
                volume = metadata["volume"]
                seam = metadata["seam_metrics"]
                axis = config.get("axis_coordinate_mm")
                physical = config.get("estimated_sensor_to_axis_distance_mm")
                physical_calibration = config.get("physical_axis_calibration")
                stale_calibration = physical_calibration_freshness(config)
                if physical_calibration:
                    geometry_validation = physical_calibration.get(
                        "geometry_settings_validation", {})
                    geometry_status = geometry_validation.get(
                        "status", "not available")
                    physical_calibration_text = (
                        f"\nPhysical calibration: "
                        f"{physical_calibration['calibration_id']}\n"
                        f"Housing/processed-origin offset: "
                        f"{physical_calibration['housing_to_processed_origin_offset_mm']:.3f} mm\n"
                        "Physical distance used for geometry: yes\n"
                        f"Coordinate-frame settings: {geometry_status}"
                        + (f"\nCalibration warning: {stale_calibration}"
                           if stale_calibration is not None else ""))
                else:
                    physical_calibration_text = (
                        "\nPhysical distance used for geometry: no")
                text = (
                    f"Status: {metadata['calibration_status']}\n"
                    f"Trusted metric volume: {metadata['trusted_metric_volume']}\n"
                    f"Turntable: {config.get('rotation_direction', 'clockwise')} "
                    "viewed from above\n"
                    f"Mounting tilt: {config['scanner_tilt_degrees']:+g}°\n"
                    f"Processed axis coordinate: "
                    f"{axis if axis is not None else 'not supplied'} mm\n"
                    f"Measured housing-to-centre distance: "
                    f"{physical if physical is not None else 'not supplied'} mm "
                    f"{physical_calibration_text}\n\n"
                    f"Provisional volume: {volume['provisional_volume_ml']} mL\n"
                    f"Eligible slices: {volume['eligible_slice_percent']:.2f}%\n"
                    f"Integrated height: {volume['integrated_height_mm']:.3f} mm\n"
                    f"Closing seam median: "
                    f"{seam['closing_edge_distance_median_mm']} mm\n\n"
                    f"Warning: {volume['warning']}")
            messagebox.showinfo("3D reconstruction details", text)
        except Exception as error:
            messagebox.showerror("Cannot read reconstruction", str(error))

    @staticmethod
    def _worker_result(arguments: list[str]) -> dict[str, Any]:
        completed = subprocess.run(
            [
                sys.executable,
                str(SCRIPT_DIR / "pointcloud_worker.py"),
                *arguments,
            ],
            cwd=str(SCRIPT_DIR),
            capture_output=True,
            text=True,
        )
        result: dict[str, Any] | None = None
        for line in reversed(completed.stdout.splitlines()):
            try:
                candidate = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(candidate, dict) and "ok" in candidate:
                result = candidate
                break
        if completed.returncode != 0 or not result or not result.get("ok"):
            detail = result.get("error") if result else completed.stderr.strip()
            raise RuntimeError(detail or "point-cloud worker failed without a message")
        return result

    @staticmethod
    def _unique_cloud_path(directory: Path, stem: str, extension: str = ".ply") -> Path:
        candidate = directory / f"{stem}{extension}"
        suffix = 1
        while candidate.exists() or candidate.with_suffix(".json").exists():
            candidate = directory / f"{stem}_{suffix}{extension}"
            suffix += 1
        return candidate

    def _preview(self) -> None:
        directory = self._selected_session()
        if directory is None:
            return
        try:
            output = render_session(directory)
            os.startfile(output)  # type: ignore[attr-defined]
        except Exception as error:
            messagebox.showerror("Preview failed", str(error))

    def _export_raw(self) -> None:
        directory = self._selected_session()
        if directory is None:
            return
        destination_root = filedialog.askdirectory(title="Export raw session copy")
        if not destination_root:
            return
        destination = Path(destination_root) / directory.name
        if destination.exists():
            messagebox.showerror("Export failed", f"Destination already exists: {destination}")
            return
        try:
            shutil.copytree(directory, destination)
            messagebox.showinfo("Export complete", f"Copied raw session to {destination}")
        except Exception as error:
            messagebox.showerror("Export failed", str(error))

    def _build_flat_cloud(self) -> None:
        directory = self._selected_session()
        if directory is None:
            return
        try:
            with (directory / "metadata.json").open("r", encoding="utf-8") as handle:
                metadata = json.load(handle)
            if not metadata.get("complete", False):
                messagebox.showerror(
                    "Incomplete session",
                    "Only complete raw sessions are converted by the GUI.")
                return
        except Exception as error:
            messagebox.showerror("Cannot read session", str(error))
            return
        base_clouds = []
        for path in self._point_cloud_files(directory):
            try:
                with path.with_suffix(".json").open("r", encoding="utf-8") as handle:
                    sidecar = json.load(handle)
                if not sidecar.get("cleanup_history"):
                    base_clouds.append(path)
            except Exception:
                continue
        if base_clouds and not messagebox.askyesno(
                "Build another flat cloud",
                "A base flat cloud already exists. Build another full-resolution copy?"):
            return

        def work() -> None:
            try:
                output = self._unique_cloud_path(directory, "flat_cloud")
                self._queue_log(
                    f"Building {directory.name} in an isolated point-cloud process")
                result = self._worker_result([
                    "build", str(directory), str(output)])
                self.events.put((
                    "cloud",
                    f"Built and verified {int(result['point_count']):,} points: "
                    f"{output.name}"))
            except Exception as error:
                self.events.put(("error", f"Point-cloud build failed: {error}"))
            finally:
                self.events.put(("idle", None))

        self.status_var.set("Processing...")
        self._launch(work)

    def _preview_flat_cloud(self) -> None:
        path = self._selected_cloud()
        if path is None:
            return
        try:
            subprocess.Popen(
                [sys.executable, str(SCRIPT_DIR / "pointcloud_preview.py"), str(path)],
                cwd=str(SCRIPT_DIR),
            )
            self._append_log(
                f"Opened display-only preview for {path.name} (max 300,000 points)")
        except Exception as error:
            messagebox.showerror("Point-cloud preview failed", str(error))

    def _cleanup_flat_cloud(self) -> None:
        source = self._selected_cloud()
        if source is None:
            return
        try:
            with source.with_suffix(".json").open("r", encoding="utf-8") as handle:
                sidecar = json.load(handle)
            bounds = sidecar.get("bounds", {})
        except Exception as error:
            messagebox.showerror("Cannot inspect point cloud", str(error))
            return
        CleanupDialog(
            self,
            source,
            bounds,
            lambda operation: self._start_cleanup(source, operation),
        )

    def _start_cleanup(
            self,
            source: Path,
            operation: dict[str, Any]) -> None:
        def work() -> None:
            try:
                self._queue_log(
                    f"Applying {operation['kind']} to {source.name} in an isolated process")
                output = self._unique_cloud_path(
                    source.parent, f"{source.stem}_cleaned")
                result = self._worker_result([
                    "cleanup",
                    str(source),
                    str(output),
                    json.dumps(operation, separators=(",", ":")),
                ])
                self.events.put((
                    "cloud",
                    f"Created {output.name}: {int(result['input_points']):,} -> "
                    f"{int(result['point_count']):,} points; "
                    f"history now has {int(result['history_count'])} step(s)"))
            except Exception as error:
                self.events.put(("error", f"Point-cloud cleanup failed: {error}"))
            finally:
                self.events.put(("idle", None))

        self.status_var.set("Processing...")
        self._launch(work)

    def _undo_cleanup(self) -> None:
        record = self._selected_record()
        if record is None:
            return
        latest: Path | None = None
        if record["kind"] == "cloud" and record.get("history"):
            latest = Path(record["path"])
        elif record["kind"] == "session":
            derived = []
            for path in self._point_cloud_files(Path(record["path"])):
                try:
                    with path.with_suffix(".json").open("r", encoding="utf-8") as handle:
                        sidecar = json.load(handle)
                    if sidecar.get("cleanup_history"):
                        derived.append(path)
                except Exception:
                    continue
            if derived:
                latest = max(derived, key=lambda path: path.stat().st_mtime)
        if latest is None:
            messagebox.showinfo(
                "Undo cleanup", "Select a cleaned cloud, or a session containing one.")
            return
        if not messagebox.askyesno(
                "Undo cleanup",
                f"Delete the latest derived result {latest.name}?\n\n"
                "The source cloud and raw session will remain unchanged."):
            return
        try:
            latest.unlink()
            latest.with_suffix(".json").unlink(missing_ok=True)
            self._load_existing_sessions()
            self._append_log(f"Removed derived cleanup result {latest.name}")
        except Exception as error:
            messagebox.showerror("Undo failed", str(error))

    def _export_point_cloud(self) -> None:
        source = self._selected_cloud()
        if source is None:
            return
        destination_text = filedialog.asksaveasfilename(
            title="Export point cloud",
            initialfile=source.name,
            defaultextension=source.suffix,
            filetypes=[("PLY point cloud", "*.ply"), ("PCD point cloud", "*.pcd")],
        )
        if not destination_text:
            return
        destination = Path(destination_text)
        if destination.resolve() == source.resolve():
            messagebox.showerror("Export failed", "Choose a destination outside the source file.")
            return

        def work() -> None:
            try:
                result = self._worker_result([
                    "export", str(source), str(destination)])
                self.events.put((
                    "cloud",
                    f"Exported and verified {int(result['point_count']):,} points: "
                    f"{destination}"))
            except Exception as error:
                self.events.put(("error", f"Point-cloud export failed: {error}"))
            finally:
                self.events.put(("idle", None))

        self.status_var.set("Processing...")
        self._launch(work)

    def _import_point_cloud(self) -> None:
        source_text = filedialog.askopenfilename(
            title="Import point cloud",
            filetypes=[
                ("Point clouds", ("*.ply", "*.pcd", "*.xyz", "*.xyzn", "*.xyzrgb", "*.pts")),
                ("All files", "*.*"),
            ],
        )
        if not source_text:
            return
        source = Path(source_text).resolve()
        destination_root = Path(self.output_var.get().strip()).resolve() / "imported_clouds"
        safe_stem = "".join(
            character if character.isalnum() or character in "-_" else "_"
            for character in source.stem).strip("_") or "imported_cloud"
        destination = self._unique_cloud_path(destination_root, safe_stem)

        def work() -> None:
            try:
                result = self._worker_result([
                    "import", str(source), str(destination)])
                self.events.put((
                    "cloud",
                    f"Imported and verified {int(result['point_count']):,} points: "
                    f"{destination.name}"))
            except Exception as error:
                self.events.put(("error", f"Point-cloud import failed: {error}"))
            finally:
                self.events.put(("idle", None))

        self.status_var.set("Processing...")
        self._launch(work)

    def _rename_selected(self) -> None:
        record = self._selected_record()
        if record is None:
            return
        if record["kind"] == "overlap":
            messagebox.showinfo(
                "Rename unavailable",
                "Rename the source session; overlap results inherit its identity.")
            return
        path = Path(record["path"])
        if record["kind"] == "session":
            metadata_path = path / "metadata.json"
        elif record["kind"] == "reconstruction":
            metadata_path = path / "reconstruction_metadata.json"
        elif record["kind"] == "cylinder_validation":
            metadata_path = path / "cylinder_offset_metadata.json"
        else:
            metadata_path = path.with_suffix(".json")
        try:
            with metadata_path.open("r", encoding="utf-8") as handle:
                metadata = json.load(handle)
        except Exception as error:
            messagebox.showerror("Rename failed", str(error))
            return
        name = simpledialog.askstring(
            "Rename selected",
            "Enter a display name. Leave it blank to restore the automatic name.\n\n"
            "The stored folder/file name and data hashes will not change.",
            initialvalue=metadata.get("display_name", ""),
            parent=self,
        )
        if name is None:
            return
        try:
            name = normalized_display_name(name, allow_empty=True)
            if name:
                metadata["display_name"] = name
            else:
                metadata.pop("display_name", None)
            metadata["label_updated_local_time"] = time.strftime(
                "%Y-%m-%dT%H:%M:%S%z")
            temporary = metadata_path.with_name(f"{metadata_path.name}.tmp")
            with temporary.open("w", encoding="utf-8") as handle:
                json.dump(metadata, handle, indent=2, allow_nan=False)
                handle.write("\n")
            temporary.replace(metadata_path)
            self._load_existing_sessions()
            self._select_path(path)
            self._append_log(
                f"Updated label for {path.name} to {name or '(automatic name)'}")
        except Exception as error:
            messagebox.showerror("Rename failed", str(error))

    def _select_path(self, path: Path) -> None:
        target = path.resolve()
        for item, record in self.item_records.items():
            if Path(record["path"]).resolve() == target:
                self.results.selection_set(item)
                self.results.focus(item)
                self.results.see(item)
                return

    def _delete_selected(self) -> None:
        record = self._selected_record()
        if record is None:
            return
        path = Path(record["path"])
        if record["kind"] == "session":
            prompt = f"Permanently delete raw session {path.name} and all of its files?"
        elif record["kind"] == "overlap":
            prompt = (
                f"Permanently delete derived overlap result {path.name}?\n\n"
                "The source raw session will remain unchanged.")
        elif record["kind"] in ("reconstruction", "cylinder_validation"):
            prompt = (
                f"Permanently delete derived 3D result {path.name}?\n\n"
                "The accepted revolution and raw session will remain unchanged.")
        else:
            prompt = (
                f"Permanently delete point cloud {path.name} and its history sidecar?\n\n"
                "Its source session or parent cloud will remain unchanged.")
        if not messagebox.askyesno("Delete selected", prompt):
            return
        try:
            if record["kind"] in (
                    "session", "overlap", "reconstruction", "cylinder_validation"):
                shutil.rmtree(path)
            else:
                path.unlink()
                path.with_suffix(".json").unlink(missing_ok=True)
            self._load_existing_sessions()
            self._append_log(f"Deleted {path.name}")
        except Exception as error:
            messagebox.showerror("Delete failed", str(error))

    def _on_close(self) -> None:
        if self.worker is not None and self.worker.is_alive():
            if not messagebox.askyesno(
                    "Acquisition active",
                    "Cancel the active operation and close after safe shutdown?"):
                return
            self._closing = True
            self._cancel()
            self.status_var.set("Stopping safely...")
            return
        self.destroy()


def main() -> int:
    app = RotationScanApp()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
