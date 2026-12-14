#!/usr/bin/env python
"""Create a visual diagnostic from a Phase 0 raw_capture.npz file."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap


SCRIPT_DIR = Path(__file__).resolve().parent


def latest_capture_directory() -> Path:
    candidates = [
        path for path in (SCRIPT_DIR / "diagnostics").glob("phase0_*")
        if (path / "raw_capture.npz").is_file()
    ]
    if not candidates:
        raise FileNotFoundError("No Phase 0 raw_capture.npz file was found")
    return max(candidates, key=lambda path: path.stat().st_mtime)


def resolve_capture_directory(value: Path | None) -> Path:
    if value is None:
        return latest_capture_directory()
    value = value.resolve()
    if value.is_file() and value.name == "raw_capture.npz":
        return value.parent
    if value.is_dir() and (value / "raw_capture.npz").is_file():
        return value
    raise FileNotFoundError(
        "Pass a diagnostic directory or its raw_capture.npz file")


def load_metadata(directory: Path) -> dict:
    report_path = directory / "diagnostic_report.json"
    if not report_path.is_file():
        return {}
    with report_path.open("r", encoding="utf-8") as handle:
        return json.load(handle).get("profile_metadata", {})


def create_plot(directory: Path, output: Path) -> dict[str, float | int | str]:
    capture_path = directory / "raw_capture.npz"
    with np.load(capture_path) as capture:
        height = np.asarray(capture["height"], dtype=np.uint16)
        luminance = (
            np.asarray(capture["luminance"], dtype=np.uint16)
            if "luminance" in capture.files else None)

    if height.ndim != 2 or height.size == 0:
        raise ValueError(f"Expected a non-empty 2D height array, got {height.shape}")

    metadata = load_metadata(directory)
    x_start_mm = float(metadata.get("x_start_mm", 0.0))
    x_pitch_mm = float(metadata.get("x_pitch_mm", 1.0))
    z_unit_mm = float(metadata.get("z_unit_mm", 1.0))
    x_mm = x_start_mm + np.arange(height.shape[1]) * x_pitch_mm

    valid = height != 0
    decoded_height_mm = np.full(height.shape, np.nan, dtype=np.float64)
    decoded_height_mm[valid] = (
        height[valid].astype(np.float64) - 32768.0) * z_unit_mm

    valid_points = int(np.count_nonzero(valid))
    total_points = int(height.size)
    valid_percent = 100.0 * valid_points / total_points
    if luminance is not None:
        luminance_min = int(luminance.min())
        luminance_max = int(luminance.max())
        luminance_nonzero_percent = (
            100.0 * np.count_nonzero(luminance) / luminance.size)
    else:
        luminance_min = luminance_max = 0
        luminance_nonzero_percent = 0.0

    fig, axes = plt.subplots(4, 1, figsize=(15, 11), sharex=True)
    extent = [x_mm[0], x_mm[-1], height.shape[0] - 0.5, -0.5]

    if luminance is not None:
        luminance_image = axes[0].imshow(
            luminance,
            cmap="gray",
            vmin=0,
            vmax=1023,
            aspect="auto",
            interpolation="nearest",
            extent=extent,
        )
        fig.colorbar(
            luminance_image, ax=axes[0], label="Luminance (0-1023)")
    else:
        axes[0].text(
            0.5, 0.5, "No luminance array returned",
            transform=axes[0].transAxes, ha="center", va="center")
    axes[0].set_title("Luminance image (each row is one captured profile)")
    axes[0].set_ylabel("Profile")

    validity_image = axes[1].imshow(
        valid.astype(np.uint8),
        cmap=ListedColormap(["#b2182b", "#1a9850"]),
        vmin=0,
        vmax=1,
        aspect="auto",
        interpolation="nearest",
        extent=extent,
    )
    validity_colorbar = fig.colorbar(validity_image, ax=axes[1], ticks=[0, 1])
    validity_colorbar.ax.set_yticklabels(["Invalid", "Valid"])
    axes[1].set_title(
        f"Height validity: {valid_points}/{total_points} valid "
        f"({valid_percent:.2f}%)")
    axes[1].set_ylabel("Profile")

    if luminance is not None:
        for index, profile in enumerate(luminance):
            axes[2].plot(x_mm, profile, label=f"Profile {index}", linewidth=1.0)
        axes[2].legend(loc="upper right", ncol=min(4, height.shape[0]))
    axes[2].set_ylim(-20, 1043)
    axes[2].set_ylabel("Luminance")
    axes[2].set_title(
        f"Luminance profiles: {luminance_min}..{luminance_max}; "
        f"{luminance_nonzero_percent:.2f}% nonzero")
    axes[2].grid(True, alpha=0.25)

    if valid_points:
        for index, profile in enumerate(decoded_height_mm):
            axes[3].plot(x_mm, profile, label=f"Profile {index}", linewidth=1.0)
        axes[3].legend(loc="upper right", ncol=min(4, height.shape[0]))
        axes[3].set_title("Decoded height profiles")
    else:
        axes[3].text(
            0.5,
            0.5,
            "NO VALID HEIGHT VALUES\nAll raw height samples equal 0",
            transform=axes[3].transAxes,
            ha="center",
            va="center",
            color="#b2182b",
            fontsize=16,
            fontweight="bold",
        )
        axes[3].set_title("Decoded height profiles")
    axes[3].set_ylabel("Z (mm)")
    axes[3].set_xlabel("Scanner X coordinate (mm)")
    axes[3].grid(True, alpha=0.25)

    fig.suptitle(f"LJ-X Phase 0 diagnostic - {directory.name}", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    plt.close(fig)

    return {
        "capture": str(capture_path),
        "output": str(output),
        "profiles": int(height.shape[0]),
        "x_points": int(height.shape[1]),
        "valid_height_points": valid_points,
        "valid_height_percent": valid_percent,
        "luminance_minimum": luminance_min,
        "luminance_maximum": luminance_max,
        "luminance_nonzero_percent": luminance_nonzero_percent,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "capture",
        nargs="?",
        type=Path,
        help=(
            "Diagnostic directory or raw_capture.npz. Defaults to the newest "
            "Phase 0 capture."),
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="PNG output path (default: <capture directory>/capture_visual.png)",
    )
    args = parser.parse_args()

    directory = resolve_capture_directory(args.capture)
    output = (
        args.output.resolve() if args.output else directory / "capture_visual.png")
    result = create_plot(directory, output)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
