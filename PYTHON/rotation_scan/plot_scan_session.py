#!/usr/bin/env python
"""Render a Phase 1 raw scan session without modifying its source data."""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from scan_data import RotationScanSession, unsigned_counter_deltas


SCRIPT_DIR = Path(__file__).resolve().parent


def latest_session_directory() -> Path:
    candidates = [
        path for path in (SCRIPT_DIR / "sessions").iterdir()
        if path.is_dir()
        and (path / "raw_scan.npz").is_file()
        and (path / "metadata.json").is_file()
    ] if (SCRIPT_DIR / "sessions").is_dir() else []
    if not candidates:
        raise FileNotFoundError("no saved Phase 1 session was found")
    return max(candidates, key=lambda path: path.stat().st_mtime)


def requested_window(session: RotationScanSession) -> slice:
    window = session.metadata.get("acquisition_window", {})
    start = int(window.get("start_profile_index", 0))
    stop = int(window.get("stop_profile_index_exclusive", session.profile_count))
    if start < 0 or stop < start or stop > session.profile_count:
        raise ValueError("invalid acquisition window in session metadata")
    return slice(start, stop)


def render_session(directory: Path, output: Path | None = None) -> Path:
    session = RotationScanSession.load(directory)
    window = requested_window(session)
    height = session.height[window]
    luminance = (
        session.luminance[window] if session.luminance is not None else None)
    timer_counts = session.timer_counts[window]
    profile_info = session.metadata.get("profile_metadata", {})
    x_start_mm = float(profile_info.get("x_start_mm", 0.0))
    x_pitch_mm = float(profile_info.get("x_pitch_mm", 1.0))
    z_unit_mm = float(profile_info.get("z_unit_mm", 1.0))
    x_mm = x_start_mm + np.arange(height.shape[1]) * x_pitch_mm

    valid = height != 0
    decoded = np.full(height.shape, np.nan, dtype=np.float64)
    decoded[valid] = (
        height[valid].astype(np.float64) - 32768.0) * z_unit_mm
    valid_by_profile = 100.0 * np.count_nonzero(valid, axis=1) / height.shape[1]
    intervals_ms = unsigned_counter_deltas(timer_counts).astype(float) * 0.1

    figure, axes = plt.subplots(2, 2, figsize=(14, 8), constrained_layout=True)
    extent = [x_mm[0], x_mm[-1], height.shape[0] - 1, 0]
    height_plot = axes[0, 0].imshow(
        decoded,
        aspect="auto",
        interpolation="nearest",
        extent=extent,
        cmap="viridis",
    )
    axes[0, 0].set_title("Decoded height (mm); invalid points transparent")
    axes[0, 0].set_xlabel("Scanner X (mm)")
    axes[0, 0].set_ylabel("Requested-window profile")
    figure.colorbar(height_plot, ax=axes[0, 0], label="Z (mm)")

    if luminance is not None:
        luminance_plot = axes[0, 1].imshow(
            luminance,
            aspect="auto",
            interpolation="nearest",
            extent=extent,
            cmap="gray",
            vmin=0,
            vmax=1023,
        )
        figure.colorbar(
            luminance_plot, ax=axes[0, 1], label="Luminance (0..1023)")
        axes[0, 1].set_title("Luminance")
        axes[0, 1].set_xlabel("Scanner X (mm)")
        axes[0, 1].set_ylabel("Requested-window profile")
    else:
        axes[0, 1].text(
            0.5, 0.5, "No luminance data", ha="center", va="center")
        axes[0, 1].set_axis_off()

    axes[1, 0].plot(np.arange(height.shape[0]), valid_by_profile, linewidth=1.2)
    axes[1, 0].set_title("Valid height points per profile")
    axes[1, 0].set_xlabel("Requested-window profile")
    axes[1, 0].set_ylabel("Valid (%)")
    axes[1, 0].set_ylim(0, 100)
    axes[1, 0].grid(alpha=0.25)

    requested_hz = float(
        session.metadata.get("acquisition", {}).get("frequency_hz", 0))
    expected_ms = 1000.0 / requested_hz if requested_hz else None
    axes[1, 1].plot(
        np.arange(1, height.shape[0]), intervals_ms, ".", markersize=3)
    if expected_ms is not None:
        axes[1, 1].axhline(
            expected_ms, color="tab:red", linestyle="--",
            label=f"Requested {expected_ms:.3f} ms")
        axes[1, 1].legend()
    axes[1, 1].set_title("Controller timer interval")
    axes[1, 1].set_xlabel("Requested-window profile")
    axes[1, 1].set_ylabel("Interval (ms)")
    axes[1, 1].grid(alpha=0.25)

    analysis = session.metadata.get("analysis", {})
    figure.suptitle(
        f"{directory.name}: {height.shape[0]} profiles, "
        f"valid={analysis.get('valid_percent', float('nan')):.2f}%, "
        f"stop={session.metadata.get('stop_reason', 'unknown')}")
    output = output or directory / "session_preview.png"
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=160)
    plt.close(figure)
    return output


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "session",
        nargs="?",
        type=Path,
        help="Session directory; defaults to the newest saved session.")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    directory = args.session.resolve() if args.session else latest_session_directory()
    output = render_session(directory, args.output)
    print(f"Saved preview to {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
