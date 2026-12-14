#!/usr/bin/env python
"""Replay a saved rotation scan through Phase 3 overlap detection."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from overlap import OverlapAnalysis, OverlapConfig, detect_overlap, save_overlap_artifacts
from plot_overlap import render_overlap_review
from pointcloud_tools import flat_cloud_selection_mask, read_point_cloud
from scan_data import RotationScanSession


ROOT = Path(__file__).resolve().parent


def _latest_complete_session(sessions_root: Path) -> Path:
    candidates = []
    for directory in sessions_root.iterdir() if sessions_root.is_dir() else ():
        if not (directory / "raw_scan.npz").is_file():
            continue
        if not (directory / "metadata.json").is_file():
            continue
        try:
            metadata = json.loads(
                (directory / "metadata.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if metadata.get("complete"):
            candidates.append(directory)
    if not candidates:
        raise FileNotFoundError("no saved sessions were found")
    return max(candidates, key=lambda value: value.stat().st_mtime)


def _unique_output_directory(session_directory: Path) -> Path:
    base = session_directory / "phase3_overlap"
    candidate = base
    suffix = 1
    while candidate.exists():
        candidate = session_directory / f"{base.name}_{suffix}"
        suffix += 1
    return candidate


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Detect one full turn in an existing raw scan without hardware")
    parser.add_argument(
        "session", nargs="?", type=Path,
        help="saved session directory (default: latest local session)")
    parser.add_argument("--minimum-period", type=float, default=115.0)
    parser.add_argument("--maximum-period", type=float, default=125.0)
    parser.add_argument("--reference-window", type=int, default=100)
    parser.add_argument("--roi-start", type=int)
    parser.add_argument("--roi-stop", type=int)
    parser.add_argument(
        "--selection-cloud",
        type=Path,
        help=(
            "Provenance-linked flat or cleaned flat cloud whose retained "
            "points select raw samples for overlap detection"),
    )
    parser.add_argument("--output", type=Path)
    return parser


def main() -> int:
    arguments = build_parser().parse_args()
    session_directory = (
        arguments.session.resolve() if arguments.session is not None
        else _latest_complete_session(ROOT / "sessions"))
    output_directory = (
        arguments.output.resolve() if arguments.output is not None
        else _unique_output_directory(session_directory))
    config = OverlapConfig(
        minimum_period_seconds=arguments.minimum_period,
        maximum_period_seconds=arguments.maximum_period,
        reference_window_profiles=arguments.reference_window,
        roi_start_x=arguments.roi_start,
        roi_stop_x_exclusive=arguments.roi_stop,
    )
    print(f"Loading {session_directory}")
    session = RotationScanSession.load(session_directory)
    selection_mask = None
    selection_provenance = None
    if arguments.selection_cloud is not None:
        selection_path = arguments.selection_cloud.resolve()
        cloud = read_point_cloud(selection_path)
        selection_mask, selection_provenance = flat_cloud_selection_mask(
            session, cloud)
        selection_provenance.update({
            "source_cloud": str(selection_path),
            "source_cloud_sidecar": str(selection_path.with_suffix(".json")),
        })
        print(
            "Using cleaned-cloud selection: "
            f"{selection_provenance['selected_point_count']:,} retained raw samples; "
            f"{selection_provenance['cleanup_step_count']} cleanup step(s)")
    analysis = detect_overlap(
        session, config,
        selection_mask=selection_mask,
        selection_provenance=selection_provenance)
    save_overlap_artifacts(
        session, analysis, output_directory, source_session=session_directory)
    render_overlap_review(
        session, analysis, output_directory / "overlap_review.png")
    result = analysis.result
    print(f"Decision: {'ACCEPTED' if result.accepted else 'REJECTED'}")
    print(f"Reason: {result.reason}")
    if result.period_profiles is not None:
        print(
            f"Candidate: {result.period_profiles} profiles, "
            f"{result.period_seconds:.2f} seconds")
        print(
            "Primary correlation / margin: "
            f"{result.metrics['luminance_gradient_correlation']:.3f} / "
            f"{result.metrics['peak_margin']:.3f}")
    print(f"Diagnostics: {output_directory}")
    return 0 if result.accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
