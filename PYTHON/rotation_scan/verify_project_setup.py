#!/usr/bin/env python
"""Read-only handoff check for the LJ-X8400 rotation-scanner repository."""

from __future__ import annotations

import hashlib
import importlib.metadata
import json
import platform
import struct
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parent
EXPECTED_ASSET_HASHES = {
    "vendor/ljx/LJX8_IF.dll": (
        "19c2e955ed0ebbc5a4427da1b67a2cc64fb0fd4f12d5bb979bcd0caefa98b9e4"),
    "vendor/ljx/LJXAwrap.py": (
        "09630451ca422f943df55dfd3cbf6f02ddc09bd96ade17516dfd424ef0e76464"),
    "docs/LJ-X8000A_Communication_Library_Reference_Manual.pdf": (
        "479144fd43e2ae9574d6eeb83ae941ff991fee975c3e15f76ec05156d0b78e93"),
}
REQUIRED_TRACKED_FILES = (
    "AGENTS.md",
    "PROJECT_HANDOFF.md",
    "PLAN.md",
    "PHASE0_VALIDATION.md",
    "PHASE1_VALIDATION.md",
    "PHASE2_VALIDATION.md",
    "PHASE3_VALIDATION.md",
    "PHASE4_VALIDATION.md",
    "PHASE4BIS_VALIDATION.md",
    "rotation_scan_app.py",
    "ljx_device.py",
    "scan_data.py",
    "pointcloud_tools.py",
    "overlap.py",
    "plot_overlap.py",
    "phase3_overlap.py",
    "reconstruction.py",
    "plot_reconstruction.py",
    "phase4_reconstruct.py",
    "cylinder_offset.py",
    "machine_calibration.py",
    "calibrations/ljx8400_straight_housing_20260909.json",
    "calibrations/ljx8400_angled_14deg_housing_20260909.json",
    "requirements.txt",
)
REQUIRED_PACKAGES = ("numpy", "matplotlib", "open3d")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def emit(level: str, message: str) -> None:
    print(f"[{level}] {message}")


def main() -> int:
    failures = 0
    emit("INFO", f"Repository: {ROOT}")
    emit(
        "PASS" if struct.calcsize("P") == 8 else "FAIL",
        f"Python {platform.python_version()} ({struct.calcsize('P') * 8}-bit): "
        f"{sys.executable}",
    )
    if struct.calcsize("P") != 8:
        failures += 1

    for relative in REQUIRED_TRACKED_FILES:
        path = ROOT / relative
        if path.is_file():
            emit("PASS", f"Project file present: {relative}")
        else:
            failures += 1
            emit("FAIL", f"Missing project file: {relative}")

    for package in REQUIRED_PACKAGES:
        try:
            version = importlib.metadata.version(package)
            emit("PASS", f"Python package: {package} {version}")
        except importlib.metadata.PackageNotFoundError:
            failures += 1
            emit("FAIL", f"Missing Python package: {package}")

    for relative, expected_hash in EXPECTED_ASSET_HASHES.items():
        path = ROOT / relative
        if not path.is_file():
            failures += 1
            emit("FAIL", f"Missing local-only asset: {relative}")
            continue
        actual_hash = sha256(path)
        if actual_hash == expected_hash:
            emit("PASS", f"Validated local-only asset: {relative}")
        else:
            failures += 1
            emit("FAIL", f"Unexpected SHA-256 for local-only asset: {relative}")

    sessions_root = ROOT / "sessions"
    complete_sessions = 0
    latest_session = None
    if sessions_root.is_dir():
        session_directories = sorted(
            (
                path for path in sessions_root.iterdir()
                if path.is_dir() and (path / "metadata.json").is_file()
            ),
            key=lambda path: path.stat().st_mtime,
            reverse=True,
        )
        for directory in session_directories:
            try:
                with (directory / "metadata.json").open(
                        "r", encoding="utf-8") as handle:
                    metadata = json.load(handle)
                complete_sessions += int(bool(metadata.get("complete")))
                if latest_session is None:
                    latest_session = directory.name
            except (OSError, ValueError, TypeError):
                emit("WARN", f"Could not parse session metadata: {directory.name}")
        emit(
            "INFO",
            f"Local replay data: {len(session_directories)} sessions, "
            f"{complete_sessions} complete; latest={latest_session or 'none'}",
        )
    else:
        emit("WARN", "No local sessions directory; offline real-data replay unavailable")

    try:
        completed = subprocess.run(
            ["git", "status", "--short"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=True,
        )
        if completed.stdout.strip():
            emit("WARN", "Git working tree contains changes")
            print(completed.stdout.rstrip())
        else:
            emit("PASS", "Git working tree is clean")
        commit = subprocess.run(
            ["git", "log", "-1", "--oneline"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
        emit("INFO", f"Current commit: {commit}")
    except (OSError, subprocess.CalledProcessError) as error:
        failures += 1
        emit("FAIL", f"Git check failed: {error}")

    if failures:
        emit("FAIL", f"Setup check finished with {failures} failure(s)")
        return 1
    emit("PASS", "Setup is ready for continued development")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
