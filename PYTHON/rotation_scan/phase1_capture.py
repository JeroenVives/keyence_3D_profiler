#!/usr/bin/env python
"""Command-line Phase 1 controller-timed acquisition and raw session saving."""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
import traceback
from pathlib import Path

from config import AcquisitionConfig, ConnectionConfig, SUPPORTED_FREQUENCIES_HZ
from ljx_device import LJXDevice
from rotation_scan import configure_sdk_search_path
from scan_data import RotationScanSession


SCRIPT_DIR = Path(__file__).resolve().parent


def timestamped_log(message: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {message}", flush=True)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Acquire a bounded LJ-X8400 profile stream using the controller's "
            "continuous timing and save a lossless Phase 1 raw session."))
    parser.add_argument("--ip", default="192.168.0.1")
    parser.add_argument("--command-port", type=int, default=24691)
    parser.add_argument("--high-speed-port", type=int, default=24692)
    parser.add_argument("--device-id", type=int, default=0)
    parser.add_argument(
        "--sdk-directory",
        type=Path,
        help="Directory containing matching LJXAwrap.py and LJX8_IF.dll files.")
    parser.add_argument(
        "--frequency",
        type=int,
        default=20,
        help=(
            "Exact controller sampling frequency in Hz (default: 20). "
            "Only documented LJ-X values are accepted."))
    parser.add_argument(
        "--duration",
        type=float,
        default=5.0,
        help="Maximum acquisition window in seconds (default: 5).")
    parser.add_argument(
        "--callback-profile-count",
        type=int,
        default=1,
        help=(
            "Profiles per callback. Phase 1 currently requires 1 to stop at "
            "the exact requested line count."))
    parser.add_argument("--watchdog-margin", type=float, default=5.0)
    parser.add_argument(
        "--warmup-seconds",
        type=float,
        default=0.25,
        help="Controller filter warm-up before stream pre-start (default: 0.25).")
    parser.add_argument("--max-memory-mb", type=float, default=512.0)
    parser.add_argument(
        "--active-program",
        type=int,
        help=(
            "Optional expected active program. The command fails rather than "
            "switching programs when it differs."))
    parser.add_argument(
        "--output",
        type=Path,
        default=SCRIPT_DIR / "sessions",
        help="Parent folder for saved raw sessions.")
    parser.add_argument(
        "--name",
        help="Optional session directory name; a timestamp is used by default.")
    parser.add_argument(
        "--repeat",
        type=int,
        default=1,
        help=(
            "Number of captures to run through one Python/controller "
            "connection (default: 1). Useful for reconnect/reuse validation."))
    parser.add_argument(
        "--cancel-after",
        type=float,
        help=(
            "Request cancellation after this many seconds. Intended for "
            "cleanup/recovery testing; the partial raw session is saved."))
    parser.add_argument(
        "--capture",
        action="store_true",
        help=(
            "Required opt-in to write temporary RUNNING settings, enable the "
            "laser stream, acquire, restore settings, and save data."))
    parser.add_argument("--debug", action="store_true")
    return parser


def configs_from_args(
        args: argparse.Namespace) -> tuple[ConnectionConfig, AcquisitionConfig]:
    connection = ConnectionConfig(
        ip=args.ip,
        command_port=args.command_port,
        high_speed_port=args.high_speed_port,
        device_id=args.device_id,
    ).validate()
    acquisition = AcquisitionConfig(
        frequency_hz=args.frequency,
        duration_seconds=args.duration,
        callback_profile_count=args.callback_profile_count,
        watchdog_margin_seconds=args.watchdog_margin,
        warmup_seconds=args.warmup_seconds,
        max_memory_mb=args.max_memory_mb,
        require_luminance=True,
    ).validate()
    if args.active_program is not None and not 0 <= args.active_program <= 15:
        raise ValueError("active program must be between 0 and 15")
    if args.repeat < 1:
        raise ValueError("repeat count must be at least 1")
    if args.cancel_after is not None and args.cancel_after <= 0:
        raise ValueError("cancel-after must be greater than zero")
    return connection, acquisition


def describe_request(acquisition: AcquisitionConfig) -> None:
    estimated_mib = acquisition.estimated_memory_bytes() / 1024**2
    timestamped_log(
        f"Validated request: {acquisition.frequency_hz} Hz for "
        f"{acquisition.duration_seconds:.3f} s = "
        f"{acquisition.expected_profiles} profiles")
    timestamped_log(
        f"Estimated raw memory: {estimated_mib:.1f} MiB; host watchdog: "
        f"{acquisition.host_deadline_seconds:.3f} s")


def print_result(session: RotationScanSession, directory: Path) -> None:
    analysis = session.metadata["analysis"]
    timestamped_log(
        f"Stop reason: {session.metadata['stop_reason']}; complete="
        f"{session.metadata['complete']}")
    timestamped_log(
        f"Profiles: {analysis['received_profiles']}/"
        f"{analysis['expected_profiles']}; missing="
        f"{analysis['missing_profile_numbers']}; duplicate="
        f"{analysis['duplicate_profile_numbers']}")
    transport = session.metadata["transport"]
    if transport["post_window_flush_profiles"]:
        timestamped_log(
            f"Preserved {transport['post_window_flush_profiles']} additional "
            "stop-flush profile(s) outside the requested window")
    actual_frequency = analysis["actual_frequency_hz"]
    if actual_frequency is not None:
        timestamped_log(
            f"Controller timing: {actual_frequency:.6f} Hz; median interval "
            f"{analysis['timer_interval_ms_median']:.3f} ms")
    timestamped_log(
        f"Height validity: {analysis['valid_percent']:.2f}%; leading all-zero "
        f"profiles: {analysis['leading_all_invalid_profiles']}")
    timestamped_log(f"Saved raw session to {directory}")


def run(args: argparse.Namespace) -> int:
    connection, acquisition = configs_from_args(args)
    describe_request(acquisition)
    if not args.capture:
        timestamped_log(
            "Dry run only. Add --capture to apply verified temporary RUNNING "
            "settings and acquire data.")
        return 0

    configure_sdk_search_path(args.sdk_directory)
    device: LJXDevice | None = None
    sessions: list[RotationScanSession] = []
    try:
        device = LJXDevice(
            connection=connection,
            callback_profile_count=acquisition.callback_profile_count,
            logger=timestamped_log,
        )
        with device:
            settings = device.configure_timed_capture(
                acquisition, active_program=args.active_program)
            if not settings["all_readbacks_verified"]:
                raise RuntimeError("one or more controller settings failed readback")
            for run_index in range(1, args.repeat + 1):
                if args.repeat > 1:
                    timestamped_log(f"Starting capture {run_index}/{args.repeat}")
                metadata = device.prepare_timed_capture(acquisition)
                actual_mib = acquisition.estimated_memory_bytes(
                    metadata.x_points, metadata.luminance_output) / 1024**2
                timestamped_log(
                    f"Verified raw memory estimate: {actual_mib:.1f} MiB")
                cancel_event = threading.Event()
                cancel_timer = None
                if args.cancel_after is not None:
                    cancel_timer = threading.Timer(
                        args.cancel_after, cancel_event.set)
                    cancel_timer.daemon = True
                    cancel_timer.start()
                    timestamped_log(
                        f"Cancellation scheduled after {args.cancel_after:.3f} s")
                try:
                    session = device.acquire_timed(
                        acquisition, cancel_event=cancel_event)
                finally:
                    if cancel_timer is not None:
                        cancel_timer.cancel()
                sessions.append(session)
                device.finalize_high_speed()
                if not session.metadata["complete"]:
                    timestamped_log(
                        "Capture was incomplete; later repetitions were skipped")
                    break

        # The context manager has now restored settings and closed both channels.
        all_complete = len(sessions) == args.repeat
        for run_index, session in enumerate(sessions, start=1):
            session.metadata["settings"] = device.settings_report()
            session.metadata["cleanup_warnings"] = list(device.cleanup_warnings)
            session.metadata["run_index"] = run_index
            session.metadata["requested_repeat_count"] = args.repeat
            if not session.metadata["settings"]["all_changed_settings_restored"]:
                session.metadata["complete"] = False
                session.metadata["stop_reason"] = "settings_restoration_failed"
            if device.cleanup_warnings:
                session.metadata["complete"] = False
            all_complete = all_complete and bool(session.metadata["complete"])
            session_name = args.name
            if session_name and args.repeat > 1:
                session_name = f"{session_name}_run{run_index}"
            directory = session.save(args.output, session_name)

            # Reload immediately so persistence failures cannot masquerade as success.
            loaded = RotationScanSession.load(directory)
            if loaded.content_sha256() != session.content_sha256():
                raise RuntimeError("saved session failed lossless reload verification")
            session.metadata["reload_verified"] = True
            # Re-save metadata only, now including the verification result.
            metadata_path = directory / "metadata.json"
            with metadata_path.open("r", encoding="utf-8") as handle:
                saved_metadata = json.load(handle)
            saved_metadata["reload_verified"] = True
            with metadata_path.open("w", encoding="utf-8") as handle:
                json.dump(saved_metadata, handle, indent=2, allow_nan=False)
                handle.write("\n")

            print_result(session, directory)
        return 0 if all_complete else 2
    except Exception as error:
        timestamped_log(f"FAILED: {type(error).__name__}: {error}")
        if args.debug:
            traceback.print_exc()
        if device is not None:
            for warning in device.cleanup_warnings:
                timestamped_log(f"CLEANUP WARNING: {warning}")
        return 1


def main() -> int:
    parser = build_parser()
    try:
        return run(parser.parse_args())
    except ValueError as error:
        parser.error(str(error))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
