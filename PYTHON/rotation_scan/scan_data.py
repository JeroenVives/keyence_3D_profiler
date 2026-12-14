"""Lossless raw scan model, integrity analysis, and NPZ/JSON persistence."""

from __future__ import annotations

import hashlib
import json
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np


UINT32_MODULUS = 1 << 32


def unsigned_counter_deltas(values: np.ndarray) -> np.ndarray:
    """Return modulo-2^32 deltas for a uint32 controller counter."""

    array = np.asarray(values, dtype=np.uint32).reshape(-1)
    if array.size < 2:
        return np.empty(0, dtype=np.uint64)
    previous = array[:-1].astype(np.uint64)
    following = array[1:].astype(np.uint64)
    return (following - previous) % UINT32_MODULUS


def analyze_raw_scan(
        height: np.ndarray,
        luminance: np.ndarray | None,
        trigger_counts: np.ndarray,
        timer_counts: np.ndarray,
        requested_frequency_hz: float,
        expected_profiles: int) -> dict[str, Any]:
    """Calculate serializable quality and controller-timing statistics."""

    height = np.asarray(height, dtype=np.uint16)
    if height.ndim != 2:
        raise ValueError("height must be a two-dimensional profile array")
    trigger_counts = np.asarray(trigger_counts, dtype=np.uint32).reshape(-1)
    timer_counts = np.asarray(timer_counts, dtype=np.uint32).reshape(-1)
    if trigger_counts.size != height.shape[0] or timer_counts.size != height.shape[0]:
        raise ValueError("header array lengths must match the height profile count")
    if luminance is not None and np.asarray(luminance).shape != height.shape:
        raise ValueError("luminance shape must match height shape")

    profile_count = int(height.shape[0])
    valid_mask = height != 0
    leading_invalid = 0
    for profile in valid_mask:
        if np.any(profile):
            break
        leading_invalid += 1

    trigger_deltas = unsigned_counter_deltas(trigger_counts)
    timer_deltas = unsigned_counter_deltas(timer_counts)
    duplicate_profiles = int(np.count_nonzero(trigger_deltas == 0))
    missing_profiles = int(np.sum(trigger_deltas[trigger_deltas > 1] - 1))
    timer_interval_seconds = timer_deltas.astype(np.float64) * 0.0001
    positive_intervals = timer_interval_seconds[timer_interval_seconds > 0]
    actual_frequency_hz = (
        float(1.0 / np.median(positive_intervals))
        if positive_intervals.size else None)
    frequency_error_percent = (
        float(100.0 * (actual_frequency_hz - requested_frequency_hz)
              / requested_frequency_hz)
        if actual_frequency_hz is not None else None)
    requested_interval = 1.0 / float(requested_frequency_hz)
    interval_error_ms = (
        (timer_interval_seconds - requested_interval) * 1000.0
        if timer_interval_seconds.size else np.empty(0))

    luminance_array = (
        np.asarray(luminance, dtype=np.uint16) if luminance is not None else None)
    return {
        "received_profiles": profile_count,
        "expected_profiles": int(expected_profiles),
        "line_count_matches": profile_count == int(expected_profiles),
        "x_points": int(height.shape[1]),
        "valid_points": int(np.count_nonzero(valid_mask)),
        "invalid_points": int(valid_mask.size - np.count_nonzero(valid_mask)),
        "valid_percent": (
            float(100.0 * np.count_nonzero(valid_mask) / valid_mask.size)
            if valid_mask.size else 0.0),
        "leading_all_invalid_profiles": leading_invalid,
        "first_trigger_count": int(trigger_counts[0]) if profile_count else None,
        "last_trigger_count": int(trigger_counts[-1]) if profile_count else None,
        "duplicate_profile_numbers": duplicate_profiles,
        "missing_profile_numbers": missing_profiles,
        "trigger_counts_contiguous": (
            bool(np.all(trigger_deltas == 1)) if trigger_deltas.size else True),
        "controller_elapsed_seconds": (
            float(np.sum(timer_interval_seconds)) if timer_interval_seconds.size
            else 0.0),
        "requested_frequency_hz": float(requested_frequency_hz),
        "actual_frequency_hz": actual_frequency_hz,
        "frequency_error_percent": frequency_error_percent,
        "frequency_within_one_percent": (
            abs(frequency_error_percent) <= 1.0
            if frequency_error_percent is not None else False),
        "timer_interval_ms_min": (
            float(timer_interval_seconds.min() * 1000.0)
            if timer_interval_seconds.size else None),
        "timer_interval_ms_median": (
            float(np.median(timer_interval_seconds) * 1000.0)
            if timer_interval_seconds.size else None),
        "timer_interval_ms_max": (
            float(timer_interval_seconds.max() * 1000.0)
            if timer_interval_seconds.size else None),
        "timer_interval_error_ms_max_abs": (
            float(np.max(np.abs(interval_error_ms)))
            if interval_error_ms.size else None),
        "luminance_present": luminance_array is not None,
        "luminance_min": (
            int(luminance_array.min()) if luminance_array is not None
            and luminance_array.size else None),
        "luminance_max": (
            int(luminance_array.max()) if luminance_array is not None
            and luminance_array.size else None),
        "luminance_nonzero_percent": (
            float(100.0 * np.count_nonzero(luminance_array)
                  / luminance_array.size)
            if luminance_array is not None and luminance_array.size else None),
    }


@dataclass
class RotationScanSession:
    """Authoritative raw result of one controller-timed acquisition."""

    height: np.ndarray
    luminance: np.ndarray | None
    trigger_counts: np.ndarray
    encoder_counts: np.ndarray
    timer_counts: np.ndarray
    z_phase_flags: np.ndarray
    metadata: dict[str, Any]
    notifications: list[int] = field(default_factory=list)

    def validate(self) -> "RotationScanSession":
        self.height = np.asarray(self.height, dtype=np.uint16)
        if self.height.ndim != 2:
            raise ValueError("height must be a two-dimensional array")
        profile_count = self.height.shape[0]
        if self.luminance is not None:
            self.luminance = np.asarray(self.luminance, dtype=np.uint16)
            if self.luminance.shape != self.height.shape:
                raise ValueError("luminance shape must match height shape")
        header_fields = (
            ("trigger_counts", np.uint32),
            ("encoder_counts", np.int32),
            ("timer_counts", np.uint32),
            ("z_phase_flags", np.bool_),
        )
        for name, dtype in header_fields:
            value = np.asarray(getattr(self, name), dtype=dtype).reshape(-1)
            if value.size != profile_count:
                raise ValueError(f"{name} length must match profile count")
            setattr(self, name, value)
        self.notifications = [int(value) for value in self.notifications]
        return self

    @property
    def profile_count(self) -> int:
        return int(np.asarray(self.height).shape[0])

    @property
    def x_points(self) -> int:
        return int(np.asarray(self.height).shape[1])

    def content_sha256(self) -> str:
        """Hash all authoritative arrays to verify save/reload identity."""

        self.validate()
        digest = hashlib.sha256()
        for array in (
                self.height,
                self.luminance,
                self.trigger_counts,
                self.encoder_counts,
                self.timer_counts,
                self.z_phase_flags,
                np.asarray(self.notifications, dtype=np.uint32)):
            if array is None:
                digest.update(b"NONE")
            else:
                contiguous = np.ascontiguousarray(array)
                digest.update(str(contiguous.dtype).encode("ascii"))
                digest.update(str(contiguous.shape).encode("ascii"))
                digest.update(contiguous.tobytes())
        return digest.hexdigest()

    def save(self, output_root: Path, name: str | None = None) -> Path:
        """Save lossless arrays and JSON metadata to a new session directory."""

        self.validate()
        output_root = Path(output_root)
        base_name = name or time.strftime("scan_%Y%m%d_%H%M%S")
        directory = output_root / base_name
        suffix = 1
        while directory.exists():
            directory = output_root / f"{base_name}_{suffix}"
            suffix += 1
        directory.mkdir(parents=True)

        arrays: dict[str, np.ndarray] = {
            "height": self.height,
            "trigger_counts": self.trigger_counts,
            "encoder_counts": self.encoder_counts,
            "timer_counts_0_1_ms": self.timer_counts,
            "z_phase_flags": self.z_phase_flags,
            "callback_notifications": np.asarray(
                self.notifications, dtype=np.uint32),
        }
        if self.luminance is not None:
            arrays["luminance"] = self.luminance
        np.savez_compressed(directory / "raw_scan.npz", **arrays)

        notification_counts = {
            f"0x{value:08X}": self.notifications.count(value)
            for value in sorted(set(self.notifications))
        }
        metadata = dict(self.metadata)
        metadata.update({
            "schema_version": 2,
            "profile_count": self.profile_count,
            "x_points": self.x_points,
            "notification_counts": notification_counts,
            "raw_content_sha256": self.content_sha256(),
        })
        with (directory / "metadata.json").open("w", encoding="utf-8") as handle:
            json.dump(metadata, handle, indent=2, allow_nan=False)
            handle.write("\n")
        return directory

    @classmethod
    def load(cls, directory: Path) -> "RotationScanSession":
        directory = Path(directory)
        with (directory / "metadata.json").open("r", encoding="utf-8") as handle:
            metadata = json.load(handle)
        with np.load(directory / "raw_scan.npz") as arrays:
            session = cls(
                height=arrays["height"].copy(),
                luminance=(
                    arrays["luminance"].copy()
                    if "luminance" in arrays.files else None),
                trigger_counts=arrays["trigger_counts"].copy(),
                encoder_counts=arrays["encoder_counts"].copy(),
                timer_counts=arrays["timer_counts_0_1_ms"].copy(),
                z_phase_flags=arrays["z_phase_flags"].copy(),
                metadata=metadata,
                notifications=(
                    arrays["callback_notifications"].astype(
                        np.uint32).tolist()
                    if "callback_notifications" in arrays.files else [
                        int(value, 16) if isinstance(value, str) else int(value)
                        for value in metadata.get("notifications", [])
                    ]),
            ).validate()
        expected_hash = metadata.get("raw_content_sha256")
        if expected_hash and session.content_sha256() != expected_hash:
            raise ValueError("saved raw scan content hash does not match metadata")
        return session
