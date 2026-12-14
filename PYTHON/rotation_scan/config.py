"""Validated configuration models for rotational LJ-X acquisition."""

from __future__ import annotations

import ipaddress
import math
from dataclasses import asdict, dataclass


LJX_SAMPLING_CODE_TO_HZ = {
    0: 10,
    1: 20,
    2: 50,
    3: 100,
    4: 200,
    5: 500,
    6: 1000,
    7: 2000,
    8: 4000,
    9: 8000,
    10: 16000,
    11: 1500,
    12: 2500,
    13: 3000,
    14: 3500,
    15: 4500,
    16: 5000,
    17: 6000,
    18: 7000,
    19: 12000,
    20: 10000,
    21: 14000,
}
LJX_SAMPLING_HZ_TO_CODE = {
    frequency: code for code, frequency in LJX_SAMPLING_CODE_TO_HZ.items()
}
SUPPORTED_FREQUENCIES_HZ = tuple(sorted(LJX_SAMPLING_HZ_TO_CODE))


@dataclass(frozen=True)
class ConnectionConfig:
    """Connection parameters for one LJ-X8000A controller."""

    ip: str = "192.168.0.1"
    command_port: int = 24691
    high_speed_port: int = 24692
    device_id: int = 0

    def validate(self) -> "ConnectionConfig":
        ipaddress.IPv4Address(self.ip)
        for value, label in (
                (self.command_port, "command port"),
                (self.high_speed_port, "high-speed port")):
            if not 1 <= int(value) <= 65535:
                raise ValueError(f"{label} must be between 1 and 65535")
        if self.command_port == self.high_speed_port:
            raise ValueError("command and high-speed ports must be different")
        if int(self.device_id) < 0:
            raise ValueError("device ID cannot be negative")
        return self

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


@dataclass(frozen=True)
class AcquisitionConfig:
    """Requested controller-timed acquisition and host safety limits."""

    frequency_hz: int = 20
    duration_seconds: float = 5.0
    callback_profile_count: int = 1
    watchdog_margin_seconds: float = 5.0
    warmup_seconds: float = 0.25
    max_memory_mb: float = 512.0
    require_luminance: bool = True

    @property
    def sampling_code(self) -> int:
        try:
            return LJX_SAMPLING_HZ_TO_CODE[int(self.frequency_hz)]
        except KeyError as exc:
            supported = ", ".join(str(value) for value in SUPPORTED_FREQUENCIES_HZ)
            raise ValueError(
                f"unsupported LJ-X frequency {self.frequency_hz} Hz; "
                f"supported values: {supported}") from exc

    @property
    def expected_profiles(self) -> int:
        return int(math.ceil(float(self.frequency_hz) * self.duration_seconds))

    @property
    def controller_interval_seconds(self) -> float:
        return 1.0 / float(self.frequency_hz)

    @property
    def host_deadline_seconds(self) -> float:
        return self.duration_seconds + self.watchdog_margin_seconds

    def estimated_memory_bytes(
            self,
            x_points: int = 3200,
            luminance_output: bool | None = None) -> int:
        """Estimate retained arrays plus headers, excluding temporary copies."""

        if luminance_output is None:
            luminance_output = self.require_luminance
        bytes_per_profile = int(x_points) * 2
        if luminance_output:
            bytes_per_profile += int(x_points) * 2
        # trigger, encoder, timer, z-phase and modest list/array bookkeeping.
        bytes_per_profile += 32
        return self.expected_profiles * bytes_per_profile

    def validate(
            self,
            x_points: int = 3200,
            luminance_output: bool | None = None) -> "AcquisitionConfig":
        self.sampling_code
        if not math.isfinite(self.duration_seconds) or self.duration_seconds <= 0:
            raise ValueError("duration must be a finite value greater than zero")
        if self.duration_seconds > 3600:
            raise ValueError("duration cannot exceed the one-hour safety limit")
        if int(self.callback_profile_count) < 1:
            raise ValueError("callback profile count must be at least 1")
        if self.callback_profile_count > 128:
            raise ValueError("callback profile count cannot exceed 128")
        if self.callback_profile_count != 1:
            raise ValueError(
                "Phase 1 currently requires callback profile count 1 so the "
                "maximum-duration boundary is exact")
        if (not math.isfinite(self.watchdog_margin_seconds)
                or self.watchdog_margin_seconds <= 0):
            raise ValueError("watchdog margin must be greater than zero")
        if not math.isfinite(self.warmup_seconds) or self.warmup_seconds < 0:
            raise ValueError("warm-up duration cannot be negative")
        if not math.isfinite(self.max_memory_mb) or self.max_memory_mb <= 0:
            raise ValueError("maximum memory must be greater than zero")
        estimated = self.estimated_memory_bytes(x_points, luminance_output)
        memory_limit = int(self.max_memory_mb * 1024 * 1024)
        if estimated > memory_limit:
            raise ValueError(
                f"estimated raw acquisition memory is {estimated / 1024**2:.1f} "
                f"MiB, above the configured {self.max_memory_mb:.1f} MiB limit")
        return self

    def as_dict(
            self,
            x_points: int = 3200,
            luminance_output: bool | None = None) -> dict[str, object]:
        result = asdict(self)
        result.update({
            "sampling_code": self.sampling_code,
            "expected_profiles": self.expected_profiles,
            "controller_interval_seconds": self.controller_interval_seconds,
            "host_deadline_seconds": self.host_deadline_seconds,
            "estimated_memory_bytes": self.estimated_memory_bytes(
                x_points, luminance_output),
        })
        return result
