#!/usr/bin/env python
"""Phase 0 diagnostic for an LJ-X8000A controller and LJ-X8400 head.

The default command performs read-only identity and high-speed pre-start checks.
Passing --capture explicitly also starts one bounded software-triggered capture
using the controller's active program. With --temporary-external-trigger, only
the RUNNING trigger setting is changed temporarily, verified, and restored; the
controller SAVE area is never written.
"""

from __future__ import annotations

import argparse
import ctypes
import importlib
import ipaddress
import json
import platform
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np


SCRIPT_DIR = Path(__file__).resolve().parent
PYTHON_DIR = SCRIPT_DIR.parent
if str(PYTHON_DIR) not in sys.path:
    sys.path.insert(0, str(PYTHON_DIR))


DATA_NOTIFICATIONS = (0, 0x10000)
SETTING_DEPTH_RUNNING = 0x01
TRIGGER_MODES = {0: "continuous", 1: "external", 2: "encoder"}
LJX_SAMPLING_FREQUENCIES_HZ = {
    0: 10, 1: 20, 2: 50, 3: 100, 4: 200, 5: 500,
    6: 1000, 7: 2000, 8: 4000, 9: 8000, 10: 16000,
    11: 1500, 12: 2500, 13: 3000, 14: 3500, 15: 4500,
    16: 5000, 17: 6000, 18: 7000, 19: 12000, 20: 10000,
    21: 14000,
}

RETURN_CODES = {
    0x0000: "Normal termination",
    0x1000: "Failed to open the communication path",
    0x1001: "Communication path was not established",
    0x1002: "Failed to send the command",
    0x1003: "Failed to receive a response",
    0x1004: "Timed out waiting for a response",
    0x1005: "Failed to allocate memory",
    0x1006: "Invalid parameter",
    0x1007: "Invalid response data",
    0x1009: "High-speed communication initialization failed",
    0x100A: "High-speed communication was already initialized",
    0x100B: "A high-speed communication receive error already occurred",
    0x100C: "A supplied buffer is too short",
    0x4005: "Not enough memory for the PC image filter",
    0x4006: "Invalid PC image-filter settings",
    0x4007: "PC image filter is unsupported",
    0x4009: "PC image filter/library is not initialized",
    0x8080: (
        "Command is incompatible with the active measurement settings "
        "(LJX8IF_Trigger requires external-trigger mode)"),
    0x8081: "The requested data/start position is unavailable",
}

LJXwrap = None


class SDKCallError(RuntimeError):
    """Raised when an LJX8IF call returns a non-zero result."""

    def __init__(self, function_name: str, result: int):
        self.function_name = function_name
        self.result = int(result)
        super().__init__(
            f"{function_name} failed: {format_return_code(self.result)}")


@dataclass(frozen=True)
class ProfileMetadata:
    profiles_per_trigger: int
    x_points: int
    luminance_output: bool
    x_start_001_um: int
    x_pitch_001_um: int
    z_unit_001_um: int
    callback_profile_count: int

    @classmethod
    def from_ctypes(
            cls,
            value: Any,
            z_unit_001_um: int,
            callback_profile_count: int) -> "ProfileMetadata":
        return cls(
            profiles_per_trigger=int(value.byProfileCount),
            x_points=int(value.wProfileDataCount),
            luminance_output=bool(value.byLuminanceOutput),
            x_start_001_um=int(value.lXStart),
            x_pitch_001_um=int(value.lXPitch),
            z_unit_001_um=int(z_unit_001_um),
            callback_profile_count=int(callback_profile_count),
        )

    @property
    def x_start_mm(self) -> float:
        return self.x_start_001_um / 100000.0

    @property
    def x_pitch_mm(self) -> float:
        return self.x_pitch_001_um / 100000.0

    @property
    def z_unit_mm(self) -> float:
        return self.z_unit_001_um / 100000.0


@dataclass
class CallbackChunk:
    height: np.ndarray
    luminance: np.ndarray | None
    trigger_counts: np.ndarray
    encoder_counts: np.ndarray
    timer_counts: np.ndarray
    z_phase_flags: np.ndarray
    notification: int
    received_monotonic: float


@dataclass
class CaptureResult:
    height: np.ndarray
    luminance: np.ndarray | None
    trigger_counts: np.ndarray
    encoder_counts: np.ndarray
    timer_counts: np.ndarray
    z_phase_flags: np.ndarray
    notifications: list[int]
    triggers_issued: int
    trigger_to_data_seconds: float
    total_capture_seconds: float


def configure_sdk_search_path(sdk_directory: Path | None) -> None:
    candidates = []
    if sdk_directory is not None:
        candidates.append(sdk_directory.resolve())
    candidates.extend([
        (SCRIPT_DIR / "vendor" / "ljx").resolve(),
        PYTHON_DIR.resolve(),
    ])
    for candidate in reversed(candidates):
        if candidate.is_dir() and str(candidate) not in sys.path:
            sys.path.insert(0, str(candidate))


def load_ljxwrap() -> Any:
    """Load the matching LJ-X wrapper lazily.

    LJSwrap/LJS8_IF belongs to the LJ-S family and is intentionally rejected.
    """

    global LJXwrap
    if LJXwrap is not None:
        return LJXwrap
    import_errors = []
    loaded_wrapper = None
    for module_name in ("LJXAwrap", "ljxawrap", "LJXwrap"):
        try:
            loaded_wrapper = importlib.import_module(module_name)
            break
        except (ImportError, OSError) as exc:
            import_errors.append(f"{module_name}: {exc}")
    if loaded_wrapper is None:
        legacy_detail = ""
        if (PYTHON_DIR / "LJSwrap.py").exists():
            legacy_detail = (
                " The repository currently contains LJSwrap.py/LJS8_IF.dll; "
                "that is the LJ-S API and the LJ-X8000A rejects its commands "
                "with controller response 0x21.")
        raise RuntimeError(
            "The matching LJ-X8000A Python SDK is missing. Download the "
            "official Python Communication Library for LJ-X8000A, then keep "
            "its LJXAwrap.py (some releases use LJXwrap.py) and matching "
            "64-bit LJX8_IF.dll together under "
            "PYTHON/rotation_scan/vendor/ljx (or pass --sdk-directory)."
            f"{legacy_detail} Import/load errors: {'; '.join(import_errors)}")

    required_symbols = [
        "LJX8IF_ETHERNET_CONFIG",
        "LJX8IF_HIGH_SPEED_PRE_START_REQ",
        "LJX8IF_PROFILE_INFO",
        "LJX8IF_PROFILE_HEADER",
        "LJX8IF_CALLBACK_SIMPLE_ARRAY",
        "LJX8IF_GetHeadModel",
        "LJX8IF_GetSerialNumber",
        "LJX8IF_GetActiveProgram",
        "LJX8IF_GetAttentionStatus",
        "LJX8IF_GetError",
        "LJX8IF_GetHeadTemperature",
        "LJX8IF_GetZUnitSimpleArray",
        "LJX8IF_GetSetting",
        "LJX8IF_SetSetting",
        "LJX8IF_StartMeasure",
        "LJX8IF_StopMeasure",
        "LJX8IF_Trigger",
        "LJX8IF_InitializeHighSpeedDataCommunicationSimpleArray",
        "LJX8IF_PreStartHighSpeedDataCommunication",
        "LJX8IF_StartHighSpeedDataCommunication",
        "LJX8IF_StopHighSpeedDataCommunication",
        "LJX8IF_FinalizeHighSpeedDataCommunication",
        "LJX8IF_EthernetOpen",
        "LJX8IF_CommunicationClose",
    ]
    missing = [name for name in required_symbols if not hasattr(loaded_wrapper, name)]
    if missing:
        raise RuntimeError(
            "Loaded LJ-X wrapper is not the expected LJ-X8000A Python SDK; "
            "missing symbols: " + ", ".join(missing))
    LJXwrap = loaded_wrapper
    return LJXwrap


def parse_ipv4(value: str) -> tuple[int, int, int, int]:
    address = ipaddress.IPv4Address(value)
    return tuple(int(part) for part in str(address).split("."))


def validate_port(value: int, label: str) -> int:
    value = int(value)
    if value < 1 or value > 65535:
        raise ValueError(f"{label} must be between 1 and 65535")
    return value


def unsigned_result(result: int) -> int:
    return int(result) & 0xFFFFFFFF


def format_return_code(result: int) -> str:
    code = unsigned_result(result)
    if code in RETURN_CODES:
        description = RETURN_CODES[code]
    elif 0x8000 <= code <= 0x80FF:
        description = (
            f"Controller/head response error 0x{code - 0x8000:02X}; "
            "consult the LJ-X8000A reference manual")
    else:
        description = "Controller/head-specific or unknown error"
    return f"0x{code:04X} ({description})"


def decode_c_string(buffer: Any) -> str:
    return bytes(buffer.value).decode("ascii", errors="replace").strip()


def log(message: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {message}", flush=True)


def check_record(name: str, status: str, detail: str) -> dict[str, str]:
    status = status.upper()
    log(f"{status:4s}  {name}: {detail}")
    return {"name": name, "status": status, "detail": detail}


def analyze_capture(
        capture: CaptureResult,
        metadata: ProfileMetadata,
        expected_frequency_hz: float) -> dict[str, Any]:
    """Produce serializable integrity and signal statistics for one capture."""

    height = np.asarray(capture.height, dtype=np.uint16)
    received_lines = int(height.shape[0])
    total_points = int(height.size)
    valid_mask = height != 0
    valid_points = int(np.count_nonzero(valid_mask))
    invalid_points = total_points - valid_points

    trigger_counts = np.asarray(capture.trigger_counts, dtype=np.uint64)
    discontinuities = []
    duplicate_triggers = 0
    missing_triggers = 0
    for index in range(1, len(trigger_counts)):
        difference = (
            int(trigger_counts[index]) - int(trigger_counts[index - 1]))
        if difference != 1:
            discontinuities.append({
                "line_index": index,
                "previous": int(trigger_counts[index - 1]),
                "current": int(trigger_counts[index]),
                "difference": difference,
            })
            if difference == 0:
                duplicate_triggers += 1
            elif difference > 1:
                missing_triggers += difference - 1

    if valid_points:
        raw_valid = height[valid_mask].astype(np.float64)
        z_mm = (raw_valid - 32768.0) * metadata.z_unit_mm
        raw_range = [int(raw_valid.min()), int(raw_valid.max())]
        z_range_mm = [float(z_mm.min()), float(z_mm.max())]
    else:
        raw_range = None
        z_range_mm = None

    luminance = (
        np.asarray(capture.luminance, dtype=np.uint16)
        if capture.luminance is not None else None)
    if luminance is not None and luminance.size:
        luminance_stats = {
            "present": True,
            "minimum": int(luminance.min()),
            "maximum": int(luminance.max()),
            "nonzero_points": int(np.count_nonzero(luminance)),
            "nonzero_percent": float(
                100.0 * np.count_nonzero(luminance) / luminance.size),
        }
    else:
        luminance_stats = {
            "present": False,
            "minimum": None,
            "maximum": None,
            "nonzero_points": 0,
            "nonzero_percent": 0.0,
        }

    duration = float(capture.trigger_to_data_seconds)

    return {
        "received_lines": received_lines,
        "expected_lines_per_callback": metadata.callback_profile_count,
        "maximum_lines_from_issued_triggers": int(capture.triggers_issued),
        "line_count_within_trigger_bound": (
            0 < received_lines <= capture.triggers_issued),
        "x_points_per_line": int(height.shape[1]) if height.ndim == 2 else 0,
        "total_points": total_points,
        "valid_points": valid_points,
        "invalid_points": invalid_points,
        "invalid_percent": (
            100.0 * invalid_points / total_points if total_points else 100.0),
        "raw_valid_height_range": raw_range,
        "decoded_z_range_mm": z_range_mm,
        "luminance": luminance_stats,
        "first_trigger_count": (
            int(trigger_counts[0]) if len(trigger_counts) else None),
        "last_trigger_count": (
            int(trigger_counts[-1]) if len(trigger_counts) else None),
        "trigger_discontinuity_count": len(discontinuities),
        "trigger_discontinuities_first_20": discontinuities[:20],
        "estimated_missing_triggers": missing_triggers,
        "duplicate_triggers": duplicate_triggers,
        "encoder_counts": [int(value) for value in capture.encoder_counts],
        "timer_counts_0_1_ms": [int(value) for value in capture.timer_counts],
        "z_phase_flags": [bool(value) for value in capture.z_phase_flags],
        "notifications": [f"0x{value:08X}" for value in capture.notifications],
        "triggers_issued": int(capture.triggers_issued),
        "trigger_to_data_seconds": duration,
        "total_capture_seconds": float(capture.total_capture_seconds),
        "expected_frequency_hz_informational": float(expected_frequency_hz),
        "estimated_frequency_hz": None,
        "frequency_estimate_note": (
            "A bounded software-triggered Phase 0 test cannot validate the "
            "controller's continuous sampling frequency."),
    }


class LJXDiagnosticSession:
    """Own the complete DLL, command-channel, and high-speed-channel lifecycle."""

    def __init__(
            self,
            device_id: int,
            ip_address: tuple[int, int, int, int],
            command_port: int,
            high_speed_port: int,
            callback_profile_count: int):
        wrapper = load_ljxwrap()
        self.wrapper = wrapper
        self.device_id = int(device_id)
        self.ip_address = ip_address
        self.command_port = validate_port(command_port, "Command port")
        self.high_speed_port = validate_port(high_speed_port, "High-speed port")
        self.callback_profile_count = int(callback_profile_count)

        self.library_initialized = False
        self.communication_open = False
        self.high_speed_initialized = False
        self.high_speed_started = False
        self.batch_measurement_started = False
        self.ethernet_config = None
        self.metadata: ProfileMetadata | None = None

        self._chunks: list[CallbackChunk] = []
        self._callback_notifications: list[int] = []
        self._callback_error: str | None = None
        self._chunk_lock = threading.Lock()
        self._data_event = threading.Event()
        self._close_event = threading.Event()
        self._callback_ref = wrapper.LJX8IF_CALLBACK_SIMPLE_ARRAY(
            self._callback_simple_array)
        self.cleanup_warnings: list[str] = []

    def _program_target(
            self,
            program: int,
            category: int,
            item: int,
            target1: int = 0,
            target2: int = 0,
            target3: int = 0,
            target4: int = 0) -> Any:
        if program < 0 or program > 15:
            raise ValueError("Program number must be between 0 and 15")
        target = self.wrapper.LJX8IF_TARGET_SETTING()
        target.byType = 0x10 + program
        target.byCategory = category
        target.byItem = item
        target.reserve = 0
        target.byTarget1 = target1
        target.byTarget2 = target2
        target.byTarget3 = target3
        target.byTarget4 = target4
        return target

    def get_running_program_setting(
            self,
            program: int,
            category: int,
            item: int,
            size: int = 4,
            target1: int = 0) -> bytes:
        target = self._program_target(
            program, category, item, target1=target1)
        data = (ctypes.c_ubyte * size)()
        self._call(
            self.wrapper.LJX8IF_GetSetting,
            "LJX8IF_GetSetting",
            self.device_id,
            SETTING_DEPTH_RUNNING,
            target,
            data,
            len(data),
        )
        return bytes(data)

    def set_running_program_setting(
            self,
            program: int,
            category: int,
            item: int,
            value: bytes) -> None:
        if len(value) != 4:
            raise ValueError("LJ-X program setting values must contain 4 bytes")
        target = self._program_target(program, category, item)
        data = (ctypes.c_ubyte * 4).from_buffer_copy(value)
        detailed_error = ctypes.c_uint()
        result = int(self.wrapper.LJX8IF_SetSetting(
            self.device_id,
            SETTING_DEPTH_RUNNING,
            target,
            data,
            len(data),
            detailed_error,
        ))
        if result != 0:
            raise RuntimeError(
                "LJX8IF_SetSetting failed: "
                f"{format_return_code(result)}; detailed setting error "
                f"0x{detailed_error.value:08X}")

    @staticmethod
    def _raise_if_error(result: int, function_name: str) -> None:
        if int(result) != 0:
            raise SDKCallError(function_name, result)

    def _call(self, function: Any, function_name: str, *args: Any) -> None:
        self._raise_if_error(function(*args), function_name)

    def connect(self) -> None:
        if hasattr(self.wrapper, "LJX8IF_Initialize"):
            self._call(self.wrapper.LJX8IF_Initialize, "LJX8IF_Initialize")
            self.library_initialized = True

        config = self.wrapper.LJX8IF_ETHERNET_CONFIG()
        for index, octet in enumerate(self.ip_address):
            config.abyIpAddress[index] = octet
        config.wPortNo = self.command_port
        self._call(
            self.wrapper.LJX8IF_EthernetOpen,
            "LJX8IF_EthernetOpen",
            self.device_id,
            config,
        )
        self.ethernet_config = config
        self.communication_open = True

    def read_identity_and_status(self) -> dict[str, Any]:
        query_results: dict[str, dict[str, Any]] = {}

        def probe(name: str, function: Any, *args: Any) -> bool:
            result = int(function(*args))
            if result == 0:
                query_results[name] = {
                    "ok": True,
                    "return_code": "0x0000",
                }
                return True
            query_results[name] = {
                "ok": False,
                "return_code": f"0x{unsigned_result(result):04X}",
                "description": format_return_code(result),
            }
            return False

        head_model = ctypes.create_string_buffer(32)
        model_ok = probe(
            "head_model",
            self.wrapper.LJX8IF_GetHeadModel,
            self.device_id,
            head_model,
        )

        controller_serial = ctypes.create_string_buffer(32)
        head_serial = ctypes.create_string_buffer(32)
        serial_ok = probe(
            "serial_numbers",
            self.wrapper.LJX8IF_GetSerialNumber,
            self.device_id,
            controller_serial,
            head_serial,
        )

        active_program = ctypes.c_ubyte()
        program_ok = probe(
            "active_program",
            self.wrapper.LJX8IF_GetActiveProgram,
            self.device_id,
            active_program,
        )

        attention = ctypes.c_ushort()
        attention_ok = probe(
            "attention_status",
            self.wrapper.LJX8IF_GetAttentionStatus,
            self.device_id,
            attention,
        )

        maximum_errors = 16
        error_count = ctypes.c_ubyte()
        error_codes = (ctypes.c_ushort * maximum_errors)()
        errors_ok = probe(
            "controller_errors",
            self.wrapper.LJX8IF_GetError,
            self.device_id,
            maximum_errors,
            error_count,
            error_codes,
        )

        temperatures = [ctypes.c_short() for _ in range(3)]
        temperatures_ok = probe(
            "head_temperatures",
            self.wrapper.LJX8IF_GetHeadTemperature,
            self.device_id,
            *temperatures,
        )

        return {
            "queries": query_results,
            "head_model": decode_c_string(head_model) if model_ok else None,
            "controller_serial_number": (
                decode_c_string(controller_serial) if serial_ok else None),
            "head_serial_number": (
                decode_c_string(head_serial) if serial_ok else None),
            "active_program": int(active_program.value) if program_ok else None,
            "attention_status_hex": (
                f"0x{attention.value:04X}" if attention_ok else None),
            "trigger_error": (
                bool(attention.value & 0x0001) if attention_ok else None),
            "memory_full": (
                bool(attention.value & 0x0040) if attention_ok else None),
            "trigger_pass": (
                bool(attention.value & 0x0080) if attention_ok else None),
            "controller_error_codes": (
                [
                    f"0x{int(error_codes[index]):04X}"
                    for index in range(int(error_count.value))
                ] if errors_ok else None),
            "temperatures_c": (
                {
                    "sensor": temperatures[0].value / 100.0,
                    "processor": temperatures[1].value / 100.0,
                    "case": temperatures[2].value / 100.0,
                } if temperatures_ok else None),
        }

    def prepare_high_speed(self) -> ProfileMetadata:
        if self.ethernet_config is None:
            raise RuntimeError("Connect before preparing high-speed communication")
        self._call(
            self.wrapper.LJX8IF_InitializeHighSpeedDataCommunicationSimpleArray,
            "LJX8IF_InitializeHighSpeedDataCommunicationSimpleArray",
            self.device_id,
            self.ethernet_config,
            self.high_speed_port,
            self._callback_ref,
            self.callback_profile_count,
            0,
        )
        self.high_speed_initialized = True

        request = self.wrapper.LJX8IF_HIGH_SPEED_PRE_START_REQ()
        request.bySendPosition = 2
        profile_info = self.wrapper.LJX8IF_PROFILE_INFO()
        self._call(
            self.wrapper.LJX8IF_PreStartHighSpeedDataCommunication,
            "LJX8IF_PreStartHighSpeedDataCommunication",
            self.device_id,
            request,
            profile_info,
        )
        z_unit = ctypes.c_ushort()
        self._call(
            self.wrapper.LJX8IF_GetZUnitSimpleArray,
            "LJX8IF_GetZUnitSimpleArray",
            self.device_id,
            z_unit,
        )
        self.metadata = ProfileMetadata.from_ctypes(
            profile_info,
            z_unit.value,
            self.callback_profile_count,
        )
        return self.metadata

    def _reset_callback_state(self) -> None:
        with self._chunk_lock:
            self._chunks = []
            self._callback_notifications = []
            self._callback_error = None
        self._data_event.clear()
        self._close_event.clear()

    def _callback_simple_array(
            self,
            p_header: Any,
            p_height: Any,
            p_luminance: Any,
            luminance_enable: int,
            x_point_count: int,
            profile_count: int,
            notification: int,
            user: int) -> None:
        del user
        try:
            notification = int(notification)
            x_point_count = int(x_point_count)
            profile_count = int(profile_count)
            with self._chunk_lock:
                self._callback_notifications.append(notification)
            if notification & 0x0000010F:
                self._close_event.set()

            if (notification not in DATA_NOTIFICATIONS or profile_count <= 0
                    or not bool(p_header) or not bool(p_height)):
                return None

            point_count = x_point_count * profile_count
            height = np.ctypeslib.as_array(
                p_height, shape=(point_count,)).copy().reshape(
                    profile_count, x_point_count)

            luminance = None
            if int(luminance_enable) == 1 and bool(p_luminance):
                luminance = np.ctypeslib.as_array(
                    p_luminance, shape=(point_count,)).copy().reshape(
                        profile_count, x_point_count)

            header_size = ctypes.sizeof(self.wrapper.LJX8IF_PROFILE_HEADER)
            header_bytes = ctypes.string_at(p_header, profile_count * header_size)
            header_dtype = np.dtype({
                "names": [
                    "reserve",
                    "trigger_count",
                    "encoder_count",
                    "timer_count",
                ],
                "formats": ["<u4", "<u4", "<i4", "<u4"],
                "offsets": [0, 4, 8, 12],
                "itemsize": header_size,
            })
            headers = np.frombuffer(header_bytes, dtype=header_dtype).copy()
            chunk = CallbackChunk(
                height=height,
                luminance=luminance,
                trigger_counts=headers["trigger_count"].copy(),
                encoder_counts=headers["encoder_count"].copy(),
                timer_counts=headers["timer_count"].copy(),
                z_phase_flags=(headers["reserve"] & 0x80 != 0),
                notification=notification,
                received_monotonic=time.monotonic(),
            )
            with self._chunk_lock:
                self._chunks.append(chunk)
            self._data_event.set()
        except Exception as exc:  # ctypes callbacks must not leak exceptions.
            with self._chunk_lock:
                self._callback_error = f"{type(exc).__name__}: {exc}"
            self._data_event.set()
        return None

    def _read_attention_status(self) -> int:
        status = ctypes.c_ushort()
        self._call(
            self.wrapper.LJX8IF_GetAttentionStatus,
            "LJX8IF_GetAttentionStatus",
            self.device_id,
            status,
        )
        return int(status.value)

    def _stop_high_speed(self) -> None:
        if not self.high_speed_started:
            return
        result = self.wrapper.LJX8IF_StopHighSpeedDataCommunication(self.device_id)
        self.high_speed_started = False
        self._raise_if_error(result, "LJX8IF_StopHighSpeedDataCommunication")
        self._close_event.wait(timeout=2.0)

    def finalize_high_speed(self) -> None:
        if self.high_speed_started:
            self._stop_high_speed()
        if self.high_speed_initialized:
            result = self.wrapper.LJX8IF_FinalizeHighSpeedDataCommunication(
                self.device_id)
            self.high_speed_initialized = False
            self._raise_if_error(
                result, "LJX8IF_FinalizeHighSpeedDataCommunication")

    def capture(
            self,
            capture_timeout_seconds: float,
            batch_measurement: bool,
            max_trigger_attempts: int,
            inter_trigger_wait_seconds: float) -> CaptureResult:
        if self.metadata is None:
            raise RuntimeError("Prepare high-speed communication before capture")
        self._reset_callback_state()
        capture_start = time.monotonic()
        trigger_time = None
        triggers_issued = 0
        primary_error = None
        try:
            self._call(
                self.wrapper.LJX8IF_StartHighSpeedDataCommunication,
                "LJX8IF_StartHighSpeedDataCommunication",
                self.device_id,
            )
            self.high_speed_started = True
            if batch_measurement:
                self._call(
                    self.wrapper.LJX8IF_StartMeasure,
                    "LJX8IF_StartMeasure",
                    self.device_id,
                )
                self.batch_measurement_started = True
            attention_status = self._read_attention_status()
            log(
                "Attention status immediately before trigger: "
                f"0x{attention_status:04X}")
            deadline = time.monotonic() + capture_timeout_seconds
            for attempt in range(1, max_trigger_attempts + 1):
                self._data_event.clear()
                self._call(
                    self.wrapper.LJX8IF_Trigger,
                    "LJX8IF_Trigger",
                    self.device_id,
                )
                triggers_issued += 1
                if trigger_time is None:
                    trigger_time = time.monotonic()
                log(f"Software trigger {attempt}/{max_trigger_attempts} accepted")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                wait_seconds = (
                    remaining if attempt == max_trigger_attempts else
                    min(inter_trigger_wait_seconds, remaining))
                callback_arrived = self._data_event.wait(timeout=wait_seconds)
                with self._chunk_lock:
                    callback_error = self._callback_error
                    chunks_so_far = list(self._chunks)
                if callback_error:
                    raise RuntimeError(
                        f"Callback processing failed: {callback_error}")
                if any(np.any(chunk.height != 0) for chunk in chunks_so_far):
                    log("At least one callback contains valid height data")
                    break
                if callback_arrived:
                    log(
                        "Callback data arrived but height is still entirely "
                        "invalid; continuing temporal-filter warm-up")
                else:
                    status_after_trigger = self._read_attention_status()
                    log(
                        f"No complete callback yet; attention after trigger "
                        f"{attempt}: 0x{status_after_trigger:04X}")
            with self._chunk_lock:
                have_chunks = bool(self._chunks)
            if not have_chunks:
                raise TimeoutError(
                    "No complete callback data arrived within "
                    f"{capture_timeout_seconds:.1f} seconds after "
                    f"{triggers_issued} trigger(s)")
            with self._chunk_lock:
                callback_error = self._callback_error
            if callback_error:
                raise RuntimeError(f"Callback processing failed: {callback_error}")
        except Exception as exc:
            primary_error = exc
            raise
        finally:
            try:
                if self.batch_measurement_started:
                    self._call(
                        self.wrapper.LJX8IF_StopMeasure,
                        "LJX8IF_StopMeasure",
                        self.device_id,
                    )
                    self.batch_measurement_started = False
                self._stop_high_speed()
            except Exception:
                if primary_error is None:
                    raise
                self.cleanup_warnings.append(
                    "High-speed stop also failed while handling the capture error")

        capture_end = time.monotonic()
        with self._chunk_lock:
            chunks = list(self._chunks)
        if not chunks:
            raise RuntimeError("The data event was set but no complete chunk was stored")

        height = np.concatenate([chunk.height for chunk in chunks], axis=0)
        luminance = None
        if all(chunk.luminance is not None for chunk in chunks):
            luminance = np.concatenate(
                [chunk.luminance for chunk in chunks if chunk.luminance is not None],
                axis=0,
            )
        first_data_time = min(chunk.received_monotonic for chunk in chunks)
        return CaptureResult(
            height=height,
            luminance=luminance,
            trigger_counts=np.concatenate(
                [chunk.trigger_counts for chunk in chunks]),
            encoder_counts=np.concatenate(
                [chunk.encoder_counts for chunk in chunks]),
            timer_counts=np.concatenate(
                [chunk.timer_counts for chunk in chunks]),
            z_phase_flags=np.concatenate(
                [chunk.z_phase_flags for chunk in chunks]),
            notifications=[chunk.notification for chunk in chunks],
            triggers_issued=triggers_issued,
            trigger_to_data_seconds=(
                first_data_time - trigger_time if trigger_time is not None else 0.0),
            total_capture_seconds=capture_end - capture_start,
        )

    def close(self) -> None:
        if self.high_speed_started:
            try:
                self._stop_high_speed()
            except Exception as exc:
                self.cleanup_warnings.append(str(exc))

        if self.high_speed_initialized:
            try:
                self.finalize_high_speed()
            except Exception as exc:
                self.cleanup_warnings.append(str(exc))

        if self.communication_open:
            result = self.wrapper.LJX8IF_CommunicationClose(self.device_id)
            if int(result) != 0:
                self.cleanup_warnings.append(
                    "LJX8IF_CommunicationClose: " + format_return_code(result))
            self.communication_open = False

        if self.library_initialized and hasattr(self.wrapper, "LJX8IF_Finalize"):
            result = self.wrapper.LJX8IF_Finalize()
            if int(result) != 0:
                self.cleanup_warnings.append(
                    "LJX8IF_Finalize: " + format_return_code(result))
            self.library_initialized = False


def add_capture_checks(
        checks: list[dict[str, str]], analysis: dict[str, Any]) -> None:
    if analysis["line_count_within_trigger_bound"]:
        checks.append(check_record(
            "capture line count",
            "pass",
            f"received {analysis['received_lines']} profile(s) from "
            f"{analysis['maximum_lines_from_issued_triggers']} trigger(s)",
        ))
    else:
        checks.append(check_record(
            "capture line count",
            "fail",
            f"received {analysis['received_lines']} profile(s) from "
            f"{analysis['maximum_lines_from_issued_triggers']} trigger(s)",
        ))

    discontinuities = analysis["trigger_discontinuity_count"]
    checks.append(check_record(
        "trigger count continuity",
        "pass" if discontinuities == 0 else "fail",
        f"{discontinuities} discontinuities",
    ))
    valid_percent = 100.0 - float(analysis["invalid_percent"])
    checks.append(check_record(
        "valid height data",
        "pass" if valid_percent > 0.0 else "fail",
        f"{valid_percent:.2f}% valid points; inspect ROI/profile visually later",
    ))
    luminance = analysis["luminance"]
    luminance_ok = (
        luminance["present"] and luminance["nonzero_points"] > 0
        and luminance["maximum"] > luminance["minimum"])
    checks.append(check_record(
        "luminance data",
        "pass" if luminance_ok else "warn",
        (
            f"range {luminance['minimum']}..{luminance['maximum']}; "
            f"{luminance['nonzero_percent']:.2f}% nonzero"
            if luminance["present"] else "not returned"),
    ))


def write_results(
        output_root: Path,
        report: dict[str, Any],
        capture: CaptureResult | None) -> Path:
    run_name = time.strftime("phase0_%Y%m%d_%H%M%S")
    run_directory = output_root / run_name
    suffix = 1
    while run_directory.exists():
        run_directory = output_root / f"{run_name}_{suffix}"
        suffix += 1
    run_directory.mkdir(parents=True)

    report_path = run_directory / "diagnostic_report.json"
    with report_path.open("w", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2, allow_nan=False)
        handle.write("\n")

    if capture is not None:
        arrays = {
            "height": capture.height,
            "trigger_counts": capture.trigger_counts,
            "encoder_counts": capture.encoder_counts,
            "timer_counts_0_1_ms": capture.timer_counts,
            "z_phase_flags": capture.z_phase_flags,
        }
        if capture.luminance is not None:
            arrays["luminance"] = capture.luminance
        np.savez_compressed(run_directory / "raw_capture.npz", **arrays)
    return run_directory


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Read-only Phase 0 diagnostic for LJ-X8000A/LJ-X8400. Add "
            "--capture to explicitly perform a bounded profile test using "
            "the active factory program."))
    parser.add_argument("--ip", default="192.168.0.1")
    parser.add_argument("--command-port", type=int, default=24691)
    parser.add_argument("--high-speed-port", type=int, default=24692)
    parser.add_argument("--device-id", type=int, default=0)
    parser.add_argument(
        "--sdk-directory",
        type=Path,
        help=(
            "Directory containing the matching LJXAwrap.py and 64-bit "
            "LJX8_IF.dll (some releases may name the wrapper LJXwrap.py). "
            "Default search includes "
            "PYTHON/rotation_scan/vendor/ljx."))
    parser.add_argument(
        "--capture",
        action="store_true",
        help="Explicitly arm high-speed communication and issue one trigger.")
    parser.add_argument(
        "--temporary-external-trigger",
        action="store_true",
        help=(
            "For --capture only: temporarily change the active program's "
            "RUNNING trigger mode to external, verify it, then restore the "
            "original 4-byte value. The SAVE area is never written."))
    parser.add_argument(
        "--callback-profile-count",
        type=int,
        default=1,
        help=(
            "Profiles requested per SimpleArray callback (default: 1). "
            "Phase 0 --capture currently requires exactly 1."))
    parser.add_argument(
        "--expected-frequency-hz",
        type=float,
        default=20.0,
        help=(
            "Informational comparison target only. Phase 0 does not configure "
            "this frequency (default: 20)."))
    parser.add_argument("--capture-timeout", type=float, default=15.0)
    parser.add_argument(
        "--max-trigger-attempts",
        type=int,
        default=5,
        help=(
            "Maximum software triggers used for temporal-filter warm-up and "
            "network packet flushing (default: 5)."))
    parser.add_argument(
        "--inter-trigger-wait",
        type=float,
        default=0.25,
        help="Seconds to wait for a callback before the flush trigger.")
    parser.add_argument(
        "--output",
        type=Path,
        default=SCRIPT_DIR / "diagnostics",
        help="Parent directory for timestamped diagnostic results.")
    parser.add_argument("--no-save", action="store_true")
    parser.add_argument("--debug", action="store_true")
    return parser


def validate_arguments(args: argparse.Namespace) -> tuple[int, int, int, int]:
    ip_address = parse_ipv4(args.ip)
    validate_port(args.command_port, "Command port")
    validate_port(args.high_speed_port, "High-speed port")
    if args.device_id < 0:
        raise ValueError("Device ID cannot be negative")
    if args.expected_frequency_hz <= 0:
        raise ValueError("Expected frequency must be greater than zero")
    if args.capture_timeout <= 0:
        raise ValueError("Capture timeout must be greater than zero")
    if args.max_trigger_attempts < 1:
        raise ValueError("Maximum trigger attempts must be at least 1")
    if args.inter_trigger_wait <= 0:
        raise ValueError("Inter-trigger wait must be greater than zero")
    if args.callback_profile_count < 1:
        raise ValueError("Callback profile count must be at least 1")
    if args.capture and args.callback_profile_count != 1:
        raise ValueError(
            "Phase 0 --capture supports one software-triggered profile; "
            "use --callback-profile-count 1")
    if args.temporary_external_trigger and not args.capture:
        raise ValueError("--temporary-external-trigger requires --capture")
    return ip_address


def run(args: argparse.Namespace) -> int:
    ip_address = validate_arguments(args)
    configure_sdk_search_path(args.sdk_directory)
    report: dict[str, Any] = {
        "phase": 0,
        "mode": "read-only diagnostic plus capture" if args.capture else "read-only",
        "created_local_time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "python": sys.version,
        "platform": platform.platform(),
        "connection": {
            "device_id": args.device_id,
            "ip": args.ip,
            "command_port": args.command_port,
            "high_speed_port": args.high_speed_port,
            "callback_profile_count": args.callback_profile_count,
        },
        "capture_requested": bool(args.capture),
        "temporary_external_trigger_requested": bool(
            args.temporary_external_trigger),
        "expected_frequency_hz_informational": args.expected_frequency_hz,
        "sdk_directory": (
            str(args.sdk_directory.resolve()) if args.sdk_directory else None),
        "checks": [],
    }
    checks: list[dict[str, str]] = report["checks"]
    capture: CaptureResult | None = None
    session: LJXDiagnosticSession | None = None
    active_program: int | None = None
    batch_measurement = False
    original_trigger_setting: bytes | None = None
    trigger_setting_changed = False
    exit_code = 1

    log("Phase 0 LJ-X8000A / LJ-X8400 diagnostic")
    if args.temporary_external_trigger:
        log(
            "Temporary RUNNING trigger-mode change requested; original value "
            "will be restored and the SAVE area will not be written")
    else:
        log("This version does not write or change controller settings")
    try:
        session = LJXDiagnosticSession(
            device_id=args.device_id,
            ip_address=ip_address,
            command_port=args.command_port,
            high_speed_port=args.high_speed_port,
            callback_profile_count=args.callback_profile_count,
        )
        report["dll_path"] = str(getattr(session.wrapper, "dllabspath", "unknown"))
        report["wrapper_path"] = str(getattr(session.wrapper, "__file__", "unknown"))
        session.connect()
        checks.append(check_record(
            "command connection",
            "pass",
            f"connected to {args.ip}:{args.command_port}",
        ))

        identity = session.read_identity_and_status()
        report["identity_and_status"] = identity
        model_query = identity["queries"]["head_model"]
        if model_query["ok"]:
            model_matches = identity["head_model"].upper().startswith("LJ-X8400")
            checks.append(check_record(
                "head model",
                "pass" if model_matches else "fail",
                identity["head_model"] or "empty model string",
            ))
        else:
            checks.append(check_record(
                "head model query",
                "warn",
                model_query["description"],
            ))

        errors_query = identity["queries"]["controller_errors"]
        if errors_query["ok"]:
            controller_errors = identity["controller_error_codes"] or []
            checks.append(check_record(
                "controller errors",
                "pass" if not controller_errors else "warn",
                ("none reported" if not controller_errors else
                 ", ".join(controller_errors)),
            ))
        else:
            checks.append(check_record(
                "controller error query",
                "warn",
                errors_query["description"],
            ))

        attention_query = identity["queries"]["attention_status"]
        if attention_query["ok"]:
            attention_flags = []
            if identity["trigger_error"]:
                attention_flags.append("TRG_ERROR")
            if identity["memory_full"]:
                attention_flags.append("MEM_FULL")
            if identity["trigger_pass"]:
                attention_flags.append("TRG_PASS")
            unknown_bits = int(identity["attention_status_hex"], 16) & ~0x00C1
            detail = (
                ", ".join(attention_flags) if attention_flags else "no defined flags")
            if unknown_bits:
                detail += f"; other/reserved bits=0x{unknown_bits:04X}"
            checks.append(check_record(
                "attention status",
                "warn" if (identity["trigger_error"] or identity["memory_full"])
                else "pass",
                detail,
            ))

        for query_name, query in identity["queries"].items():
            if query["ok"] or query_name in ("head_model", "controller_errors"):
                continue
            checks.append(check_record(
                query_name.replace("_", " ") + " query",
                "warn",
                query["description"],
            ))
        active_program_label = (
            str(identity["active_program"])
            if identity["active_program"] is not None else "unavailable")
        log(
            f"Controller serial {identity['controller_serial_number'] or 'unavailable'}; "
            f"head serial {identity['head_serial_number'] or 'unavailable'}; active "
            f"program {active_program_label}; attention "
            f"{identity['attention_status_hex'] or 'unavailable'}")

        if identity["active_program"] is None:
            raise RuntimeError(
                "Cannot inspect program settings because the active program "
                "number was unavailable")
        active_program = int(identity["active_program"])
        trigger_setting = session.get_running_program_setting(
            active_program, 0x00, 0x01)
        sampling_setting = session.get_running_program_setting(
            active_program, 0x00, 0x02)
        batch_setting = session.get_running_program_setting(
            active_program, 0x00, 0x03)
        trigger_mode = int(trigger_setting[0])
        sampling_code = int(sampling_setting[0])
        batch_measurement = bool(batch_setting[0])
        report["active_program_settings"] = {
            "trigger_mode_code": trigger_mode,
            "trigger_mode": TRIGGER_MODES.get(trigger_mode, "unknown"),
            "sampling_cycle_code": sampling_code,
            "sampling_frequency_hz": LJX_SAMPLING_FREQUENCIES_HZ.get(
                sampling_code),
            "batch_measurement": batch_measurement,
            "raw_trigger_mode_hex": trigger_setting.hex(" "),
            "raw_sampling_cycle_hex": sampling_setting.hex(" "),
            "raw_batch_measurement_hex": batch_setting.hex(" "),
        }
        range_x = session.get_running_program_setting(
            active_program, 0x01, 0x02)
        range_z = session.get_running_program_setting(
            active_program, 0x01, 0x03, size=8)
        dynamic_range = session.get_running_program_setting(
            active_program, 0x01, 0x05)
        exposure_time = session.get_running_program_setting(
            active_program, 0x01, 0x06)
        exposure_mode = session.get_running_program_setting(
            active_program, 0x01, 0x07)
        light_control_mode = session.get_running_program_setting(
            active_program, 0x01, 0x0B)
        light_upper = session.get_running_program_setting(
            active_program, 0x01, 0x0C)
        light_lower = session.get_running_program_setting(
            active_program, 0x01, 0x0D)
        peak_sensitivity = session.get_running_program_setting(
            active_program, 0x01, 0x0F)
        peak_selection = session.get_running_program_setting(
            active_program, 0x01, 0x11)
        invalid_interpolation = session.get_running_program_setting(
            active_program, 0x01, 0x10)
        peak_width_filter = session.get_running_program_setting(
            active_program, 0x01, 0x12)
        stray_light_suppression = session.get_running_program_setting(
            active_program, 0x01, 0x14)
        median_x = session.get_running_program_setting(
            active_program, 0x02, 0x0A)
        smoothing = session.get_running_program_setting(
            active_program, 0x02, 0x0B)
        median_time = session.get_running_program_setting(
            active_program, 0x02, 0x0C)
        averaging = session.get_running_program_setting(
            active_program, 0x02, 0x0D)
        invalid_time_processing = session.get_running_program_setting(
            active_program, 0x02, 0x0E)
        masks = [
            session.get_running_program_setting(
                active_program, 0x01, 0x0A, size=16, target1=index)
            for index in range(6)
        ]
        report["active_program_imaging_settings"] = {
            "measurement_range_x_code": int(range_x[0]),
            "measurement_range_x_center_0_1_percent": int.from_bytes(
                range_x[2:4], "little"),
            "measurement_range_z_code": int(range_z[0]),
            "measurement_range_z_center_0_1_percent": int.from_bytes(
                range_z[2:4], "little"),
            "z_range_expansion": bool(range_z[4]),
            "dynamic_range_code": int(dynamic_range[0]),
            "exposure_time_code": int(exposure_time[0]),
            "exposure_mode_code": int(exposure_mode[0]),
            "light_control_mode": (
                "auto" if light_control_mode[0] == 0 else "manual"),
            "light_control_upper": int(light_upper[0]),
            "light_control_lower": int(light_lower[0]),
            "peak_detection_sensitivity": int(peak_sensitivity[0]),
            "peak_selection_code": int(peak_selection[0]),
            "invalid_interpolation_count": int(invalid_interpolation[0]),
            "peak_width_filter_enabled": bool(peak_width_filter[0]),
            "peak_width_filter_strength": int(peak_width_filter[1]),
            "stray_light_suppression_enabled": bool(
                stray_light_suppression[0]),
            "stray_light_suppression_strength": int(
                stray_light_suppression[1]),
            "median_x_code": int(median_x[0]),
            "smoothing_code": int(smoothing[0]),
            "smoothing_shape_retention": bool(smoothing[1]),
            "median_time_code": int(median_time[0]),
            "averaging_code": int(averaging[0]),
            "averaging_profile_count": (
                1 << int(averaging[0]) if averaging[0] <= 8 else None),
            "invalid_time_process_count": int(invalid_time_processing[0]),
            "invalid_time_resume_count": int(invalid_time_processing[1]),
            "mask_modes": [int(mask[0]) for mask in masks],
            "raw_hex": {
                "measurement_range_x": range_x.hex(" "),
                "measurement_range_z": range_z.hex(" "),
                "dynamic_range": dynamic_range.hex(" "),
                "exposure_time": exposure_time.hex(" "),
                "exposure_mode": exposure_mode.hex(" "),
                "light_control_mode": light_control_mode.hex(" "),
                "light_control_upper": light_upper.hex(" "),
                "light_control_lower": light_lower.hex(" "),
                "peak_detection_sensitivity": peak_sensitivity.hex(" "),
                "peak_selection": peak_selection.hex(" "),
                "invalid_interpolation": invalid_interpolation.hex(" "),
                "peak_width_filter": peak_width_filter.hex(" "),
                "stray_light_suppression": stray_light_suppression.hex(" "),
                "median_x": median_x.hex(" "),
                "smoothing": smoothing.hex(" "),
                "median_time": median_time.hex(" "),
                "averaging": averaging.hex(" "),
                "invalid_time_processing": invalid_time_processing.hex(" "),
                "masks": [mask.hex(" ") for mask in masks],
            },
        }
        log(
            f"Program {active_program}: trigger mode "
            f"{TRIGGER_MODES.get(trigger_mode, 'unknown')} ({trigger_mode}), "
            f"sampling {LJX_SAMPLING_FREQUENCIES_HZ.get(sampling_code, 'unknown')} Hz, "
            f"batch={'on' if batch_measurement else 'off'}")
        log(
            "Imaging: X range code %d center %.1f%%; Z range code %d center "
            "%.1f%% expansion=%s; exposure code %d; light control %s"
            % (
                range_x[0],
                int.from_bytes(range_x[2:4], "little") / 10.0,
                range_z[0],
                int.from_bytes(range_z[2:4], "little") / 10.0,
                "on" if range_z[4] else "off",
                exposure_time[0],
                "auto" if light_control_mode[0] == 0 else "manual",
            ))

        if args.temporary_external_trigger:
            original_trigger_setting = trigger_setting
            if trigger_mode != 1:
                temporary_value = bytes((1, 0, 0, 0))
                session.set_running_program_setting(
                    active_program, 0x00, 0x01, temporary_value)
                trigger_setting_changed = True
                verified = session.get_running_program_setting(
                    active_program, 0x00, 0x01)
                if verified != temporary_value:
                    raise RuntimeError(
                        "Temporary external-trigger setting readback did not "
                        f"match: expected {temporary_value.hex(' ')}, got "
                        f"{verified.hex(' ')}")
                checks.append(check_record(
                    "temporary external-trigger setting",
                    "pass",
                    "RUNNING value changed and verified; SAVE area untouched",
                ))
                report["temporary_trigger_setting"] = {
                    "original_hex": original_trigger_setting.hex(" "),
                    "temporary_hex": temporary_value.hex(" "),
                    "readback_verified": True,
                    "save_area_written": False,
                    "restored": False,
                }
            else:
                checks.append(check_record(
                    "external-trigger setting",
                    "pass",
                    "active RUNNING setting was already external trigger",
                ))

        metadata = session.prepare_high_speed()
        report["profile_metadata"] = asdict(metadata) | {
            "x_start_mm": metadata.x_start_mm,
            "x_pitch_mm": metadata.x_pitch_mm,
            "z_unit_mm": metadata.z_unit_mm,
        }
        metadata_valid = (
            metadata.x_points > 0
            and metadata.profiles_per_trigger > 0
            and metadata.x_pitch_001_um > 0
            and metadata.z_unit_001_um > 0
        )
        checks.append(check_record(
            "high-speed pre-start",
            "pass" if metadata_valid else "fail",
            f"{metadata.x_points} X points; "
            f"profiles/trigger={metadata.profiles_per_trigger}; "
            f"luminance={'yes' if metadata.luminance_output else 'no'}",
        ))
        checks.append(check_record(
            "luminance availability",
            "pass" if metadata.luminance_output else "warn",
            ("available; printed image may be usable for overlap" if
             metadata.luminance_output else
             "not reported; printed image will not be assumed observable"),
        ))
        log(
            "Units: X pitch %.6f mm, Z %.6f mm/raw count"
            % (metadata.x_pitch_mm, metadata.z_unit_mm))

        if args.capture:
            log("CAPTURE REQUESTED: ensure the laser area is clear")
            log(
                f"Issuing at most {args.max_trigger_attempts} trigger(s) using "
                "the active controller program; "
                f"host timeout {args.capture_timeout:.1f} s")
            capture = session.capture(
                capture_timeout_seconds=args.capture_timeout,
                batch_measurement=batch_measurement,
                max_trigger_attempts=args.max_trigger_attempts,
                inter_trigger_wait_seconds=args.inter_trigger_wait,
            )
            analysis = analyze_capture(
                capture,
                metadata,
                args.expected_frequency_hz,
            )
            report["capture_analysis"] = analysis
            add_capture_checks(checks, analysis)
            estimate = analysis["estimated_frequency_hz"]
            if estimate is not None:
                log(
                    f"Approximate effective rate: {estimate:.3f} Hz "
                    f"(comparison target {args.expected_frequency_hz:.3f} Hz)")
                log("Rate estimate includes controller/callback latency")
        else:
            log("No trigger sent. Re-run with --capture for a bounded test capture.")

        exit_code = 0 if not any(
            check["status"] == "FAIL" for check in checks) else 1
    except KeyboardInterrupt:
        report["error"] = "Interrupted by user"
        log("Interrupted by user")
        exit_code = 130
    except Exception as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        log(f"FAIL  diagnostic: {report['error']}")
        if args.debug:
            import traceback
            traceback.print_exc()
        exit_code = 1
    finally:
        if session is not None:
            if trigger_setting_changed and original_trigger_setting is not None:
                try:
                    session.finalize_high_speed()
                    session.set_running_program_setting(
                        int(active_program),
                        0x00,
                        0x01,
                        original_trigger_setting,
                    )
                    restored = session.get_running_program_setting(
                        int(active_program), 0x00, 0x01)
                    if restored != original_trigger_setting:
                        raise RuntimeError(
                            "Trigger-mode restoration readback mismatch: "
                            f"expected {original_trigger_setting.hex(' ')}, "
                            f"got {restored.hex(' ')}")
                    report["temporary_trigger_setting"]["restored"] = True
                    checks.append(check_record(
                        "trigger-mode restoration",
                        "pass",
                        "original RUNNING value restored and verified",
                    ))
                except Exception as exc:
                    session.cleanup_warnings.append(
                        "Trigger-mode restoration failed: " + str(exc))
                    report.setdefault("temporary_trigger_setting", {})[
                        "restoration_error"] = str(exc)
                    exit_code = 1
            session.close()
            report["cleanup_warnings"] = session.cleanup_warnings
            for warning in session.cleanup_warnings:
                log(f"WARN  cleanup: {warning}")
        report["completed_local_time"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        if not args.no_save:
            try:
                run_directory = write_results(args.output, report, capture)
                log(f"Saved diagnostic results to {run_directory}")
            except Exception as exc:
                log(f"FAIL  could not save diagnostic results: {exc}")
                if exit_code == 0:
                    exit_code = 1

    if exit_code == 0:
        log("Phase 0 diagnostic completed without failed checks")
    else:
        log(f"Phase 0 diagnostic finished with exit code {exit_code}")
    return exit_code


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        return run(args)
    except (ValueError, ipaddress.AddressValueError) as exc:
        parser.error(str(exc))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
