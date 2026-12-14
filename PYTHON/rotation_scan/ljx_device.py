"""Phase 1 LJ-X device lifecycle, transactional settings, and timed capture."""

from __future__ import annotations

import ctypes
import threading
import time
from dataclasses import asdict, dataclass
from enum import Enum
from typing import Any, Callable

import numpy as np

from config import AcquisitionConfig, ConnectionConfig
from rotation_scan import (
    CallbackChunk,
    LJXDiagnosticSession,
    ProfileMetadata,
    SETTING_DEPTH_RUNNING,
    format_return_code,
    parse_ipv4,
)
from scan_data import RotationScanSession, analyze_raw_scan


class DeviceState(str, Enum):
    DISCONNECTED = "DISCONNECTED"
    CONNECTED = "CONNECTED"
    PREPARED = "PREPARED"
    ACQUIRING = "ACQUIRING"
    STOPPING = "STOPPING"
    CLOSED = "CLOSED"


@dataclass(frozen=True)
class SettingSpec:
    name: str
    setting_type: int
    category: int
    item: int
    size: int = 4
    target1: int = 0
    target2: int = 0
    target3: int = 0
    target4: int = 0


@dataclass
class SettingChange:
    spec: SettingSpec
    original: bytes
    requested: bytes
    readback: bytes
    changed: bool
    restored: bool = False
    restore_readback: bytes | None = None
    restore_error: str | None = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.spec.name,
            "type_hex": f"0x{self.spec.setting_type:02X}",
            "category_hex": f"0x{self.spec.category:02X}",
            "item_hex": f"0x{self.spec.item:02X}",
            "original_hex": self.original.hex(" "),
            "requested_hex": self.requested.hex(" "),
            "readback_hex": self.readback.hex(" "),
            "changed": self.changed,
            "restored": self.restored,
            "restore_readback_hex": (
                self.restore_readback.hex(" ")
                if self.restore_readback is not None else None),
            "restore_error": self.restore_error,
            "depth": "RUNNING",
            "save_area_written": False,
        }


class LJXDevice(LJXDiagnosticSession):
    """Stateful LJ-X device with fail-safe RUNNING-setting restoration."""

    def __init__(
            self,
            connection: ConnectionConfig,
            callback_profile_count: int = 1,
            logger: Callable[[str], None] | None = None):
        connection.validate()
        super().__init__(
            device_id=connection.device_id,
            ip_address=parse_ipv4(connection.ip),
            command_port=connection.command_port,
            high_speed_port=connection.high_speed_port,
            callback_profile_count=callback_profile_count,
        )
        self.connection = connection
        self.state = DeviceState.DISCONNECTED
        self.setting_changes: list[SettingChange] = []
        self.geometry_setting_snapshot: dict[str, Any] = {}
        self.identity: dict[str, Any] | None = None
        self.active_program: int | None = None
        self._logger = logger or (lambda message: None)

    def _log(self, message: str) -> None:
        self._logger(message)

    def _require_state(self, *allowed: DeviceState) -> None:
        if self.state not in allowed:
            expected = ", ".join(value.value for value in allowed)
            raise RuntimeError(
                f"operation requires state {expected}; current state is "
                f"{self.state.value}")

    def __enter__(self) -> "LJXDevice":
        self.connect()
        return self

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> bool:
        del traceback
        cleanup_errors: list[Exception] = []
        try:
            self.finalize_high_speed()
        except Exception as error:
            cleanup_errors.append(error)
            self.cleanup_warnings.append(str(error))
        try:
            self.restore_settings()
        except Exception as error:  # Preserve the original acquisition error.
            cleanup_errors.append(error)
            self.cleanup_warnings.append(str(error))
        finally:
            self.close()
        if cleanup_errors and exc is None:
            raise RuntimeError(
                "device cleanup failed: "
                + "; ".join(str(error) for error in cleanup_errors))
        return False

    def connect(self) -> None:
        self._require_state(DeviceState.DISCONNECTED)
        try:
            super().connect()
        except Exception:
            super().close()
            self.state = DeviceState.CLOSED
            raise
        self.state = DeviceState.CONNECTED
        self._log(
            f"Connected to {self.connection.ip}:{self.connection.command_port}")

    def _target(self, spec: SettingSpec) -> Any:
        target = self.wrapper.LJX8IF_TARGET_SETTING()
        target.byType = spec.setting_type
        target.byCategory = spec.category
        target.byItem = spec.item
        target.reserve = 0
        target.byTarget1 = spec.target1
        target.byTarget2 = spec.target2
        target.byTarget3 = spec.target3
        target.byTarget4 = spec.target4
        return target

    def get_running_setting(self, spec: SettingSpec) -> bytes:
        self._require_state(DeviceState.CONNECTED)
        data = (ctypes.c_ubyte * spec.size)()
        self._call(
            self.wrapper.LJX8IF_GetSetting,
            "LJX8IF_GetSetting",
            self.device_id,
            SETTING_DEPTH_RUNNING,
            self._target(spec),
            data,
            len(data),
        )
        return bytes(data)

    def _set_running_setting(self, spec: SettingSpec, value: bytes) -> None:
        self._require_state(DeviceState.CONNECTED)
        if len(value) != spec.size:
            raise ValueError(
                f"{spec.name} requires {spec.size} bytes, received {len(value)}")
        data = (ctypes.c_ubyte * spec.size).from_buffer_copy(value)
        detailed_error = ctypes.c_uint()
        result = int(self.wrapper.LJX8IF_SetSetting(
            self.device_id,
            SETTING_DEPTH_RUNNING,
            self._target(spec),
            data,
            len(data),
            detailed_error,
        ))
        if result != 0:
            raise RuntimeError(
                f"setting {spec.name} failed: {format_return_code(result)}; "
                f"detailed error 0x{detailed_error.value:08X}")

    def apply_verified_setting(self, spec: SettingSpec, requested: bytes) -> None:
        """Snapshot, optionally write, and read back one RUNNING setting."""

        original = self.get_running_setting(spec)
        self._log(f"{spec.name}: original {original.hex(' ')}")
        changed = original != requested
        if changed:
            self._set_running_setting(spec, requested)
        readback = self.get_running_setting(spec)
        change = SettingChange(
            spec=spec,
            original=original,
            requested=requested,
            readback=readback,
            changed=changed,
            restored=not changed,
            restore_readback=original if not changed else None,
        )
        self.setting_changes.append(change)
        if readback != requested:
            raise RuntimeError(
                f"{spec.name} readback mismatch: requested "
                f"{requested.hex(' ')}, received {readback.hex(' ')}")
        self._log(
            f"{spec.name}: {'changed' if changed else 'already correct'} and verified")

    def configure_timed_capture(
            self,
            acquisition: AcquisitionConfig,
            active_program: int | None = None) -> dict[str, Any]:
        """Apply the documented continuous 20 Hz-style RUNNING preset."""

        self._require_state(DeviceState.CONNECTED)
        acquisition.validate()
        self.identity = self.read_identity_and_status()
        detected_program = self.identity.get("active_program")
        if detected_program is None:
            raise RuntimeError("controller did not report an active program")
        detected_program = int(detected_program)
        if active_program is not None and int(active_program) != detected_program:
            raise RuntimeError(
                f"requested program {active_program}, but active program is "
                f"{detected_program}; Phase 1 does not switch programs")
        self.active_program = detected_program
        program_type = 0x10 + detected_program

        settings = (
            (SettingSpec("batch measurement", program_type, 0x00, 0x03),
             bytes((0, 0, 0, 0))),
            (SettingSpec("sampling cycle", program_type, 0x00, 0x02),
             bytes((acquisition.sampling_code, 0, 0, 0))),
            (SettingSpec("trigger mode", program_type, 0x00, 0x01),
             bytes((0, 0, 0, 0))),
            (SettingSpec("luminance output", 0x02, 0x00, 0x0B),
             bytes((1 if acquisition.require_luminance else 0, 0, 0, 0))),
        )
        try:
            for spec, value in settings:
                self.apply_verified_setting(spec, value)
            self.geometry_setting_snapshot = self._read_geometry_setting_snapshot(
                program_type)
        except Exception:
            self.restore_settings()
            raise
        return self.settings_report()

    def _read_geometry_setting_snapshot(self, program_type: int) -> dict[str, Any]:
        """Read documented settings that can change the profile coordinate frame."""

        specifications = (
            SettingSpec("measurement range Z", program_type, 0x01, 0x03, size=8),
            SettingSpec("reverse X", program_type, 0x02, 0x06),
            SettingSpec("reverse Z", program_type, 0x02, 0x07),
            SettingSpec("shift X", program_type, 0x02, 0x08),
            SettingSpec("shift Z", program_type, 0x02, 0x09),
            SettingSpec("tilt correction", program_type, 0x02, 0x0F, size=28),
            SettingSpec("height correction", program_type, 0x02, 0x10, size=28),
        )
        raw = {spec.name: self.get_running_setting(spec) for spec in specifications}
        result = self._decode_geometry_setting_snapshot(raw)
        self._log(
            "Geometry settings snapshot: "
            f"shift Z {result['shift_z_mm']:+.6f} mm; reverse Z "
            f"{'ON' if result['reverse_z'] else 'OFF'}; range Z "
            f"{result['measurement_range_z']['raw_hex']}")
        return result

    @staticmethod
    def _decode_geometry_setting_snapshot(
            raw: dict[str, bytes]) -> dict[str, Any]:
        """Decode the documented coordinate-frame settings without mutation."""

        shift_x = int.from_bytes(raw["shift X"], "little", signed=True) / 100_000.0
        shift_z = int.from_bytes(raw["shift Z"], "little", signed=True) / 100_000.0
        range_z = raw["measurement range Z"]
        return {
            "source": "documented RUNNING settings read before acquisition",
            "measurement_range_z": {
                "raw_hex": range_z.hex(" "),
                "range_code": int(range_z[0]),
                "center_percent": int.from_bytes(
                    range_z[2:4], "little", signed=False) / 10.0,
                "range_expansion_enabled": bool(range_z[4]),
            },
            "reverse_x": bool(raw["reverse X"][0]),
            "reverse_z": bool(raw["reverse Z"][0]),
            "shift_x_mm": shift_x,
            "shift_z_mm": shift_z,
            "tilt_correction": {
                "enabled": bool(raw["tilt correction"][0]),
                "raw_hex": raw["tilt correction"].hex(" "),
            },
            "height_correction": {
                "enabled": bool(raw["height correction"][0]),
                "raw_hex": raw["height correction"].hex(" "),
            },
        }

    def settings_report(self) -> dict[str, Any]:
        return {
            "active_program": self.active_program,
            "changes": [change.as_dict() for change in self.setting_changes],
            "geometry_setting_snapshot": self.geometry_setting_snapshot,
            "all_readbacks_verified": all(
                change.readback == change.requested
                for change in self.setting_changes),
            "all_changed_settings_restored": all(
                change.restored for change in self.setting_changes),
            "save_area_written": False,
        }

    def restore_settings(self) -> None:
        """Restore every changed setting in reverse application order."""

        if self.state in (DeviceState.DISCONNECTED, DeviceState.CLOSED):
            if any(change.changed and not change.restored
                   for change in self.setting_changes):
                raise RuntimeError(
                    "cannot restore settings because communication is closed")
            return
        if self.state is not DeviceState.CONNECTED:
            self.finalize_high_speed()
        errors: list[str] = []
        for change in reversed(self.setting_changes):
            if not change.changed or change.restored:
                continue
            try:
                self._set_running_setting(change.spec, change.original)
                readback = self.get_running_setting(change.spec)
                change.restore_readback = readback
                if readback != change.original:
                    raise RuntimeError(
                        f"restore readback mismatch: expected "
                        f"{change.original.hex(' ')}, received {readback.hex(' ')}")
                change.restored = True
                self._log(f"{change.spec.name}: original RUNNING value restored")
            except Exception as error:
                change.restore_error = str(error)
                errors.append(f"{change.spec.name}: {error}")
        if errors:
            raise RuntimeError("setting restoration failed: " + "; ".join(errors))

    def prepare_timed_capture(
            self,
            acquisition: AcquisitionConfig) -> ProfileMetadata:
        self._require_state(DeviceState.CONNECTED)
        if self.active_program is None:
            raise RuntimeError("configure the timed capture before preparing it")
        if acquisition.warmup_seconds:
            self._log(
                f"Waiting {acquisition.warmup_seconds:.3f} s for controller "
                "filters to warm up")
            time.sleep(acquisition.warmup_seconds)
        metadata = super().prepare_high_speed()
        self.state = DeviceState.PREPARED
        try:
            acquisition.validate(
                x_points=metadata.x_points,
                luminance_output=metadata.luminance_output)
            if acquisition.require_luminance and not metadata.luminance_output:
                raise RuntimeError(
                    "controller pre-start reports that luminance output is disabled")
            if metadata.profiles_per_trigger != 1:
                raise RuntimeError(
                    "Phase 1 expects exactly one profile per continuous trigger; "
                    f"controller reported {metadata.profiles_per_trigger}")
        except Exception:
            self.finalize_high_speed()
            raise
        self._log(
            f"Prepared high-speed stream: {metadata.x_points} X points, "
            f"luminance={'yes' if metadata.luminance_output else 'no'}")
        return metadata

    def finalize_high_speed(self) -> None:
        if self.state is DeviceState.ACQUIRING:
            raise RuntimeError("cannot finalize while acquisition is active")
        super().finalize_high_speed()
        if self.state not in (DeviceState.DISCONNECTED, DeviceState.CLOSED):
            self.state = DeviceState.CONNECTED

    @staticmethod
    def _empty_capture_arrays(
            metadata: ProfileMetadata) -> tuple[np.ndarray, np.ndarray | None]:
        height = np.empty((0, metadata.x_points), dtype=np.uint16)
        luminance = (
            np.empty((0, metadata.x_points), dtype=np.uint16)
            if metadata.luminance_output else None)
        return height, luminance

    def acquire_timed(
            self,
            acquisition: AcquisitionConfig,
            cancel_event: threading.Event | None = None,
            progress_callback: Callable[[int, int], None] | None = None,
            ) -> RotationScanSession:
        """Receive exactly the requested controller-timed profile window."""

        self._require_state(DeviceState.PREPARED)
        if self.metadata is None:
            raise RuntimeError("profile metadata is unavailable")
        metadata = self.metadata
        acquisition.validate(metadata.x_points, metadata.luminance_output)
        cancel_event = cancel_event or threading.Event()
        self._reset_callback_state()

        consumed_chunks: list[CallbackChunk] = []
        consumed_condition = threading.Condition()
        consumer_stop = threading.Event()
        consumer_error: list[str] = []
        received_profiles = 0
        last_data_monotonic: float | None = None

        def consume_chunks() -> None:
            nonlocal received_profiles, last_data_monotonic
            try:
                while True:
                    self._data_event.wait(timeout=0.1)
                    self._data_event.clear()
                    with self._chunk_lock:
                        pending = self._chunks
                        self._chunks = []
                        callback_error = self._callback_error
                    if callback_error:
                        raise RuntimeError(callback_error)
                    if pending:
                        consumed_chunks.extend(pending)
                        with consumed_condition:
                            received_profiles += sum(
                                chunk.height.shape[0] for chunk in pending)
                            last_data_monotonic = max(
                                chunk.received_monotonic for chunk in pending)
                            consumed_condition.notify_all()
                    if consumer_stop.is_set():
                        with self._chunk_lock:
                            no_pending = not self._chunks
                        if no_pending:
                            return
            except Exception as error:
                consumer_error.append(f"{type(error).__name__}: {error}")
                with consumed_condition:
                    consumed_condition.notify_all()

        consumer = threading.Thread(
            target=consume_chunks,
            name="ljx-profile-consumer",
            daemon=True,
        )
        consumer.start()

        capture_started_local_time = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        capture_start = time.monotonic()
        capture_end = capture_start
        stop_reason = "unknown"
        interrupted = False
        start_succeeded = False
        last_reported_count = -1
        try:
            self._call(
                self.wrapper.LJX8IF_StartHighSpeedDataCommunication,
                "LJX8IF_StartHighSpeedDataCommunication",
                self.device_id,
            )
            self.high_speed_started = True
            start_succeeded = True
            self.state = DeviceState.ACQUIRING
            self._log(
                f"Acquiring {acquisition.expected_profiles} profiles at "
                f"{acquisition.frequency_hz} Hz")
            deadline = capture_start + acquisition.host_deadline_seconds
            while True:
                with consumed_condition:
                    current_count = received_profiles
                if (progress_callback is not None
                        and current_count != last_reported_count):
                    progress_callback(
                        min(current_count, acquisition.expected_profiles),
                        acquisition.expected_profiles)
                    last_reported_count = current_count
                if current_count >= acquisition.expected_profiles:
                    stop_reason = "profile_target_reached"
                    break
                if cancel_event.is_set():
                    stop_reason = "cancelled"
                    break
                if consumer_error:
                    stop_reason = "callback_error"
                    break
                if self._close_event.is_set():
                    stop_reason = "communication_stopped"
                    break
                if time.monotonic() >= deadline:
                    stop_reason = "watchdog_timeout"
                    break
                with consumed_condition:
                    consumed_condition.wait(timeout=0.05)
        except KeyboardInterrupt:
            interrupted = True
            stop_reason = "cancelled_by_user"
        finally:
            self.state = DeviceState.STOPPING
            stop_error: Exception | None = None
            try:
                if start_succeeded:
                    self._stop_high_speed()
            except Exception as error:
                stop_error = error
                consumer_error.append(
                    f"high-speed stop failed: {type(error).__name__}: {error}")
            finally:
                capture_end = time.monotonic()
                consumer_stop.set()
                self._data_event.set()
                consumer.join(timeout=2.0)
                if consumer.is_alive():
                    consumer_error.append(
                        "profile consumer did not stop within 2 seconds")
                self.state = DeviceState.PREPARED
            if stop_error is not None and stop_reason == "profile_target_reached":
                stop_reason = "high_speed_stop_error"

        if consumer_error and stop_reason == "profile_target_reached":
            stop_reason = "callback_error"

        if consumed_chunks:
            height = np.concatenate(
                [chunk.height for chunk in consumed_chunks], axis=0)
            luminance = None
            if all(chunk.luminance is not None for chunk in consumed_chunks):
                luminance = np.concatenate(
                    [chunk.luminance for chunk in consumed_chunks
                     if chunk.luminance is not None], axis=0)
            trigger_counts = np.concatenate(
                [chunk.trigger_counts for chunk in consumed_chunks])
            encoder_counts = np.concatenate(
                [chunk.encoder_counts for chunk in consumed_chunks])
            timer_counts = np.concatenate(
                [chunk.timer_counts for chunk in consumed_chunks])
            z_phase_flags = np.concatenate(
                [chunk.z_phase_flags for chunk in consumed_chunks])
        else:
            height, luminance = self._empty_capture_arrays(metadata)
            trigger_counts = np.empty(0, dtype=np.uint32)
            encoder_counts = np.empty(0, dtype=np.int32)
            timer_counts = np.empty(0, dtype=np.uint32)
            z_phase_flags = np.empty(0, dtype=np.bool_)

        transport_profile_count = int(height.shape[0])
        window_stop = min(
            transport_profile_count, acquisition.expected_profiles)
        window_height = height[:window_stop]
        window_luminance = (
            luminance[:window_stop] if luminance is not None else None)
        analysis = analyze_raw_scan(
            height=window_height,
            luminance=window_luminance,
            trigger_counts=trigger_counts[:window_stop],
            timer_counts=timer_counts[:window_stop],
            requested_frequency_hz=acquisition.frequency_hz,
            expected_profiles=acquisition.expected_profiles,
        )
        complete = bool(
            stop_reason == "profile_target_reached"
            and analysis["line_count_matches"]
            and analysis["trigger_counts_contiguous"]
            and analysis["frequency_within_one_percent"]
            and analysis["valid_points"] > 0
            and not consumer_error)
        with self._chunk_lock:
            notifications = list(self._callback_notifications)
        session_metadata = {
            "phase": 1,
            "complete": complete,
            "stop_reason": stop_reason,
            "cancelled_by_keyboard_interrupt": interrupted,
            "consumer_errors": consumer_error,
            "connection": self.connection.as_dict(),
            "acquisition": acquisition.as_dict(
                metadata.x_points, metadata.luminance_output),
            "identity": self.identity,
            "profile_metadata": asdict(metadata) | {
                "x_start_mm": metadata.x_start_mm,
                "x_pitch_mm": metadata.x_pitch_mm,
                "z_unit_mm": metadata.z_unit_mm,
            },
            "settings": self.settings_report(),
            "analysis": analysis,
            "acquisition_window": {
                "start_profile_index": 0,
                "stop_profile_index_exclusive": window_stop,
                "profile_count": window_stop,
            },
            "transport": {
                "received_profiles": transport_profile_count,
                "post_window_flush_profiles": max(
                    0, transport_profile_count - window_stop),
                "all_received_profiles_preserved": True,
            },
            "host_capture_seconds": capture_end - capture_start,
            "started_local_time": capture_started_local_time,
            "completed_local_time": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        }
        return RotationScanSession(
            height=height,
            luminance=luminance,
            trigger_counts=trigger_counts,
            encoder_counts=encoder_counts,
            timer_counts=timer_counts,
            z_phase_flags=z_phase_flags,
            notifications=notifications,
            metadata=session_metadata,
        ).validate()

    def close(self) -> None:
        if self.state is DeviceState.CLOSED:
            return
        super().close()
        self.state = DeviceState.CLOSED
