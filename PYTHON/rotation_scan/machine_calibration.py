"""Reusable physical-distance to LJ-X processed-axis calibration."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class MachineAxisCalibration:
    calibration_id: str
    head_model: str
    head_serial_number: str
    controller_serial_number: str
    mounting_preset: str
    scanner_tilt_degrees: float
    measurement_datum: str
    reference_physical_distance_mm: float
    reference_processed_axis_coordinate_mm: float
    source_path: Path
    file_sha256: str
    evidence: dict[str, Any]

    def validate_session_identity(self, session_metadata: dict[str, Any]) -> None:
        identity = session_metadata.get("identity", {})
        expected = {
            "head_model": self.head_model,
            "head_serial_number": self.head_serial_number,
            "controller_serial_number": self.controller_serial_number,
        }
        for field, value in expected.items():
            observed = identity.get(field)
            if observed != value:
                raise ValueError(
                    f"machine calibration {self.calibration_id!r} expects "
                    f"{field}={value!r}, not {observed!r}")

    def validate_geometry_settings(
            self, session_metadata: dict[str, Any]) -> dict[str, Any]:
        """Reject a recorded coordinate-frame mismatch when evidence exists."""

        expected = self.evidence.get(
            "controller_geometry_settings_read_immediately_after_capture")
        settings = session_metadata.get("settings", {})
        observed = settings.get("geometry_setting_snapshot")
        if not isinstance(expected, dict):
            return {"status": "not_available_in_calibration"}
        if not isinstance(observed, dict) or not observed:
            return {
                "status": "not_recorded_in_source_session",
                "matched": None,
            }

        observed_values = {
            "active_program": settings.get("active_program"),
            "measurement_range_z_raw_hex": (
                observed.get("measurement_range_z", {}).get("raw_hex")),
            "reverse_x": observed.get("reverse_x"),
            "reverse_z": observed.get("reverse_z"),
            "shift_x_mm": observed.get("shift_x_mm"),
            "shift_z_mm": observed.get("shift_z_mm"),
            "tilt_correction_enabled": (
                observed.get("tilt_correction", {}).get("enabled")),
            "height_correction_enabled": (
                observed.get("height_correction", {}).get("enabled")),
        }
        mismatches = {
            field: {"expected": value, "observed": observed_values.get(field)}
            for field, value in expected.items()
            if observed_values.get(field) != value
        }
        if mismatches:
            detail = ", ".join(
                f"{field}: expected {values['expected']!r}, observed "
                f"{values['observed']!r}"
                for field, values in mismatches.items())
            raise ValueError(
                f"machine calibration {self.calibration_id!r} coordinate-frame "
                f"settings do not match this scan ({detail})")
        return {"status": "matched", "matched": True}

    @property
    def housing_to_processed_origin_offset_mm(self) -> float:
        return (
            self.reference_physical_distance_mm
            - self.reference_processed_axis_coordinate_mm)

    def processed_axis_coordinate(
            self,
            current_physical_distance_mm: float,
            mounting_preset: str,
            scanner_tilt_degrees: float,
    ) -> float:
        """Convert a repeatable housing measurement to processed axis depth."""

        distance = float(current_physical_distance_mm)
        if not math.isfinite(distance) or distance <= 0:
            raise ValueError("physical housing-to-centre distance must be positive")
        if mounting_preset != self.mounting_preset:
            raise ValueError(
                f"calibration {self.calibration_id!r} is for "
                f"{self.mounting_preset!r}, not {mounting_preset!r}")
        if not math.isclose(
                float(scanner_tilt_degrees), self.scanner_tilt_degrees,
                abs_tol=1e-9):
            raise ValueError(
                f"calibration {self.calibration_id!r} requires scanner tilt "
                f"{self.scanner_tilt_degrees:g} degrees")
        return (
            self.reference_processed_axis_coordinate_mm
            + distance
            - self.reference_physical_distance_mm)

    def provenance(self, current_physical_distance_mm: float) -> dict[str, Any]:
        return {
            "calibration_id": self.calibration_id,
            "calibration_file": str(self.source_path),
            "calibration_file_sha256": self.file_sha256,
            "head_model": self.head_model,
            "head_serial_number": self.head_serial_number,
            "controller_serial_number": self.controller_serial_number,
            "mounting_preset": self.mounting_preset,
            "scanner_tilt_degrees": self.scanner_tilt_degrees,
            "measurement_datum": self.measurement_datum,
            "reference_physical_distance_mm": (
                self.reference_physical_distance_mm),
            "reference_processed_axis_coordinate_mm": (
                self.reference_processed_axis_coordinate_mm),
            "housing_to_processed_origin_offset_mm": (
                self.housing_to_processed_origin_offset_mm),
            "current_physical_distance_mm": float(current_physical_distance_mm),
            "formula": (
                "processed_axis_current = processed_axis_reference + "
                "physical_distance_current - physical_distance_reference"),
            "evidence": self.evidence,
        }


def load_machine_axis_calibration(path: Path) -> MachineAxisCalibration:
    path = Path(path).resolve()
    data = path.read_bytes()
    payload = json.loads(data.decode("utf-8"))
    if payload.get("schema_version") != 1:
        raise ValueError("unsupported machine-axis calibration schema")
    required_text = (
        "calibration_id", "head_model", "head_serial_number",
        "controller_serial_number", "mounting_preset", "measurement_datum")
    for field in required_text:
        if not isinstance(payload.get(field), str) or not payload[field].strip():
            raise ValueError(f"machine-axis calibration requires {field}")
    values = {
        "scanner_tilt_degrees": float(payload["scanner_tilt_degrees"]),
        "reference_physical_distance_mm": float(
            payload["reference_physical_distance_mm"]),
        "reference_processed_axis_coordinate_mm": float(
            payload["reference_processed_axis_coordinate_mm"]),
    }
    if not all(math.isfinite(value) for value in values.values()):
        raise ValueError("machine-axis calibration values must be finite")
    if values["reference_physical_distance_mm"] <= 0:
        raise ValueError("reference physical distance must be positive")
    evidence = payload.get("evidence", {})
    if not isinstance(evidence, dict):
        raise ValueError("machine-axis calibration evidence must be an object")
    return MachineAxisCalibration(
        calibration_id=payload["calibration_id"],
        head_model=payload["head_model"],
        head_serial_number=payload["head_serial_number"],
        controller_serial_number=payload["controller_serial_number"],
        mounting_preset=payload["mounting_preset"],
        measurement_datum=payload["measurement_datum"],
        source_path=path,
        file_sha256=hashlib.sha256(data).hexdigest(),
        evidence=evidence,
        **values,
    )
