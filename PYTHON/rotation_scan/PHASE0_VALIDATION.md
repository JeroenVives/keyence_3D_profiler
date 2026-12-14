# Phase 0 Validation Guide

This guide validates the Python/DLL connection and the controller's active
factory program. Phase 0 does **not** change controller settings and therefore
does not yet force 20 Hz.

## 0. Required LJ-X SDK (important)

The existing repository is an LJ-S package:

```text
LJSwrap.py
LJS8_IF.dll  version 1.0.0.0
LJS8IF_* functions
```

It is not the communication SDK for the LJ-X8000A. A live read-only test on
2026-09-04 proved that port 24691 accepts the TCP connection but every LJ-S
command is rejected with controller response `0x8021`/`0x21`.

Download the official **Python Communication Library (Linux/Windows) for
LJ-X8000A**. Keep its matching Python wrapper, 64-bit DLL, headers, and samples
together. The installed SDK uses `LJXAwrap.py` and `LJX8_IF.dll` under:

```text
PYTHON/rotation_scan/vendor/ljx/
```

Alternatively, pass its extracted folder:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\rotation_scan.py `
    --sdk-directory "C:\path\to\extracted-ljx-python-sdk"
```

This pair has been loaded successfully; the DLL reports version `1.3.0.1`.
Do not replace only the DLL or only the wrapper with a file from another
release.

The matching communication reference manual is stored at:

```text
PYTHON/rotation_scan/docs/LJ-X8000A_Communication_Library_Reference_Manual.pdf
```

## 1. Before running

Check the physical and network setup:

- LJ-X8000A is powered and the LJ-X8400 head is connected without a controller
  error indication.
- PC Ethernet adapter is on the same subnet as `192.168.0.1` and the address is
  not already in use by another device.
- `ping 192.168.0.1` succeeds.
- Close LJ-H2X, Navigator, Observer, and any other program that could hold the
  controller's command or high-speed port.
- Confirm that the matching 64-bit LJ-X Python SDK files described in section 0
  are present.
- Windows Firewall permits the Python executable on the Ethernet network.
- The scanner/turntable area is clear. The LJ-X8400 is a Class 2M laser; do not
  view the beam with optical instruments.
- For the first capture, the turntable may remain stopped. A stationary cylinder
  makes it easier to judge whether the raw height profile is stable.

## 2. Run the read-only diagnostic first

From the repository root in PowerShell:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\rotation_scan.py
```

This opens both SDK communication paths and performs high-speed pre-start, but
it does not start measurement or send a trigger.

Expected checks:

1. `PASS command connection` for `192.168.0.1:24691`.
2. `PASS head model` with a returned value beginning with `LJ-X8400`.
3. `PASS controller errors` or a `WARN` listing real controller error codes that
   must be investigated.
4. `PASS high-speed pre-start`, normally with 3200 X points and a positive
   profiles-per-trigger value.
5. `PASS luminance availability` when the active program reports luminance.
   Actual contrast still needs to be checked from a captured line.
6. Final line: `Phase 0 diagnostic completed without failed checks`.

A successful ping alone is not sufficient. Items 1-4 show that the DLL,
command port, high-speed port, attached head, and active program can communicate.

Results are written to:

```text
PYTHON/rotation_scan/diagnostics/phase0_YYYYMMDD_HHMMSS/
    diagnostic_report.json
```

## 3. Review pre-start metadata before capturing

Open `diagnostic_report.json` and check `profile_metadata`:

- `x_points` should normally be 3200 for the full LJ-X8400 profile. A smaller
  number may be valid when the controller program uses a reduced X range or
  binning, but it must be understood before continuing.
- `profiles_per_trigger`, `x_pitch_001_um`, and `z_unit_001_um` must be
  positive.
- `callback_profile_count` is a host-side SimpleArray callback setting, not a
  controller Y dimension. It defaults to one for the Phase 0 test.
- Record `luminance_output`. If false, do not expect the printed cylinder image
  to be present as intensity data.
- Record the active program number, controller error codes, and temperatures.
  Temperatures should be plausible and stable; this script does not define
  model-specific warning thresholds.

Stop here and share the report if pre-start fails, dimensions are zero, the head
model is different, or controller errors are present.

## 4. Run one explicit bounded capture

Only after the read-only run passes:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\rotation_scan.py --capture `
    --temporary-external-trigger
```

Defaults:

- profile callback timeout: 15 s;
- profiles per callback: 1;
- at most five triggers, 250 ms apart; the run stops as soon as valid height
  arrives. This accommodates the active three-profile time-axis median filter
  and the manual's note that a following trigger may be needed to flush the
  preceding profile's network packets;
- expected frequency comparison: 20 Hz (informational only).

Factory program 0 uses continuous-trigger mode, which rejects the software
trigger with `0x8080`. The option above temporarily changes only the RUNNING
trigger-mode setting to external trigger, verifies it, captures, then restores
and verifies the original four bytes. It never writes the controller SAVE area.
It does not configure or validate 20 Hz.

## 5. Validate the captured data

Expected capture checks:

1. `PASS capture line count`: profiles were received within the number of issued
   triggers (at most five by default).
2. `PASS trigger count continuity`.
3. `PASS valid height data`: greater than zero valid height points. A useful
   cylinder scan should have a substantial valid region after filter warm-up,
   not merely a handful of points. Initial judgment-standby profiles may be all
   zero when a time-axis filter is active.
4. `decoded_z_range_mm` is plausible for the physical cylinder and scanner
   distance.
5. `PASS luminance data` with a non-constant range.
6. `raw_capture.npz` contains `height`, `trigger_counts`, `encoder_counts`,
   `timer_counts_0_1_ms`, `z_phase_flags`, and luminance when supplied.

The output directory now contains:

```text
diagnostic_report.json
raw_capture.npz
```

No frequency is estimated from this bounded manual-trigger test. It cannot
prove an exact 20 Hz sampling cycle.

### Current validation result (2026-09-04): PASS

The first two profiles were judgment-standby zeroes because active program 0
uses time-axis median code 1, which requires three profiles. The diagnostic now
continues temporal-filter warm-up for at most five triggers. Trigger 4 produced
valid data and the run completed without failed checks.

- Four profiles received with trigger counts 0..3 and no discontinuities.
- Profiles 2 and 3 each contain 2708/3200 valid height points.
- Valid decoded Z range: -10.856 to +58.024 mm.
- Luminance range: 0..725; 84.62% non-zero.
- The valid masks of profiles 2 and 3 are identical.
- Static height repeatability between profiles 2 and 3: 0.0047 mm mean absolute
  difference, 0.016 mm at the 95th percentile, 0.056 mm maximum.
- Original continuous-trigger setting restored and verified; SAVE area was not
  written; cleanup completed without warnings.

Phase 0 is accepted. Phase 1 may begin with controller-timed continuous trigger
at the documented 20 Hz setting.

## 6. What to send back after testing

Please provide:

- the console output from the read-only run;
- `diagnostic_report.json` from the read-only run;
- if that succeeds, the console output and `diagnostic_report.json` from the
  capture run;
- whether the laser activated and approximately how long the capture took;
- whether the cylinder/turntable was stationary or rotating; and
- any front-panel controller error code or message.

The serial number may be redacted if desired. The large `raw_capture.npz` is not
needed initially unless its statistics indicate a data problem.

## 7. Common failures

### `LJX8IF_EthernetOpen` / `0x1000`

Check the command port, PC subnet, firewall, duplicate IP address, and whether
another application is connected to the controller.

### Missing `LJXAwrap.py` / wrong LJ-S SDK

Download the LJ-X8000A Python Communication Library and place the matching SDK
files as described in section 0. The current `LJSwrap.py`/`LJS8_IF.dll` cannot
be used with this controller. Do not continue interpreting `0x8021` as a
measurement-program error when it was produced by the LJ-S library.

### High-speed initialization failure / `0x1009`

Check port 24692, firewall permissions, and other software using the high-speed
channel. A successful command connection does not prove the second port works.

### Pre-start failure

The factory active program may not be in a compatible 3D/height-image mode.
Record the exact return code. Do not try random setting addresses.

### Capture callback timeout

The active program may require more than 15 seconds to complete its configured
height image, may expect another trigger source, or may be in an incompatible
mode. Do not repeatedly trigger until the program settings are understood.

### Luminance is unavailable or lacks useful contrast

Do not treat the printed image as a reliable overlap feature unless captured
luminance data clearly contains it. Otherwise use height geometry or a
removable raised feature for overlap development.
