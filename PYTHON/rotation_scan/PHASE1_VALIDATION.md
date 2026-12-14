# Phase 1 validation - controller-timed acquisition and raw saving

Date: 2026-09-04

## Scope

Phase 1 provides a bounded continuous-trigger acquisition at an exact documented
LJ-X sampling frequency. It validates inputs before enabling the stream, changes
only RUNNING settings, verifies each readback, restores original settings, copies
callback data into a worker-owned buffer, records all headers, and saves a
lossless NPZ/JSON session.

The authoritative acquisition window and any profiles delivered while the
controller stops the stream are both retained. Stop-flush profiles are outside
the requested window and are identified in `metadata.json`; they are not
silently discarded.

## Controller settings used

The following addresses and values were checked against the LJ-X8000A
communication-library reference manual:

| Setting | Type | Category | Item | Phase 1 value |
|---|---:|---:|---:|---|
| Batch measurement | active program (`0x10` for program 0) | `0x00` | `0x03` | `00 00 00 00` (OFF) |
| Sampling cycle | active program | `0x00` | `0x02` | `01 00 00 00` (20 Hz test) |
| Trigger mode | active program | `0x00` | `0x01` | `00 00 00 00` (continuous) |
| Luminance output | common settings (`0x02`) | `0x00` | `0x0B` | `01 00 00 00` (enabled) |

Only setting depth `RUNNING` (`0x01`) is used. The SAVE area is never written.
Every changed setting is restored in reverse order and read back before the
command channel is closed.

High-speed pre-start uses `bySendPosition=2`, so the requested window starts
with profiles acquired after pre-start. The controller timer in each header is
interpreted in documented 0.1 ms units.

## Run from PowerShell

Validate inputs without connecting or changing settings:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\phase1_capture.py `
    --frequency 20 --duration 5
```

Run a five-second acquisition:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\phase1_capture.py `
    --capture --frequency 20 --duration 5
```

Open the operator application:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\rotation_scan_app.py
```

Render the newest saved raw session:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\plot_scan_session.py
```

## Automated and hardware results

### Offline

- 12 unit tests pass.
- Unsupported controller frequencies are rejected before connection.
- Port conflicts, unsafe memory requests, invalid durations, and invalid
  callback sizes are rejected before acquisition.
- Unsigned trigger/timer rollover is handled.
- NPZ/JSON save and reload preserves the raw-content SHA-256 exactly.

### Five-second 20 Hz acquisition

- Requested acquisition window: 100 profiles.
- Window received: 100/100.
- Controller stop-flush tail: one additional profile, retained in `raw_scan.npz`.
- Trigger-counter gaps/duplicates: 0/0.
- Controller timer interval: exactly 50.000 ms for every interval.
- Calculated frequency: 20.000000 Hz.
- Valid height: 84.55%; leading all-invalid profiles: 0.
- Original 1000 Hz RUNNING setting restored and independently verified.
- Raw save/reload hash verified.

### Repeated acquisition without reconnecting

Two 2-second acquisitions were run through one Python process and one command
connection. Both requested windows contained 40/40 profiles, were gap-free,
measured exactly 20 Hz, had about 84.6% valid height, and reloaded losslessly.

### Cancellation and recovery

A 10-second/200-profile request was cancelled after 1.5 seconds. The partial
session saved 31 contiguous profiles with stop reason `cancelled` and
`complete=false`. Settings were restored. The immediately following one-second
run completed with 20/20 profiles at exactly 20 Hz without restarting or
power-cycling the controller.

## Operator validation: PASS

The operator confirmed on 2026-09-04 that:

- the Tkinter window displays correctly on the intended workstation;
- **Connect / Test** succeeds;
- the turntable operates at steady speed;
- both 5-second and 120-second acquisitions complete successfully; and
- the saved-session previews look correct on inspection.

Together with the automated cancellation/recovery test above, all Phase 1
acceptance checks are satisfied.

Point-cloud generation and cleanup are intentionally disabled in this Phase 1
UI. They are Phase 2 operations and must work from the saved authoritative raw
session rather than changing acquisition data in place.
