# LJ-X8000A / LJ-X8400 Rotation Scan Plan

## 1. Goal

Create a new Python application for an LJ-X8000A controller and LJ-X8400 line
scanner that:

1. connects over Ethernet and validates the controller/head configuration;
2. acquires profiles at a requested, supported line frequency for no longer
   than a configured acquisition window;
3. keeps all raw scan data and metadata;
4. lets the operator preview, clean, delete, and save results using the same
   general workflow as `../multi_scan_volume.py`;
5. detects the return of an earlier view with a fast, conservative overlap
   detector;
6. trims the data to one revolution; and
7. produces both an unwrapped (flat) point cloud and a point cloud transformed
   around the calibrated turntable axis.

The main entry point is expected to be `rotation_scan.py`. Supporting modules
are preferable to adding another very large single file, but the application
will still run as one script from the user's point of view.

## 2. Important conclusions from the current code and hardware

### 2.0 Confirmed setup (updated 2026-09-04)

- Controller: LJ-X8000A, currently in its factory/out-of-box state.
- Head: LJ-X8400 (not the `B` luminance-output variant).
- Controller IP: `192.168.0.1`; ICMP ping from the PC succeeds.
- Command/high-speed ports: not yet independently confirmed; begin with the
  sample defaults `24691` and `24692` and verify them with an SDK connection.
- Motion: one revolution takes a little more than two minutes. Use about 125 s
  (about 0.48 RPM) only as an initial planning estimate; measure the actual
  period over several revolutions before setting production thresholds.
- Geometry: the laser line is vertical and approximately parallel to the
  turntable axis, and the scanner is aimed approximately through the turntable
  centre.
- Current mounting orientation (2026-09-08): scanner `+X` points upward along
  the turntable axis. The 2026-09-04 captures used the head rotated 180 degrees
  and must retain the earlier `axis_height_sign = -1` during replay.
- Rotation direction: clockwise when viewed from above. The earlier
  counter-clockwise report was corrected during Phase 4 when it produced
  mirrored label text.
- Current target: a fixed cylinder whose printed image is unique at every
  angle. It is useful overlap/reconstruction test data, but its diameter and
  height will not be required as calibration inputs.
- Future targets include non-cylindrical products; reconstruction must not
  assume a circular product cross-section.
- Initial requested line rate: 20 Hz.
- Initial setup choice: Python-first; do not depend on LJ-H2X for the first
  connection/configuration attempt.

A successful ping proves IP reachability but not that the command and
high-speed SDK channels, ports, controller mode, or acquisition program are
ready. Phase 0 must test those separately.

### 2.1 SDK compatibility finding and reusable code

`../multi_scan_volume.py` already provides:

- a useful example of the general DLL/Ethernet/high-speed lifecycle;
- copying callback-owned height/luminance memory into NumPy arrays;
- conversion of KEYENCE raw height values and pitch metadata to millimetres;
- Open3D point cloud creation and luminance colouring;
- background worker/UI event handling;
- workspace items, preview, interactive cleanup, save, and delete operations.

The acquisition class and vendor wrapper cannot be reused for the new hardware.
This repository is `LJ-S_PyLib_1_0_0_0-01` and contains `LJSwrap.py`,
`LJS8_IF.dll`, and `LJS8IF_*` functions for the LJ-S family. The LJ-X8000A uses
the `LJX8_IF.dll` / `LJX8IF_*` API. A live read-only test on 2026-09-04 connected
to `192.168.0.1:24691`, after which every LJ-S query and pre-start command was
rejected with controller response `0x8021`. This is an SDK-family mismatch, not
evidence that the controller Ethernet connection failed.

Obtain the official LJ-X8000A Python Communication Library and keep its matching
wrapper, 64-bit DLL, headers, and samples together under
`rotation_scan/vendor/ljx/` (or provide its directory at runtime). A standalone
`LJX8_IF.dll` v1.4.0.1 was found in the downloaded Circular Image Viewer, but it
must not be combined with the LJ-S Python wrapper or guessed ctypes structures.

The rotation scanner therefore needs a new LJ-X acquisition layer plus one
controlled session, ordered chunks, profile-number checks, cancellation, and
raw-data persistence. The geometry/UI/cleanup concepts remain reusable.

### 2.2 The controller must own the line timing

The requested line frequency must be produced by the LJ-X8000A sampling/trigger
configuration, not by a Python `sleep()` loop. Host-side scheduling is not
deterministic enough for accurate high-rate sampling. Python should configure
or verify the requested sampling cycle, start one batch/stream, receive the
profiles, and enforce a wall-clock safety timeout.

KEYENCE specifies up to 16 kHz for an LJ-X8000-series head, but that maximum is
conditional on settings such as binning and measurement range. The allowed
cycles may also be discrete controller settings rather than every arbitrary Hz
value. Therefore the application must not initially hard-code `0..16000 Hz` as
universally valid. It should read/verify the active program and map a requested
frequency to a documented supported cycle, showing both requested and actual
values.

### 2.3 A height image is not the final rotational 3D cloud

The existing code uses KEYENCE `dwPitchY` as a linear Y distance. On a
turntable, successive profiles represent angles, not linear travel. Raw
rotation data must retain line index/time separately. Once one rotation is
found, constant speed lets us assign angles over `[0, 2*pi)`.

The 3D transformation also requires the turntable rotation axis expressed in
scanner coordinates. A closed product alone does not determine that axis.
The confirmed vertical/parallel mounting simplifies the initial calibration:
the axis direction can first be constrained to the scanner's vertical axis,
leaving radial axis position and small mounting tilt/offset to calibrate. Table
motion is confirmed clockwise viewed from above. Product dimensions are
not used to resolve the remaining machine transform; the radial position must
come from a reusable turntable/mounting reference. Surface data may refine
alignment and quantify seam quality after that radial degree of freedom is
anchored.

### 2.4 Overlap can be high confidence, but not universally certain

A software-only overlap detector cannot guarantee a unique revolution for a
perfect cylinder, repeated patterns, or a featureless/symmetric product. For a
physical guarantee, add a once-per-revolution sensor, encoder, or visible
fiducial. Without one, the application should report confidence and refuse an
automatic trim when the match is ambiguous.

The cylinder's unique printed image is useful to overlap detection only if it is
present in the data returned by the scanner. KEYENCE distinguishes `B` head
variants as luminance-output types; the confirmed head is LJ-X8400, not
LJ-X8400B. Phase 0 must inspect `byLuminanceOutput` and actual callback data.
If luminance is absent, printed colour alone is not a dependable overlap signal:
the laser profiler primarily returns height. Printing may alter reflectivity or
validity, but relying on that would be fragile. For the first overlap test in
that case, add a small removable height feature/fiducial or defer overlap until
an observable asymmetric product is available.

## 3. Recommended project structure

```text
PYTHON/rotation_scan/
    PLAN.md
    rotation_scan.py       # Tkinter entry point and workflow
    config.py              # validated dataclasses and persisted settings
    ljx_device.py          # DLL lifecycle, connection, settings, acquisition
    scan_data.py           # raw scan/chunk data models and NPZ/JSON storage
    overlap.py             # signatures, candidate search, verification
    reconstruction.py      # flat and rotation-axis point clouds
    pointcloud_tools.py    # preview/cleanup/save code reused from current app
    tests/
        test_config.py
        test_overlap.py
        test_reconstruction.py
        test_scan_storage.py
```

If a one-file prototype is preferred, use the same boundaries as sections or
classes inside `rotation_scan.py` so they can be split later.

## 4. Data model and saved session format

Keep acquisition data independent from rendered/downsampled Open3D data.

Suggested models:

- `ConnectionConfig`: device ID, controller IP, command port, high-speed port.
- `AcquisitionConfig`: requested frequency/cycle, maximum duration, active
  program, ROI, luminance/filter flags, chunk/height-image line count, safety
  timeout, maximum memory.
- `ProfileChunk`: copied header records, `uint16` height array, optional `uint8`
  luminance array, first/last host monotonic times, notification flags.
- `RotationScanSession`: controller/head identity, configuration snapshot,
  profile chunks, total profile count, missing/duplicate profile numbers,
  processing timeout flags, stop reason, overlap result, calibration reference.
- `OverlapResult`: reference/candidate ranges, period in profiles and seconds,
  coarse and detailed scores, ambiguity margin, confidence, accepted/rejected.
- `AxisCalibration`: a point on the axis, unit direction, rotation sign, and
  optional scanner-to-workpiece transform.

Each completed run should be saveable as:

```text
session_name/
    raw_scan.npz          # lossless height, luminance, profile numbers/masks
    metadata.json         # settings, model/serial, timing, errors, units
    overlap.json          # scores, thresholds, selected revolution
    flat_cloud.ply
    rotational_cloud.ply
```

Raw data should be saved before destructive cleanup. PLY/PCD is an export, not
the authoritative measurement record.

## 5. Step-by-step implementation phases

## Phase 0 - Confirm controller mode and acquisition semantics

Before building the GUI, make a small diagnostic command in the new script.
Because the controller is still in its factory state, do not assume its active
program is suitable for rotational height-image acquisition. The first attempt
will be Python-only and fail closed: read identity/status/current settings first,
then write only setting targets whose addresses and encodings have been verified
against the LJ-X8000A reference manual. No guessed setting address may be sent
to the controller.

Tasks:

1. Add the official LJ-X8000A Python SDK and verify that `LJXAwrap.py`, its
   matching 64-bit `LJX8_IF.dll`, and the supplied headers/samples are from the
   same package version. Reject the existing LJ-S SDK explicitly.
2. Initialize the LJ-X DLL and connect to `192.168.0.1`, beginning with the sample
   ports 24691 and 24692 (all remain configurable).
3. Read and display head model, serial number, active program, attention
   status, and controller error codes.
4. Pre-start high-speed communication and report the controller-provided
   `LJX8IF_PROFILE_INFO` fields (`byProfileCount`, `byLuminanceOutput`,
   `wProfileDataCount`, `lXStart`, and `lXPitch`) plus the SimpleArray Z unit.
5. Capture all callback headers instead of only `p_header.contents`.
6. Try `PreStartHighSpeedDataCommunication` against the factory active program
   without changing it. If the controller returns valid dimensions, make a very
   short diagnostic capture and record its actual behavior. If it rejects the
   operation, stop and report the controller error without attempting guessed
   configuration writes.
7. Confirm the official setting identifiers/data encodings for sampling cycle,
   trigger mode, 3D/height-image mode, Y-line count, luminance, binning, and
   measurement range before calling `LJX8IF_SetSetting` for them.
8. Using the verified manual setting table, create a Python configuration
   routine for 3D/height-image acquisition with internal periodic sampling,
   20 Hz, a short Y-line count, an ROI covering the cylinder, and conservative
   exposure/binning settings. Read each setting back and confirm it before
   triggering measurement.
9. Run short captures at the 20 Hz controller setting and at one other safe
   controller sampling-cycle setting and determine:
   - whether a callback contains a full height image or a smaller chunk;
   - whether multiple callbacks/images arrive in one high-speed session;
   - how a partial image behaves when communication is stopped;
   - whether profile numbers are continuous across callbacks; and
   - the largest safe Y-line count and capture duration.
Decision gate:

- Preferred: one controller-timed height image containing
  `ceil(actual_frequency * acquisition_duration)` profiles.
- If the controller/image-size limit is too small: use repeated short images
  in one persistent connection and explicitly detect inter-image gaps.
- If the supplied simple-array API cannot expose data soon enough for live
  overlap detection: acquire the bounded batch first and detect overlap
  immediately afterward. Do not claim live early stopping until a supported
  stream/chunk path has been demonstrated.

Acceptance criteria:

- The connected head is reported as the intended LJ-X8400 variant.
- Python can read controller/head identity and active program without changing
  device state.
- Every setting written by Python is read back and matches the requested value;
  the original value is logged so it can be restored.
- A short 20 Hz capture produces a stable cylinder profile.
- A known static target produces valid data with no unexplained profile-number
  gaps.
- All shutdown paths release both Ethernet channels, including timeout and
  user cancel.

## Phase 1 - Reliable timed acquisition and raw saving (first deliverable)

This is the first functional milestone requested by the user.

Implementation status (2026-09-04): the CLI acquisition core, validated config
models, device state machine, worker-consumed callback stream, transactional
RUNNING settings, controller-timer analysis, lossless NPZ/JSON sessions,
preview plot, cancellation, repeat mode, and Tkinter operator UI are implemented.
Hardware tests pass at exactly 20 Hz with no gaps or duplicates, including two
runs in one connection and cancellation followed by a successful new run. The
original 1000 Hz setting was restored and independently verified. The operator
also confirmed the GUI, connection test, 5-second capture, 120-second rotating
capture, and saved previews. See `PHASE1_VALIDATION.md`. Phase 1 is accepted.

Tasks:

1. Implement an `LJXDevice` context manager/state machine:
   `DISCONNECTED -> CONNECTED -> PREPARED -> ACQUIRING -> STOPPING -> CLOSED`.
2. Validate IP/ports, requested frequency, maximum duration, expected profile
   count, and estimated RAM before enabling Start.
3. Configure the controller from Python after the Phase 0 setting table is
   confirmed. Start with an explicit 20 Hz test preset. Before every write,
   read/log the original value; after every write, read it back; provide a
   restore operation. Retain a read-only diagnostic mode for troubleshooting.
4. Keep the high-speed session open for the entire run.
5. Use a minimal callback: copy data and headers, enqueue the chunk, and return.
   Never run Open3D, overlap detection, logging, or Tkinter code in the DLL
   callback thread.
6. Have a worker consume chunks, preserve order, validate profile numbers, and
   update progress and data-quality counters.
7. Use `time.monotonic()` for host deadlines. Treat maximum duration as:
   - the acquisition-window input used to derive the controller profile count;
   - plus a separate communication watchdog with a small documented margin.
8. Support user cancellation. Document whether partial data is recoverable for
   the proven controller mode; never present a partial height image as complete.
9. Copy raw arrays into a `RotationScanSession`, then save NPZ/JSON on request
   (and optionally auto-save to a temporary recovery session).
10. Log requested versus actual/verified frequency, expected versus received
    profiles, elapsed time, invalid-point percentage, dropped/duplicate profile
    numbers, notification codes, and controller processing timeouts.

UI for this milestone:

- Connection: IP, command port, high-speed port, Connect/Test button, model and
  status display.
- Acquisition: active program, requested sampling frequency/cycle, actual
  accepted value, maximum duration, expected lines/RAM, Apply/verify settings,
  Start, Cancel, progress.
- Results: one raw scan item with Preview, Save raw, Save point cloud, Cleanup,
  and Delete.
- Log/status area using the existing worker-to-Tk event-queue pattern.

Acceptance criteria:

- Repeated runs do not require restarting Python or power-cycling the
  controller.
- Requested invalid or unsupported frequency values fail before acquisition.
- A timed capture has the expected line count and records why it stopped.
- Raw data can be reloaded and produces the same point count and coordinates.
- Timeout/cancel leaves the app responsive and the next connection usable.

## Phase 2 - Flat/unwrapped point cloud and existing cleanup workflow

Implementation status (2026-09-04): full-resolution conversion, explicit mixed
coordinate units, correct 10-bit LJ-X luminance mapping, chunked binary PLY/PCD
export, Open3D reload verification, display-only preview downsampling, derived
cleanup operations/history, import, live cleanup preview, and hierarchical
scanner-UI integration are implemented. Pre-scan names and persistent editable
session/cloud display names are also supported. Open3D work is isolated from Tk in
child processes after diagnosing a Windows wrong-thread Tcl crash. The 5-,
120-, and 130-second real scans converted and reloaded successfully; the latest
cloud contains 7,032,545 points. A real-data derived box crop also passed while
the raw-session hash remained unchanged. See `PHASE2_VALIDATION.md`.
The operator confirmed the hierarchy, scrollbar, preview, crop, live preview,
cleanup, undo, and save workflows. Phase 2 is accepted and pushed.

Tasks:

1. Reuse the current raw-height validity rule and millimetre conversion, after
   verifying the invalid-value representation for this DLL/head mode.
2. Preserve every raw point; apply display downsampling only to preview copies.
3. Represent the flat cloud explicitly. Recommended coordinates are:
   - one axis: physical scanner X in mm;
   - one axis: profile index or normalized angle (not fake millimetres); and
   - one axis: measured scanner Z in mm.
4. Attach units/coordinate conventions to metadata and UI labels.
5. Port the existing Open3D preview, workspace-item, interactive cleanup,
   delete, and PLY/PCD save behavior into `pointcloud_tools.py`.
6. Cleanup creates a derived result; it does not overwrite raw scan data.

Acceptance criteria:

- The flat cloud visually matches the height image and has no artificial
  interpolation unless the operator explicitly enables it.
- Saving and reloading PLY/PCD preserves geometry and luminance colours.
- Cleanup history identifies its source session and applied operations.

## Phase 3 - Fast overlap detection

Implementation status (2026-09-04): **accepted**. Recorded-session replay
accepts the three stable scans at 2,458 profiles and conservatively rejects the
weak scan. The application exposes configured detection, hierarchy results,
one-revolution trimming, and visual review. The operator confirmed that the
workflow and review images look correct; see `PHASE3_VALIDATION.md`.

Workflow extension (2026-09-09): selecting a provenance-linked flat or cleaned
flat cloud now uses its retained points as an overlap inclusion mask. Every
cloud point is mapped back to an exact raw profile/X sample and validated
against the raw hash and Z value. Candidate detection still compares immutable
raw height and luminance; the accepted one-revolution NPZ remains an exact raw
slice, with the selection mask and cleanup history saved separately. Imported
and rotational clouds are rejected because their raw sample mapping is not
trustworthy. Operator GUI validation of this extension is pending.

Review correction (2026-09-09): the main distance diagnostic now plots binned
median absolute height difference in millimetres, where a sharp minimum is the
intuitive repeated-distance signal. Full-resolution median and P95 errors and
the typical/candidate distance-error contrast are shown alongside luminance.
The old temporal height-gradient correlation remains stored for diagnostics
but is no longer presented as if it were direct distance agreement. Numerical
thresholds remain unchanged. A later recorded-data replay refined the adjacent-
window rule so a window can pass through either its gradient threshold or all
strict direct raw checks; the global uniqueness checks remain mandatory.

Use a two-stage detector so normal processing is cheap and final acceptance is
strict.

Preprocessing per profile:

1. Apply a configurable X ROI that contains the product and excludes fixed
   turntable/background returns.
2. Keep a validity mask; do not turn missing measurements into real zero
   heights.
3. Remove a robust per-profile offset if small global range drift should not
   dominate matching.
4. Downsample the height/gradient shape into a small signature (for example
   32-128 bins). Add luminance features when the exact head/configuration
   supplies luminance.
5. Store signatures alongside raw data for diagnostics.

Candidate search:

1. Do not search before a configured minimum rotation time/profile lag. An RPM
   estimate or credible RPM range is strongly recommended.
2. Use an initial multi-profile reference window, or automatically choose an
   early high-information window instead of a flat/invalid start view.
3. Compare the rolling signature window with the reference using normalized
   correlation or normalized robust error. Search a small X shift and small
   line-rate/phase offset.
4. Keep several best period candidates and an ambiguity margin instead of
   accepting the first threshold crossing.

Detailed verification of a candidate:

1. Recompare a wider window at greater X resolution.
2. Require agreement of three independent signals where available:
   - valid-mask intersection/union;
   - robust height/gradient error or normalized correlation; and
   - luminance correlation.
3. Require the same candidate lag over multiple adjacent subwindows and several
   consecutive updates (hysteresis). Each adjacent window must independently
   pass either the temporal luminance-gradient threshold or all direct raw
   checks (luminance correlation, valid-mask IoU, median height error, and a
   minimum common-point count). This avoids false rejection on a locally
   low-texture surface without weakening global period uniqueness.
4. Require a clear local optimum and separation from the second-best lag.
5. Reject candidates outside the RPM/time bounds or with too few valid points.
6. Save the full score curve and rejection reasons.

Output behavior:

- On a confident match, interpolate the seam position to profile precision,
  retain exactly one revolution between matching window locations, and mark a
  small optional seam-blending region.
- On maximum time without a confident match, stop safely and retain the raw
  scan, but do not silently create a one-revolution result.
- On ambiguous/repeating geometry, ask for manual seam selection or require a
  fiducial/once-per-revolution input.

Acceptance tests:

- Synthetic periodic profiles with noise, missing pixels, small X shift, and
  small speed variation recover the known period.
- Non-periodic and incomplete-turn data are rejected.
- Repeated/symmetric patterns are marked ambiguous instead of returning a
  falsely certain revolution.
- Recorded real scans are replayable offline while thresholds are tuned.

## Phase 4 - Rotational reconstruction and operator workflow

Implementation status (2026-09-08): **standalone implementation, automated
tests, recorded-data replay, and Tk application integration passed offline;
integrated GUI/operator validation pending**. See `PHASE4_VALIDATION.md`.

Phase 4 preserves the requested zero-shift baseline and can also consume the
scalar axis-depth compensation developed in Phase 4bis:

- scanner X is the vertical turntable-axis direction; its sign is recorded per
  mounting (`+X` upward for the current setup, `-X` for old upside-down scans);
- the laser plane passes through the turntable axis, so lateral shift is zero;
- straight scans have zero in-plane scanner tilt, while a separately known
  mounting tilt may be supplied and corrected explicitly before rotation;
- the operator chooses zero shift, supplies an estimated processed-axis
  coordinate, or derives that coordinate from a known-cylinder reference; and
- table motion is clockwise when viewed from above.

These are explicit provisional assumptions, not values inferred from closure.
The target product diameter, height, or circularity is never requested. A known
cylinder can calibrate machine axis depth only; its dimensions do not constrain
the target geometry.

### 4.1 Coordinate transform

The accepted capture provides metric scanner X/Z coordinates and exactly one
rotation of `N` profiles. The exported object frame uses conventional Z-up
coordinates so the turntable axis is vertical in the point-cloud viewer:

- scanner `+X` becomes upward object Z for the current mounting; replaying the
  older upside-down mounting uses scanner `-X`;
- before rotation, signed outward radius `r0` and signed height `h0` are formed
  from scanner Z/X. For supplied tilt `alpha`, use
  `r = cos(alpha)*r0 - sin(alpha)*h0` and
  `h = sin(alpha)*r0 + cos(alpha)*h0`;
- provisional scanner-frame axis direction is recorded from the mounting sign
  and tilt (`(+1, 0, 0)` for the current upright, zero-tilt setup);
- provisional axis point is `(0, 0, 0)`;
- profile `i` gets clockwise table-angle magnitude `theta_i = 2*pi*i/N`; and
- with the profile-zero radius along object +Y, the stationary-object point is:

  `p_object = (-r*sin(theta_i), r*cos(theta_i), h)`

This is the inverse table rotation expressed in the Z-up object frame. Samples
that cross or approach the assumed axis are reported and remain present in the
derived point cloud for explicit operator trimming. The provisional volume
excludes them because they cannot define a positive radial slice. The code
never silently applies an absolute value or automatic radius offset.

### 4.2 Reconstruction and provisional volume

1. Load only an accepted Phase 3 `one_revolution.npz` plus its provenance.
2. Preserve the exact raw validity mask and convert height values with the
   recorded X pitch/Z unit; never modify the Phase 1 or Phase 3 arrays.
3. Apply the recorded orientation and optional measured tilt correction, then
   either the zero-shift baseline or `q = axis_coordinate - scanner_depth`, to
   every valid sample and retain luminance colours.
   Report cross-axis samples separately and leave their removal to an explicit
   derived cleanup operation.
4. Generate a display-only downsampled 3D preview first, in a separate process.
5. Write the full-resolution rotational cloud in chunks with configuration,
   source hashes, rotation-direction convention, orientation/tilt correction,
   and explicit zero-shift assumptions.
6. Build horizontal radial slices for surfaces that are single-valued from the
   assumed axis. Calculate an assumption-based provisional volume with
   `A(h) = 1/2 * integral(r(theta, h)^2 dtheta)` and integrate slice area over
   corrected height. Report coverage and any interpolation separately.
7. Do not fill deep concavities, undercuts, transparent areas, or occluded
   surfaces. Flag them as missing/unsupported geometry.

### 4.3 Outputs and diagnostics

- `rotational_cloud_zero_shift` or `rotational_cloud_axis_compensated`:
  transformed measured points plus a cleanup-compatible sidecar;
- optional derived radial surface/mesh;
- provisional volume clearly labelled either `assumed_zero_shift` or
  `axis_anchored_provisional`;
- isolated interactive preview and several horizontal cross-sections;
- start/end seam residual, radial coverage, missing-data map, samples at or
  across the assumed axis, and mesh/interpolation statistics; and
- metadata containing source hashes, `N`, rotation-direction convention, coordinate frame,
  every ideal-mounting assumption, point count, and deterministic result hash.

The application records a straight, +14-degree, or legacy upside-down mounting;
records clockwise or counter-clockwise turntable motion explicitly as viewed
from above and uses it to select the angular-transform sign; records a physical
sensor-housing-to-centre measurement and uses it only through a matching,
traceable mounting calibration to resolve the LJ-X processed axis coordinate;
offers automatic or manual product height ROI; and
provides hierarchy entries, review, full-cloud preview, details,
rename, export, cleanup, undo, and deletion through isolated worker processes.

### 4.4 Phase 4 acceptance criteria

- The implementation/UI requests no product diameter, height, or shape class.
- A known dimension supplied for validation is comparison-only and changes no
  reconstructed point, volume value, or calibration parameter.
- Synthetic cylinders, ellipses, and asymmetric star-shaped objects reconstruct
  correctly when their simulated scanner/axis mounting has zero radial shift.
- Readable, non-mirrored asymmetric label text verifies the
  clockwise/inverse-transform sign.
- Missing raw data remains missing unless an explicitly derived interpolation
  option is selected and quantified.
- The current cylinder sessions create visually closed provisional clouds and
  assumption-based volume values without dimension input.
- Repeated runs are deterministic and source artifacts remain byte-for-byte
  unchanged.
- The application and every exported artifact clearly say that zero radial
  shift is assumed and the volume has not yet been compensated/calibrated.

## Phase 4bis - Radial-shift impact, calibration, and compensation

Phase 4bis begins only after the zero-shift pipeline is accepted. It tests the
exact limitation deferred by Phase 4 and turns the provisional result into a
calibrated one where a machine reference is available.

Corrected initial experiment status (2026-09-08): direct forward-model analysis
showed that an initial partial-arc attempt used the depth offset with the wrong
sign. With `s = -scanner_z`, physical radius is
`axis_coordinate - s`. The centred straight 76 mm diameter cylinder estimates
`axis_coordinate = 87.514 mm`. The deliberately off-centre scan then follows a
physical eccentric circle over the full revolution and estimates `31.720 mm`
product eccentricity, leaving `6.280 mm` between the turntable axis and the
nominal wall. The measured/recentred cloud contains no synthesized points.
Robust measured polar volume is 993.958 mL; the known 38 mm radius and measured
221.55 mm height imply 1005.053 mL. See `PHASE4BIS_VALIDATION.md`.

The reusable part is now integrated: a known-cylinder reference can estimate
the machine axis coordinate and the same coordinate can reconstruct an arbitrary
star-shaped target without target dimensions. The cylinder centre/eccentricity
fit remains a separate product-specific validation result and is not offered as
a generic correction for non-circular products. Existing cylinder-validation
artifacts remain visible and reviewable in the application hierarchy.

Current provisional physical-distance references (2026-09-09): the accepted
straight 76 mm-cylinder scan `scan_20260909_113133` pairs a 432.0 mm measurement
from the turntable centre to the operator-selected scanner-housing point with
processed axis coordinate 47.590550 mm. The angled cylinder scan
`scan_20260909_161359` has a corrected diameter of 73.94 mm at its centre. A
robust central 10% height band pairs the same 432.0 mm datum with 60.113234 mm
processed axis depth after the +14 degree correction. Later compatible scans use
`axis_current = axis_reference + distance_current - 432.0` with the calibration
for their exact mounting. The application records and hashes the selected
calibration and rejects mounting or hardware-identity mismatch.
The older 87.513561 mm 2026-09-08 coordinate remains historical experiment
evidence only; its depth frame differs by about 39.34 mm and it must not be
paired with the 432.0 mm measurement. New acquisitions snapshot documented
controller settings that can alter the processed coordinate frame.

### 4bis.1 Sensitivity experiments

1. Reconstruct identical synthetic cylinders, ellipses, and asymmetric products
   at several known radial shifts while keeping all other inputs fixed.
2. Process those inputs first with the Phase 4 zero-shift assumption and report
   point-position, cross-section, surface-area, and volume errors against
   synthetic ground truth.
3. Replay each real accepted revolution over a configurable radial-shift sweep,
   initially including `0`, `+/-5`, `+/-10`, and `+/-20 mm` where the signed
   radii remain geometrically valid.
4. Show synchronized point clouds/cross-sections and a volume-versus-shift plot
   so the impact is visible rather than hidden in one number.
5. Confirm explicitly that seam closure can remain good at multiple shifts and
   is therefore not sufficient to select the correct compensation.

### 4bis.2 Reusable calibration and compensation

1. Add `radial_shift_mm` as a machine-calibration parameter, never a product
   diameter parameter.
2. Anchor it from one reusable mounting/turntable reference: a mechanical
   scanner-to-spindle measurement, a centre plane/blade, a spindle/fixture
   feature with known relation to the axis, an observable turntable reference,
   or a verified KEYENCE circular-image parameter.
3. Add a live/display-only radial-shift slider for comparison, but require an
   explicit calibration source before marking volume as trusted.
4. After radial compensation works, test smaller lateral-axis and tilt errors.
   Data-driven seam/smoothness refinement may adjust those parameters but must
   not silently optimize the radial scale.
5. Save calibration independently with schema version, mounting ID, coordinate
   convention, source/method, uncertainty, residuals, and content hash. Every
   compensated reconstruction references that exact calibration.
6. Evaluate `LJX8IF_CircularImage` and `LJX8IF_CircularImagePointCloud` as a
   coordinate/output cross-check, not as proof that the axis was identified.

### 4bis.3 Acceptance criteria

- The zero-shift result remains reproducible as the `radial_shift_mm = 0`
  baseline.
- Synthetic offset tests recover the known axis and geometry within stated
  numerical tolerance after compensation.
- Examples quantify how each tested shift changes radius and volume, including
  cases that remain visually closed despite being dimensionally wrong.
- Compensated cylinders, ellipses, and asymmetric star-shaped products use the
  same machine calibration without any product dimensions.
- Unanchored results remain `assumed`; only independently anchored results can
  become `calibrated` and publish a trusted metric volume.
- Later non-cylindrical centred-product scans confirm that no circular-shape
  assumption entered calibration or reconstruction.
- Reprocessing with the same calibration is deterministic; raw Phase 1/3 and
  Phase 4 baseline artifacts remain unchanged.

## Phase 5 - Integrated operator workflow and hardening

1. Combine connection, acquisition, overlap status, and result workspace in one
   Tkinter application.
2. Add configuration save/load with a schema version.
3. Add explicit states and disable unsafe buttons during acquisition.
4. Add controller error descriptions, reconnect, emergency cancel, and clean
   application shutdown.
5. Add a disk/RAM estimate and hard guardrails for long/high-frequency runs.
6. Add session replay so overlap and reconstruction development never requires
   live hardware.
7. Add a concise setup guide covering controller program, NIC subnet, firewall,
   exclusive software connections, mounting, laser safety, calibration, and a
   first known-target scan.

## 6. Verification strategy

### Hardware-free tests

- configuration validation and frequency-to-cycle mapping;
- byte/ctypes callback copying with fixture buffers;
- chunk ordering, wraparound, missing and duplicate profile numbers;
- NPZ/JSON round trips and schema migration;
- overlap detection against generated periodic/non-periodic data;
- zero-shift rotation against synthetic cylinders, ellipses, and asymmetric
  shapes, followed in Phase 4bis by known-shift sensitivity and compensation;
- timeout, cancel, and state-machine transitions using a fake device.

### Hardware integration tests

1. Connect/read identity with laser acquisition disabled.
2. Capture a flat static reference at a conservative line rate.
3. Measure effective line count and acquisition time at several supported
   cycles; confirm no processing timeout or profile loss.
4. Rotate a marked asymmetric test part for more than one revolution and tune
   overlap thresholds offline.
5. Repeat at minimum/nominal/maximum intended RPM and surface reflectance.
6. Calibrate the scanner-to-turntable axis from a reusable machine/centre
   reference that does not depend on product dimensions, then reconstruct both
   the current cylinder and a non-cylindrical centred product.
7. Test symmetric and low-feature products to confirm ambiguity handling.
8. Test unplug/reconnect, controller error, cancel, timeout, and app close.

## 7. Suggested safe first configuration

Until measurements prove higher settings are reliable:

- connect to `192.168.0.1` with read-only Python diagnostics first;
- inspect the factory active program through the DLL and attempt only a short,
  bounded diagnostic acquisition before making changes;
- obtain the LJ-X8000A setting table, then have Python apply a dedicated 20 Hz
  test configuration to a selected program using only documented addresses and
  values;
- snapshot original settings and read back every changed setting so the program
  can restore or reject an incomplete configuration;
- use 3D/height-image acquisition with the controller's internal periodic
  sampling;
- begin at the requested 20 Hz if the controller exposes a supported cycle that
  maps exactly (otherwise show the nearest supported value and require explicit
  confirmation rather than silently substituting it);
- collect at least 1.25-1.5 expected revolutions but stay within controller
  height-image and PC memory limits;
- with the current little-over-two-minute rotation, use a preliminary maximum
  duration around 180-200 s, then replace it with a value derived from a measured
  worst-case revolution period;
- inspect whether the LJ-X8400 capture actually contains luminance. If not, do
  not assume that the cylinder's printed image is observable; use an asymmetric
  height feature for the first overlap test;
- save raw NPZ plus metadata on every development run;
- keep rendering/downsampling out of acquisition and overlap data.

The useful line-rate calculation is driven by desired angular resolution:

```text
profiles_per_revolution = frequency_hz * 60 / rpm
angular_step_degrees = 360 / profiles_per_revolution
```

Choose the lowest supported frequency that meets the angular-resolution target
with margin. A higher frequency increases bandwidth and RAM without improving
accuracy if neighboring laser profiles are much closer than the optical spot
size or required surface resolution.

Using 125 s as a temporary period estimate gives:

| Line rate | Approx. profiles/revolution | Approx. angular step |
| ---: | ---: | ---: |
| 10 Hz | 1,250 | 0.288 deg |
| 20 Hz | 2,500 | 0.144 deg |
| 50 Hz | 6,250 | 0.0576 deg |
| 100 Hz | 12,500 | 0.0288 deg |

The final choice also depends on cylinder/product radius, required surface
spacing, controller-supported sampling cycles, exposure, and invalid-point
rate. Phase 0 should measure rather than assume it.

At 20 Hz, a 180-200 s run contains about 3,600-4,000 profiles. Raw height data
at 3,200 points/profile is about 23-26 MB before headers, masks, metadata, and
working copies, so this is a reasonable first PC-side acquisition size. The
controller's permitted height-image line count still has to be verified.

## 8. Confirmed decisions and remaining questions

Confirmed:

- head is LJ-X8400;
- controller IP is `192.168.0.1` and responds to ping;
- controller has not yet been programmed;
- revolution period is a little over two minutes;
- laser line is vertical and approximately parallel to the rotation axis;
- scanner is aimed approximately through the turntable centre;
- table rotation is clockwise when viewed from above;
- product dimensions are not calibration inputs, and future products can be
  non-cylindrical provided their measured surface is radially visible;
- the current test object is a cylinder with a unique printed image;
- the initial requested line rate is 20 Hz; and
- the first configuration attempt should be made in Python, without LJ-H2X.

Decision about controller settings (updated):

- **Selected: Python-managed mode.** Python will first perform read-only
  connection/pre-start diagnostics. It will then use `LJX8IF_SetSetting` for a
  documented 20 Hz test program, with snapshot, read-back verification, and
  restoration. It must not guess addresses or values.
- **Fallback only:** if the manual cannot be obtained or the factory controller
  rejects programmatic setup in its current state, Phase 0 can still report
  identity/status and attempt a bounded capture using the active program, but
  it cannot promise a 20 Hz acquisition.

The matching Communication Library Reference Manual is now stored locally at
`docs/LJ-X8000A_Communication_Library_Reference_Manual.pdf`. It confirms the
LJ-X setting target table and the SimpleArray acquisition lifecycle.
KEYENCE also lists it on the official Belgium manuals page:

- https://www.keyence.eu/support/user/measure/lj-x8000a/manual/
- https://www.keyence.eu/support/user/measure/lj-x8000a/software/

Implementation readiness:

- **Implemented and validated (2026-09-04):** the installed `LJXAwrap.py` and
  `LJX8_IF.dll` v1.3.0.1 load as a pair; all offline tests pass. A no-trigger
  live run connected on ports 24691/24692, identified the LJ-X8400, found no
  controller errors, and completed SimpleArray pre-start from active program 0.
  It reported 3200 X points, one profile per trigger, 0.075 mm X pitch,
  0.008 mm Z unit, and luminance enabled.
- **Triggered acquisition validated (2026-09-04):** factory program 0 is
  continuous-trigger, 1000 Hz, batch OFF. The documented temporary RUNNING
  change to external trigger was written/read back, bounded software triggers
  produced SimpleArray callbacks with continuous trigger counts, and the
  original trigger setting was restored/read back. The SAVE area was not
  written.
- **Phase 0 accepted (2026-09-04):** the earlier invalid zeroes were temporal
  median-filter judgment standby, not an optical failure. Program 0 uses a
  three-profile time-axis median. The revised five-trigger bounded diagnostic
  received valid height on trigger 4. Profiles 2 and 3 each had 2708/3200 valid
  points, identical valid masks, and a 0.0047 mm mean absolute height difference
  on their common points (0.016 mm at the 95th percentile). The valid decoded Z
  range was -10.856 to +58.024 mm and luminance was 84.62% non-zero.
- **Vendor samples reviewed:** both official Python examples in `docs/` agree
  with the current wrapper calls, callback types, conversion formulas, setting
  layout, and shutdown sequence. See `docs/VENDOR_SAMPLE_REVIEW.md`. No code
  discrepancy in those areas explains the invalid height samples.
- **20 Hz is now documented:** program setting type `0x10 + program`, category
  `0x00`, item `0x02`, four-byte value `01 00 00 00`. Phase 1 can now implement
  timed controller-driven acquisition at this setting.
- **Not required:** exact cylinder dimensions. Phase 4 uses the explicit
  zero-radial-shift assumption. Phase 4bis later calibrates the
  scanner-to-turntable axis once as reusable machine geometry; a radial anchor
  is required only before reporting trusted compensated volume.

Remaining questions:

1. For later versions, what line-frequency min/max do you need? For Phase 0 the
   target is fixed at 20 Hz. If 20 Hz is not an exact supported controller cycle,
   may the program ask you to approve the nearest supported value?
2. Can you time several complete revolutions so we have nominal, minimum, and
   maximum periods rather than only "a little over two minutes"?
3. Does scanning start only after the table reaches steady speed, or must the
   software ignore a spin-up interval?
4. Which reusable radial-axis anchor is practical for Phase 4bis: a visible
   spindle/centre reference, a temporary centre fixture/blade, or a mechanical
   scanner-to-axis measurement? Phase 4 can proceed without it using zero shift
   and clearly labelled assumption-based volume.
5. What are the approximate future product envelope and surface materials? This
   is needed only for field-of-view, memory, and optical-validity limits, not as
   a reconstruction dimension input.
6. Is a high-confidence automatic result sufficient, with ambiguous cases
   requiring manual seam selection, or is a physical once-per-revolution
   guarantee required?
7. Should the maximum timer mean a planned capture duration, a hard emergency
   abort deadline, or both? This plan currently treats it as both a planned
   duration and a slightly longer watchdog.
8. Is automatic recovery saving desired if the user cancels or the application
    encounters a controller/communication error?

## 9. External references checked for this plan

- KEYENCE Belgium LJ-X8000A manuals page (the communication manual is listed as
  included in LJ-H2X):
  https://www.keyence.eu/support/user/measure/lj-x8000a/manual/
- KEYENCE Belgium LJ-X8000A software page (LJ-H2X):
  https://www.keyence.eu/support/user/measure/lj-x8000a/software/
- KEYENCE LJ-X8000A specifications (including conditional 16 kHz maximum and
  Ethernet profile/settings/control support):
  https://www.keyence.com/products/measure/laser-2d/lj-x8000/models/lj-x8000a/
- KEYENCE LJ-X8400 specifications (measurement ranges, 3200 profile points, and
  profile interval):
  https://www.keyence.eu/products/measure/laser-2d/lj-x8000/models/lj-x8400/

The product specification pages do not provide the complete setting-address
table. That table must come from the matching LJ-X8000A Communication Library
Reference Manual before implementing controller-setting writes. Do not use the
LJ-S8000 communication manual as a substitute.
