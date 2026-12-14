# Project handoff: LJ-X8400 rotation scanner

Updated: 2026-09-09 (Europe/Brussels)

This file is the durable context for a new Codex session or OpenAI account.
Treat the repository and validation records as the source of truth; chat history
is not required to continue.

## Account-switch checklist

1. Do not delete or move the current workspace: it contains ignored SDK files
   and saved scans that are not on GitHub.
2. Sign in to Codex with the other OpenAI account and open the same local
   `rotation_scan` folder as the workspace.
3. Start a new chat from that folder. Codex should automatically load the root
   `AGENTS.md`; still use the suggested prompt below so the handoff is explicit.
4. Run the setup verifier and tests before making changes.
5. Run `git remote -v` and `git fetch origin`. OpenAI account access and GitHub
   authentication are separate; the new Codex login does not grant GitHub
   repository access. On this computer the existing Git credential should
   remain available, but verify it before relying on pushes.
6. If using another computer or Windows user profile, clone `main`, create a
   Python 3.11 64-bit environment, install `requirements.txt`, and securely copy
   the local-only assets and useful `sessions/` data. Do not publish the
   KEYENCE-owned files merely to transfer them.

## Start here

On the current computer, open this folder as the Codex workspace:

```text
C:\Users\u0110583\Downloads\LJ-S_PyLib_1_0_0_0-01\PYTHON\rotation_scan
```

Then run:

```powershell
git status --short
..\..\.venv\Scripts\python.exe verify_project_setup.py
..\..\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

On a fresh clone where that relative virtual environment does not exist, create
a Python 3.11 64-bit environment, install `requirements.txt`, and run the
verifier with that environment's Python executable.

Suggested first prompt for a new account:

> Open this repository, follow AGENTS.md, read PROJECT_HANDOFF.md and PLAN.md,
> run the setup verifier and tests, inspect the Phase 0-3 validation records,
> and report readiness for Phase 4. Do not begin reconstruction until you have
> summarized the zero-radial-shift assumptions, provisional outputs, offline
> acceptance tests, and the separate Phase 4bis compensation plan.

## Repository and version control

- GitHub: `https://github.com/JonasLannoo/volscan_keyence.git`
- Branch: `main`
- Phase 0 commit: `b1b8b15`
- Phase 1 commit: `4415e0f`
- Phase 2 commit: `582906c`
- Phase 3 is accepted; its acceptance commit is the newest functional commit on
  `main` after this handoff update.
- The newest commit may be a documentation-only handoff commit after the Phase
  2 commit above.
- At this handoff, all required Phase 0-2 source changes are committed and the
  branch is pushed.

The GitHub repository intentionally does not contain KEYENCE-owned files,
captured scans, generated point clouds, or the virtual environment. Switching
OpenAI accounts on this same Windows user profile preserves those local files.
On another computer, clone the repository and reinstall/copy the local-only
items listed below.

Validated development environment at handoff: CPython 3.11.9 64-bit, NumPy
2.4.6, Matplotlib 3.11.0, and Open3D 0.19.0. `requirements.txt` remains the
installation contract; these exact versions are recorded for troubleshooting.

## Hardware and confirmed configuration

- Controller: KEYENCE LJ-X8000A.
- Head: LJ-X8400.
- Controller IP: `192.168.0.1`.
- Command port: `24691`.
- High-speed port: `24692`.
- Active program used during validation: program 0.
- Scanner line: vertical and parallel to the turntable rotation axis.
- Scanner is aimed approximately through the turntable centre.
- The current 2026-09-08 mounting is physically upright: scanner `+X` maps to
  upward object Z. Earlier 2026-09-04 captures were made with the head rotated
  180 degrees and require `axis_height_sign = -1` when reprocessed.
- Rotation is clockwise when viewed from above. The earlier counter-clockwise
  interpretation was corrected during Phase 4 because it mirrored label text.
- Turntable: constant speed, no encoder, one revolution a little over two
  minutes. Recorded tests used 120-130 seconds but a production period range
  still needs measurement.
- Initial and validated acquisition rate: exactly 20 Hz.
- Target: cylinder with an image that is unique around its circumference.
- Product diameter and height are intentionally not reconstruction inputs;
  future targets include non-cylindrical centred products.
- Actual LJ-X8400 callbacks include luminance despite the non-B head name.
- Confirmed profile layout: 3,200 X points, 0.075 mm X pitch, 0.008 mm Z unit,
  luminance enabled.

The controller's factory program originally used continuous trigger, 1000 Hz,
batch OFF, and a three-profile time-axis median. The application changes only
documented RUNNING settings needed for acquisition, verifies them, and restores
the originals. It never writes SAVE.

## Completed work

### Phase 0: accepted

- Correct LJ-X SDK family installed and used.
- Connection, identity/status, settings, SimpleArray pre-start, software
  triggering, callback data, height, luminance, and cleanup validated.
- The early invalid height profiles were explained by temporal median-filter
  warm-up, not an optical failure.
- See `PHASE0_VALIDATION.md` and `docs/VENDOR_SAMPLE_REVIEW.md`.

### Phase 1: accepted

- Reliable controller-timed acquisition at 20 Hz.
- Config validation, RAM estimate, watchdog, cancellation, repeated runs,
  callback consumer, profile continuity checks, raw NPZ/JSON persistence,
  reload hash verification, preview plot, and Tk operator application.
- Hardware/operator validation passed for 5-second and 120-second captures.
- See `PHASE1_VALIDATION.md`.

### Phase 2: accepted and pushed

- Full-resolution flat/unwrapped cloud from valid raw samples.
- Coordinates are X = scanner mm, Y = profile index, Z = scanner mm. Y is not
  physical millimetres or angle yet.
- Correct 10-bit luminance-to-grayscale mapping.
- Chunked binary PLY/PCD save, import, full reload/hash verification, display-
  only downsampled preview, live cleanup preview, non-destructive derived
  cleanup history, undo/delete/export, hierarchy UI, and persistent names.
- Every Open3D operation runs outside the Tk process. Do not regress this: an
  earlier 130-second build crashed with `Tcl_AsyncDelete` when Open3D ran in a
  Tk background thread.
- Operator confirmed hierarchy, preview, crop, cleanup, undo, and save.
- Automated suite passed 20 tests at Phase 2 completion.
- A 130-second session produced 2,600 requested profiles and 7,032,545 valid
  cloud points; its saved cloud hash verified.
- See `PHASE2_VALIDATION.md`.

### Phase 3: accepted

- Conservative two-stage overlap detection uses temporal luminance changes for
  candidate search and independently verifies full-resolution luminance,
  height, valid-mask overlap, adjacent windows, and competing-peak separation.
- The application provides configurable period bounds and automatic/manual X
  ROI, runs detection in a separate process, displays accepted/rejected results
  in the hierarchy, and opens an intuitive full-image and matching-window
  review.
- A provenance-linked flat/cleaned cloud can now select exact raw profile/X
  samples for overlap. The cloud is a mask only; matching and the immutable
  one-revolution slice retain raw height/luminance. Imported and rotational
  clouds are rejected. The 2026-09-09 `croissant2` replay mapped 5,603,446
  cleaned points and materially improved all main match metrics. Its original
  rejection was traced to one weak local temporal-gradient score even though
  that window had strong direct raw colour, distance, and validity agreement.
  The refined detector accepts each adjacent window through either gradient
  evidence or all strict direct raw checks; the same replay is now accepted at
  6,144 profiles / 122.88 seconds (gradient 3/4, direct 4/4).
- The overlap review now plots median absolute distance error in millimetres
  instead of the misleading temporal height-gradient correlation. It reports
  binned distance contrast plus full-resolution median/P95 error and indicates
  whether the best distance lag agrees with the luminance candidate. The old
  derivative correlation remains in the NPZ for diagnostics. On accepted
  `croissant2_angled`, both signals selected 6,145
  profiles, with 0.035 mm versus 5.523 mm typical binned error (155.9x).
- Accepted results contain an immutable exact one-revolution raw slice with
  provenance. Rejected results contain diagnostics and never silently create a
  trimmed artifact.
- Three stable real scans were accepted at 2,458 profiles / 122.90 seconds. The
  weak/ambiguous scan was conservatively rejected. The operator accepted the
  application workflow and review images.
- See `PHASE3_VALIDATION.md`.

## Current architecture

- `rotation_scan_app.py`: main Tk application and Phase 1-4 operator workflow;
  records mounting, physical-distance, and above-view rotation-direction
  context and builds, reviews, previews, and cleans rotational reconstructions
  through isolated processes.
- `rotation_scan.py`: Phase 0 diagnostic entry point and SDK discovery.
- `ljx_device.py`: controller lifecycle, settings transaction, and acquisition.
- `config.py`: validated connection/acquisition settings.
- `scan_data.py`: authoritative raw model, analysis, NPZ/JSON storage.
- `plot_scan_session.py`: raw height/luminance preview.
- `pointcloud_tools.py`: flat conversion, formats, derived cleanup, hashes.
- `pointcloud_worker.py`: isolated full-resolution Open3D worker.
- `pointcloud_preview.py`: isolated display preview.
- `pointcloud_cleanup_preview.py`: isolated live sampled cleanup preview.
- `overlap.py`: offline two-stage detector and exact one-revolution extraction.
- `plot_overlap.py`: full height/luminance, matching-window, and score review.
- `phase3_overlap.py`: isolated Phase 3 replay/application worker entry point.
- `reconstruction.py`: Phase 4 zero-shift or axis-depth-compensated transform,
  optional measured in-plane tilt correction, comparison-only reference radius,
  provisional polar volume, provenance checks, conventional Z-up object
  coordinates, explicit cross-axis reporting, and streamed/hash-verified
  rotational PLY output with a cleanup-compatible sidecar.
- `plot_reconstruction.py`: static unwrapped/3D/cross-section/coverage review.
- `phase4_reconstruct.py`: standalone and Tk-worker Phase 4 entry point; accepts
  a manual processed-axis estimate or derives one from a known-cylinder
  reference without using target dimensions.
- `cylinder_offset.py` / `phase4bis_cylinder_offset.py`: standalone Phase 4bis
  physical known-cylinder axis calibration, eccentricity fit, and measured
  recentered cloud.
- `machine_calibration.py` and `calibrations/`: validated, mounting-specific
  conversion from repeatable physical housing distance to processed axis depth.
- `phase1_capture.py` / `phase2_pointcloud.py`: CLI and offline workflows.
- `PLAN.md`: detailed remaining design and acceptance criteria.

## Required local-only assets

These paths exist on the current computer and are excluded by `.gitignore`:

```text
vendor/ljx/LJX8_IF.dll
vendor/ljx/LJXAwrap.py
docs/LJ-X8000A_Communication_Library_Reference_Manual.pdf
docs/sample_HowToCallFunctions.py
docs/sample_ImageAcquisition.py
sessions/
../../.venv/
```

Validated SHA-256 values for the critical SDK/manual files:

```text
19C2E955ED0EBBC5A4427DA1B67A2CC64FB0FD4F12D5BB979BCD0CAEFA98B9E4  vendor/ljx/LJX8_IF.dll
09630451CA422F943DF55DFD3CBF6F02DDC09BD96ADE17516DFD424EF0E76464  vendor/ljx/LJXAwrap.py
479144FD43E2AE9574D6EEB83AE941FF991FEE975C3E15F76EC05156D0B78E93  docs/LJ-X8000A_Communication_Library_Reference_Manual.pdf
```

The DLL was identified during Phase 0 as v1.3.0.1 and validated with this
wrapper. Do not mix it with the older LJ-S `LJS8_IF.dll`/`LJSwrap.py` family.

Generated sessions are valuable offline replay fixtures and must not be
deleted. Important sessions include:

- `scan_20260904_140550`: complete 5-second/100-profile scan.
- `scan_20260904_140904`: complete 120-second/2,400-profile rotating scan.
- `scan_20260904_142450`: complete 130-second/2,600-profile rotating scan and
  verified 7,032,545-point flat cloud.
- `scan_20260904_144953` and `scan_20260904_145259`: later complete 130-second
  local captures available for offline Phase 3 comparison.
- `scan_20260908_082653`, `scan_20260908_082939`, and
  `scan_20260908_083423`: straight, deliberately off-centre, and deliberately
  angled Pringles-holder scans. All three have verified Phase 2 clouds,
  accepted approximately 123-second Phase 3 revolutions, and full schema-5
  mounting-corrected reconstructions. Preserve them as Phase 4bis alignment
  fixtures.
- `phase1_cancel_test` and `phase1_post_cancel_recovery`: cancellation/recovery
  evidence.

## Current milestone: Phase 4 integrated operator validation

Use an accepted `one_revolution.npz` to build the closed 3D point cloud. Product
dimensions and circularity are not target inputs. The application exposes the
zero-shift baseline, an operator-estimated processed-axis coordinate, a known-
cylinder machine-axis reference, and a calibrated physical housing distance.
For the straight mount, the matched 2026-09-09 reference pairs 432.0 mm from
turntable centre to the selected housing point with 47.590550 mm processed
depth. The +14-degree reference has a corrected 73.94 mm diameter at its centre;
a robust central 10% height band pairs the same distance datum with 60.113234 mm
processed depth after tilt
correction. The earlier 61.189860 mm result assumed the wrong 76 mm diameter
and is invalid; the app detects its embedded obsolete calibration hash and
labels it as superseded. The corrected full result is stored below the
reference overlap as `phase4_calibrated_center_73_94`. Both current calibrations are
provisional, await independent
validation, and are selected by exact mounting rather than transformed into
each other. Straight, +14-degree, and
legacy upside-down mounting presets remain separate. Acquisition and
reconstruction both offer clockwise/counter-clockwise direction explicitly as viewed from above;
the selection is persisted and controls the reconstruction angular sign. All
current volumes remain provisional because lateral laser-plane offset and full
alignment are not calibrated. The
standalone and integrated offline replay paths pass. Operator review found orientation and see-through
display problems and mirrored text; schema 4 now uses clockwise inverse
rotation, outward signed radius, conventional Z-up coordinates, preserves all
valid geometry for manual trimming, reports non-positive radii, and uses a
denser preview. Schema 5 changes the current mounting default to
`object Z = +scanner X`, keeps `-1` available for the older upside-down
captures, and applies an explicit signed scanner-plane tilt correction before
the rotational transform. On the intentionally tilted 2026-09-08 scan, +14
degrees removes the cone-like mounting distortion. The cylinder's known 76 mm
diameter is stored as a comparison-only 38 mm radius; it never changes
coordinates, volume, or calibration. Integrated schema-7 GUI/operator
revalidation is pending. The suite passes 54 tests and the setup verifier now
requires both machine calibrations and the Phase 4 source/validation files. Do not alter Phase 1/3 or accepted
Phase 4 baseline artifacts.

## Known limitations and decisions still needed

- Measure several true turntable periods to establish nominal/min/max bounds.
- Confirm whether acquisition begins only at steady speed or needs a spin-up
  exclusion interval.
- The printed image helps only to the extent that captured luminance represents
  it reliably; overlap must combine signals and report ambiguity.
- The flat cloud Y coordinate is profile index. Physical angular placement is
  deferred until one revolution is detected.
- Phase 4 deliberately proceeds with zero radial shift and no lateral shift;
  rotation direction is clockwise viewed from above. Straight scans use zero
  tilt, while a known mounting tilt can be supplied explicitly. Product
  dimensions are never reconstruction inputs; a known radius may be displayed
  only as an out-of-band validation comparison.
- Phase 4bis will test and compensate radial shift. A reusable radial-axis anchor
  is required only before changing an assumption-based volume into a trusted
  calibrated measurement.
- The corrected known-cylinder Phase 4bis experiment uses physical radius
  `axis_coordinate - (-scanner_z)`, with straight-mount axis coordinate
  `87.514 mm`. It estimates `31.720 mm` eccentricity for
  `straight_holder_pringles_ooc`, leaving 6.280 mm clearance inside the 38 mm
  radius. The recentered cloud contains measurements only. Its robust measured
  polar volume is 993.958 mL versus 1005.053 mL from the known radius and
  measured height. The removed first experiment's 33.165 mm partial-arc result
  used the depth sign incorrectly and must not be reused.
- The 87.514 mm coordinate above is historical 2026-09-08 evidence only. Its
  processed surface depth differs from the 2026-09-09 scans by about 39.34 mm,
  and the old sessions lack a controller geometry snapshot. Never pair it with
  the 432.0 mm housing measurement. New acquisitions record measurement range,
  X/Z reversal, X/Z shift, tilt correction, and height correction settings.
- A full turn and a closed surface do not identify absolute axis depth: multiple
  axis offsets create closed shapes with different dimensions and volumes.
  Unanchored reconstructions must remain explicitly provisional.
- Initial volume reconstruction assumes one radially visible surface sample per
  angle/height. Deep concavities, undercuts, transparent regions, and occluded
  surfaces require additional views or sensing.
- A software overlap decision cannot physically guarantee a revolution for
  symmetric products. A fiducial or once-per-revolution sensor is the fallback
  if a hard guarantee is required.

## Safety and workflow reminders

- Raw data and generated sessions belong to the user. Never delete them unless
  explicitly asked and the exact target is verified.
- Never infer that ping alone proves acquisition readiness.
- Preserve the controller restore/read-back behavior on all exceptions,
  cancellation, and shutdown paths.
- Run `python -m unittest discover -s tests -v` after code changes.
- Develop Phase 4 zero-shift reconstruction offline and keep it uncommitted until
  its tests pass and the operator has reviewed the reconstruction diagnostics.
  Preserve that accepted baseline before beginning Phase 4bis sensitivity and
  compensation work.
