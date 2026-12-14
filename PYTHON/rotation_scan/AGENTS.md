# Codex project instructions

Before changing this repository, read `PROJECT_HANDOFF.md`, `PLAN.md`, and the
validation file for the active phase. Run `python verify_project_setup.py` and
inspect `git status --short` before making edits.

This project controls real KEYENCE laser hardware. Preserve these invariants:

- Never guess LJ-X setting addresses or encodings. Use the local communication
  manual and the validated wrapper behavior.
- Do not write the controller SAVE area. Temporary RUNNING changes must be read
  back, restored, and verified on every exit path.
- Raw scan NPZ data is authoritative and immutable. Cleanup always creates a
  derived artifact with history.
- Keep acquisition callbacks minimal and keep all Tk calls on the main thread.
  Open3D work must remain in separate processes because in-thread Open3D use
  previously caused a fatal Windows/Tk wrong-thread crash.
- Do not commit vendor SDK binaries/wrappers, vendor manuals/samples, generated
  diagnostics, sessions, point clouds, virtual environments, or credentials.
- Work phase by phase. Run automated tests and relevant offline replay checks,
  then ask the operator to validate hardware/GUI behavior before committing a
  functional phase unless the user explicitly directs otherwise.
- Preserve unrelated user changes and generated local scan data.

Phase 3 conservative overlap detection and one-revolution trimming is accepted.
When overlap is launched from a provenance-linked flat/cleaned flat cloud, its
retained points are an inclusion mask only: correlations use the immutable raw
height/luminance values, and the saved revolution remains an exact raw slice.
Imported and rotational clouds must not be treated as overlap masks.
Phase 4/4bis reconstruction now has an integrated Tk candidate after standalone
offline validation. Preserve the accepted zero-shift baseline and corrected
physical depth sign, then obtain operator GUI/visual validation before marking
the phase accepted or beginning Phase 5 workflow hardening.

Phase 4 must not require dimensions of the scanned product. Its first prototype
deliberately assumes zero radial shift and no lateral offset. The default
straight mounting has zero in-plane tilt; an operator-supplied measured tilt may
be corrected before rotation and must be recorded in every artifact. Record all
remaining assumptions and label geometry/volume provisional. Phase 4bis will
then quantify radial-shift sensitivity with synthetic and real examples and add
reusable machine calibration/compensation. Do not claim that one full rotation
or surface closure proves the zero-shift assumption.

The integrated workflow may use an operator processed-axis estimate, estimate
axis depth from a known-cylinder machine reference, or use a matching physical-
distance machine calibration, then apply it to arbitrary compatible targets
without target dimensions. Two provisional 2026-09-09 housing-datum
calibrations pair 432.0 mm physical distance with processed axis depth:
47.590550 mm for the straight mount (`scan_20260909_113133`, 76 mm reference)
and 60.113234 mm for the +14-degree mount (`scan_20260909_161359`, 73.94 mm
diameter over the central 10% height band, after tilt correction).
Neither is independently validated. Never apply one mounting's calibration to
the other.
Physical measurements may affect geometry only through the traceable matching
calibration. Known-circle centre/eccentricity fitting remains product-specific
and must not be applied to non-circular targets.

The corrected Phase 4bis cylinder experiment uses the centred 76 mm diameter
scan to estimate the fixed axis coordinate. Preserve the physical depth sign:
with `s = -scanner_z`, radius is `axis_coordinate - s`, not `s + shift`.
The off-centre cloud contains transformed measurements only and is recentered
using a known-radius fit. Keep its product-specific fit and known-diameter
reference volume distinct from a future dimension-free measurement.

The older 2026-09-08 straight reference resolved 87.513561 mm, but its
processed surface depth differs from the 2026-09-09 scans by about 39.34 mm and
its controller geometry snapshot was not recorded. Preserve it as historical
Phase 4bis evidence only; never pair it with the 432.0 mm physical measurement.
New acquisitions record the documented coordinate-frame RUNNING settings.

When a phase is accepted, update `PLAN.md`, its validation document, and
`PROJECT_HANDOFF.md`, then commit and push only the necessary tracked files.
