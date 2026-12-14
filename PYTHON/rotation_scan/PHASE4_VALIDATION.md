# Phase 4 validation - standalone zero-shift reconstruction

Status: **automated and recorded-data validation passed; schema-7 app
integration implemented and awaiting operator GUI/visual validation**.

Phase 4 intentionally implements only the agreed baseline assumptions:

- `radial_shift_mm = 0` (axis at scanner Z zero);
- scanner X is the vertical rotation-axis direction, with its mounting sign
  recorded explicitly;
- no laser-plane lateral offset and zero tilt by default; a separately measured
  in-plane tilt can be corrected explicitly;
- table rotation is clockwise viewed from above; and
- no product diameter, height, or circular shape is used in reconstruction.

A known radius may be supplied only as a validation reference. Tests enforce
that it cannot change geometry, volume, or calibration status.

All volumes from this phase are labelled assumption-based and provisional.
Phase 4bis will test radial shift and add compensation after this baseline is
accepted.

## Schema-7 application integration

The Tk application now builds Phase 4 from an accepted Phase 3 result in an
isolated subprocess. The operator explicitly selects straight (0 degrees),
angled (+14 degrees), or legacy upside-down mounting; clockwise or
counter-clockwise turntable motion as viewed from above; and one axis method:

- preserve the zero-shift baseline;
- use an operator-supplied processed scanner-depth axis coordinate; or
- estimate that coordinate from a known-cylinder reference scan and known
  reference diameter; or
- convert a repeatable scanner-housing-to-turntable-centre measurement through
  a mounting-specific machine calibration.

For compensated output the physical radius is
`q = axis_coordinate - corrected_scanner_depth`. The known reference dimension
anchors machine geometry only and never constrains the target product. A
physical sensor-to-turntable-centre measurement is stored and shown. It affects
geometry only when the operator explicitly selects the calibrated physical-
distance method; otherwise it remains comparison metadata.

The current provisional straight calibration records that 432.0 mm, measured
from the turntable rotation centre to the operator-selected scanner-housing
point in the exact position used by `scan_20260909_113133`, corresponds to
processed axis coordinate 47.590550 mm. For the same housing datum,
`axis_current = 47.590550 + distance_current - 432.0`. The application
shows the resolved coordinate before reconstruction, records the calibration
file hash and complete evidence, and rejects it for another mounting or a
different controller/head serial number.

The +14-degree mounting has its own provisional paired calibration from
`scan_20260909_161359` (`hoge_pringles_angled`). Its corrected centre diameter
is 73.94 mm at the cylinder centre, not the initially assumed constant 76 mm.
The calibration therefore uses the robust central 10% height band rather than
imposing that diameter over the ends. The same 432.0 mm housing measurement
corresponds to 60.113234 mm processed axis depth after the +14 degree scanner-
plane correction. The central-band section estimates span
60.078392-60.190332 mm from the 10th to 90th percentile over 315 sections.
Compatible later angled scans use
`axis_current = 60.113234 + distance_current - 432.0`. The application chooses
the calibration by mounting preset; the two files are never interchangeable.
The same precisely marked housing point and measurement direction must be used
every time.
The direction is recorded during acquisition, prefilled from session metadata,
passed into reconstruction, and shown in the hierarchy/details. It changes the
angular transform sign: clockwise uses `X = -r*sin(theta)`, while
counter-clockwise uses `X = +r*sin(theta)`. Choosing the wrong direction mirrors
the reconstructed surface/luminance handedness, although it does not change the
scalar polar-volume integral.

The dialog supports the Phase 3 ROI or a manual product-height ROI, coverage
threshold, diagnostics-only replay, comparison-only target diameter, and
full-resolution PLY creation. Results appear below their overlap source with
review, 3D preview, details, cleanup-compatible cloud sidecar, export, rename,
undo, and delete workflows. Existing cylinder-only Phase 4bis results are also
reviewable, but the product-specific known-circle fit is not exposed as a
generic non-circular-product correction.

The suite now passes 54 tests, including axis-compensated eccentric-cylinder
volume invariance, proof that uncalibrated physical-distance metadata cannot
alter geometry, calibrated physical-distance conversion, mounting mismatch
rejection for both mounting-specific files, and cleanup-sidecar creation. A
recorded-data diagnostics replay recovered
`87.513561 mm` from `scan_20260908_082653` and applied it to
`scan_20260908_082939`; all 7,256,430 target samples were processed without
changing the source. Its untrimmed 1,117.825 mL result includes visible
turntable/background regions and is evidence that the operator must select the
product-height ROI before evaluating volume, not a replacement for the earlier
cylinder-only robust-volume experiment.

A second recorded-data replay used the matched 2026-09-09 straight reference
and a 432.0 mm current housing distance. It resolved 47.590550 mm processed
axis, marked physical distance as used for geometry, and produced a schema-7
diagnostics result without modifying the source. Its 1,023.443 mL whole-ROI
volume is a pipeline check only and still requires operator product-height
trimming before dimensional acceptance.

An angled recorded-data reference replay used `hoge_pringles_angled`, its
recorded 432.0 mm housing distance, the corrected 73.94 mm centre diameter, and
the +14 degree correction. The final centre-band calibration resolves
60.113234 mm processed axis depth and produces 1,040.035 mL over 243.676 mm
integrated height. The central calibration band matches 73.940 mm by
construction; over the complete height, the area-average/median equivalent
diameters are 73.717/73.848 mm because the measured profile varies toward the
ends. This is not independent validation. The earlier 61.189860 mm /
1,101.640 mL replay used the wrong 76 mm assumption and is invalid.
The corrected full 7,758,880-point result is stored at
`scan_20260909_161359/phase3_overlap/phase4_calibrated_center_73_94`; its streamed PLY
reload/content hash verified. The app detects the changed calibration hash and
labels the older `phase4_reconstruction_2` result as `superseded_calibration`
instead of presenting its volume as current.
Applying the calibration to `croissant2_angled` also executes successfully, but
only 14.22% of its current corrected-height columns reach 90% angular coverage.
Its resulting 36.541 mL is therefore a pipeline diagnostic, not yet a useful
volume comparison; product-height selection/coverage must be reviewed.

The historical 2026-09-08 known-cylinder experiment resolved 87.513561 mm, but
its measured surface depth is about 39.34 mm different and the session lacks a
recorded controller geometry snapshot. That value is retained for the old
Phase 4bis experiment and must not be combined with the 432.0 mm measurement.

## Safety and provenance

- The command is offline and never connects to the controller.
- It accepts only an accepted Phase 3 `one_revolution.npz`.
- The Phase 3 slice is cross-checked sample-for-sample against the authoritative
  Phase 1 session, then marked read-only in memory.
- Phase 1/3 files are never modified. Every run creates a new derived directory.
- The full PLY is written and verified in blocks; preview sampling affects only
  display diagnostics.
- Missing samples remain missing. Non-positive signed radii are reported and
  retained in the point cloud for operator-controlled trimming. They are
  excluded only from provisional polar-area integration and are never silently
  converted to positive radii.

## Standalone command

From `PYTHON/rotation_scan`:

```powershell
..\..\.venv\Scripts\python.exe phase4_reconstruct.py `
  sessions\scan_20260908_082653 `
  --validation-reference-radius-mm 38
```

For the intentionally tilted session, add `--scanner-tilt-degrees 14`. For a
2026-09-04 capture made with the scanner upside down, add
`--axis-height-sign -1`.

The session path resolves its newest accepted Phase 3 result. The default output
is a new `phase4_zero_shift` directory below that overlap result. Use
`--skip-cloud` for a quick metrics/plot-only replay or `--preview` to open the
saved cloud through the existing isolated Open3D preview process.

## Expected artifacts

- `rotational_cloud_zero_shift.ply`: every valid ROI sample transformed into a
  conventional Z-up object frame (`object Z = +scanner X` for the current
  upright mounting), with no interpolation or automatic cleanup;
- `reconstruction_metadata.json`: source hashes, assumptions, coordinate
  convention, streamed PLY hashes, seam/coverage metrics, and provisional
  volume;
- `reconstruction_diagnostics.npz`: per-height coverage and slice-area arrays;
- `reconstruction_review.png`: unwrapped signed radius, sampled 3D cloud,
  horizontal cross-sections, coverage, and provisional slice area.

## Automated and recorded-data results (updated 2026-09-09)

The complete suite passes 54 tests. The Phase 4 tests cover both angular
directions and the clockwise default, zero-shift-only guard, cylinder polar
volume, ellipse and asymmetric star-shaped surfaces, missing/non-positive
radii, exact Phase 3 source comparison, deterministic streamed PLY reload,
static review output, 14-degree scanner-plane tilt correction, proof that a
validation radius does not influence geometry or volume, and review-slice
selection nearest 10%, 50%, and 90% of the full scan.
Two additional Phase 4bis tests validate reference-axis recovery with the
physical depth sign and known-radius eccentricity fitting over a revolution.
The project setup verifier also passes.

Quick `--skip-cloud` replay results for all accepted real Phase 3 revolutions:

| Session | Exported valid points | ROI X slices | Eligible slices | Provisional volume | Closing seam median / p95 |
| --- | ---: | ---: | ---: | ---: | ---: |
| `scan_20260904_142450` | 6,647,880 | 2,706 | 99.45% | 68.160 mL | 0.038 / 0.066 mm |
| `scan_20260904_144953` | 7,187,800 | 2,925 | 99.59% | 73.520 mL | 0.034 / 0.054 mm |
| `scan_20260904_145259` | 3,447,919 | 1,405 | 93.59% | 118.633 mL | 0.055 / 0.125 mm |

Before the orientation correction, the latest scan was exported twice at full
resolution, using profile block
sizes 32 and 17. Both 51,719,046-byte PLY files had identical point, colour,
combined-content hashes, point count, and volume. A separate Open3D process
loaded all 3,447,919 points and colours with finite coordinates. Generated
replay directories remain ignored local data.

### Corrections after operator review

The first operator review reported an apparently inside-out/upside-down cloud
and noise at the assumed central axis. Inspection found that schema 1 exported
raw signed scanner Z although its diagnostics and volume correctly defined the
outward radius as `-scanner Z`; it also placed the scanner-X rotation axis in
PLY X instead of the viewer's conventional vertical Z and emitted non-positive
radii.

Schema 2 corrected the radial and vertical coordinate conventions, but its
automatic removal of cross-axis samples also removed the measured turntable.
The operator explicitly requested that all valid measured geometry remain
available for the existing manual trimming workflow.

Schema 3 therefore implements the accepted data-preservation behavior:

- use the same signed outward radial coordinate for the cloud and plots;
- export object coordinates as horizontal X/Y and vertical
  `Z = -scanner X` for the validated mounting; and
- retain every valid measured point, including turntable and signed cross-axis
  samples, while counting them and excluding them only from provisional volume.

The point viewer now also accepts a configurable point size. Phase 4 preview
defaults to one million two-pixel points instead of 300,000 one-pixel points;
this reduces the misleading see-through/inside-out appearance of an unmeshed
point cloud, which has no face normals or front/back surface semantics. The
coordinate correction does not alter Phase 1/3 artifacts or provisional
volume.

The next operator review found readable geometry but mirrored label text. That
is decisive evidence that the angular sign was reversed, most likely because
the initial physical direction interpretation did not account for the mounted
sensor orientation. Schema 4 changes the recorded table direction to clockwise
viewed from above and uses inverse `Rz(+theta)`, giving
`(-r*sin(theta), r*cos(theta), -scanner_x)`. Both directions remain explicit CLI
options, but clockwise is the validated default. Do not use schema-1 through
schema-3 outputs for further acceptance.

Full schema-4 output was generated for every accepted Phase 3 revolution:

- `scan_20260904_142450/phase3_overlap/phase4_clockwise_v4`
- `scan_20260904_144953/phase3_overlap_1/phase4_clockwise_v4`
- `scan_20260904_145259/phase3_overlap/phase4_clockwise_v4`

Their 6,647,880, 7,187,800, and 3,447,919-point PLY files all passed streamed
reload/hash verification. `scan_20260904_150918` was not reconstructed because
Phase 3 rejected its ambiguous overlap and did not produce an authoritative
one-revolution artifact.

### Additional mounting-sensitivity replays (2026-09-08)

Schema 4 was applied to all three newly accepted alignment scans without
cleanup or interpolation:

| Scan name | Rotational points | Closing seam median | Provisional zero-shift volume | Visual zero-shift result |
| --- | ---: | ---: | ---: | --- |
| `straight_holder_pringles` | 7,271,351 | 0.140 mm | 1,715.605 mL | nearly cylindrical |
| `straight_holder_pringles_ooc` | 7,256,430 | 0.081 mm | 2,563.640 mL | strongly distorted/off-centre section |
| `angle_holder_pringles` | 7,192,392 | 0.073 mm | 880.760 mL | strong conical tilt distortion |

All three PLY reload/hash verifications passed. These deliberately different
mountings are valuable Phase 4bis fixtures: they show that good revolution
overlap and seam closure do not correct radial offset, off-centring, or tilt.
The volumes remain untrusted assumption-based results.

The substantial volume difference between recorded sessions is expected to be
visible rather than normalized away: their ROIs/visible objects differ, and the
absolute radial axis has not yet been calibrated. These numbers are evidence
for testing Phase 4bis, not trusted measurements.

### Schema-5 upright-mounting and tilt correction (2026-09-08)

The scanner is now mounted in its correct upright orientation, so schema 5
changes the default vertical mapping from `-scanner X` to `+scanner X`.
`axis_height_sign = -1` remains available to reproduce the 2026-09-04 captures
made with the sensor rotated 180 degrees.

Schema 5 also accepts a signed, externally supplied in-plane mounting angle and
rotates scanner X/Z into corrected height/radius coordinates before the table
rotation. It does not estimate the angle from product shape. The straight scans
were processed with 0 degrees; `angle_holder_pringles` was processed with the
known +14 degrees. The latter changes from a strong cone-like distortion to a
nearly straight cylinder in the review.

Full schema-5 outputs, without cleanup or interpolation, are in each session's
`phase3_overlap/phase4_mounting_corrected_v5` directory:

| Scan name | Tilt | Points | Equivalent zero-shift radius | Difference from known 38 mm radius |
| --- | ---: | ---: | ---: | ---: |
| `straight_holder_pringles` | 0 deg | 7,271,351 | 49.721 mm | +11.721 mm (+30.84%) |
| `straight_holder_pringles_ooc` | 0 deg | 7,256,430 | 62.160 mm | +24.160 mm (+63.58%) |
| `angle_holder_pringles` | +14 deg | 7,192,392 | 33.556 mm | -4.444 mm (-11.69%) |

All three full PLY files passed streamed reload/content-hash verification. The
known 76 mm diameter is converted to a 38 mm comparison radius and labelled
`comparison_only_not_used_for_calibration_or_geometry`; the artifacts remain
`calibration_status = assumed` and
`trusted_metric_volume = false`. The equivalent radius is the median radius of
equal-area eligible slices under the zero-shift assumption; it is not a fitted
cylinder radius. In particular, the deliberately off-centre scan is not a clean
radius measurement.

Review plots select horizontal cross-sections nearest 10%, 50%, and 90% of the
full scan-height range. They no longer use the first and last eligible slices.

## Acceptance procedure

1. Inspect `reconstruction_review.png`: verify orientation, closure, luminance,
   missing regions, cross-sections, and whether the assumed Z=0 axis causes
   visible crossings or implausible geometry.
2. Open the full PLY with `--preview` or `pointcloud_preview.py` and check that
   it is a closed rotational surface rather than a flat/spiralling sheet.
3. Confirm rings/background/turntable and invalid regions are visible and are
   not mistaken for product geometry. Use a narrower X ROI in a later replay if
   you want to isolate only the product before evaluating its volume.
4. Confirm zero-shift results say `assumed_zero_shift`; axis-compensated results
   say `axis_anchored_provisional`; and both say
   `trusted_metric_volume = false`.
5. Report which session you reviewed and whether its orientation, surface
   continuity, luminance placement, and seam look correct.
6. In the application, verify both mounting choices and both directions viewed
   from above. The known-good clockwise selection should leave label text
   readable; an intentional counter-clockwise replay should mirror handedness
   while retaining the same provisional scalar volume.
7. On scans containing a 432.0 mm physical measurement, choose
   `Use calibrated housing-to-centre distance`. Confirm the dialog resolves
   47.591 mm for `Straight (0°)` and 60.113 mm for `Angled (+14°)`. Changing
   mounting must select the matching calibration rather than reusing the other
   mounting's coordinate.
8. Verify diagnostics-only and full PLY modes, manual product-height ROI,
   hierarchy details, preview, cleanup, export, rename, undo, and deletion of
   derived results.
