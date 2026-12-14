# Phase 4bis validation - physical eccentric-cylinder experiment

Status: **corrected standalone physics-based experiment implemented and
automatically validated; reusable axis calibration integrated into the app;
operator GUI/visual validation pending**.

Only the product-independent part is used by generic application
reconstruction: estimating the fixed machine axis coordinate from a known
cylinder reference, then applying it to any compatible target. The fitted
cylinder centre, eccentricity, nominal-radius comparison, and recentering remain
explicitly cylinder-only. The app displays existing cylinder-validation results
but does not apply that known-circle model to arbitrary products.

The standalone cylinder-validation command accepts clockwise or
counter-clockwise table motion, always interpreted from above. The selected
direction controls the angular-transform sign used for the fitted centre,
review cross-section, and recentered measured cloud, and is stored in schema-3
metadata. Changing direction mirrors the fitted X coordinate and cloud
handedness; it must not change eccentricity magnitude or the scalar volume.

The reusable provisional results are stored as mounting-specific machine
calibrations. The matched 2026-09-09 straight reference pairs 432.0 mm from the
turntable rotation centre to the confirmed operator-selected scanner-housing
point with processed axis coordinate 47.590550 mm. Later compatible straight
measurements use
`axis_current = 47.590550 + distance_current - 432.0`.

The +14-degree reference `scan_20260909_161359` has a corrected 73.94 mm centre
diameter at its centre. A robust central 10% height band pairs the same
432.0 mm datum with 60.113234 mm processed axis depth after tilt correction.
Compatible angled
measurements use
`axis_current = 60.113234 + distance_current - 432.0`. Each conversion is valid
only for its exact mounting; the app selects rather than transforms between
them. The older 87.513561 mm result below remains valid only inside its
historical 2026-09-08 known-cylinder experiment; its scan geometry is
incompatible with the 2026-09-09 physical-distance pairs.

The initial uncommitted angled calibration assumed 76 mm and produced
61.189860 mm axis depth and 1,101.640 mL for the reference. Those values are
invalid. The final centre-band 73.94 mm calibration produces 1,040.035 mL over
243.676 mm integrated height. Its centre band matches 73.940 mm; whole-height
mean/median equivalent diameters are 73.717/73.848 mm because the measured
profile changes toward the ends. These values are self-consistency evidence,
not independent validation.

## Correction to the first experiment

The first attempt incorrectly added an offset to the already outward-oriented
scanner depth and then fitted only a partial arc. That does not represent the
fixed scanner observing an eccentric circle through a laser plane. Its generated
`phase4bis_known_cylinder_v1` directory was removed and its 33.165 mm estimate
must not be used.

For the existing scanner convention `s = -scanner_z`, the physical surface
radius from the turntable axis is:

```text
q(theta, height) = axis_coordinate - s(theta, height)
```

The minus sign is essential. With a cylinder centre `c` fixed to the table and
rotating through angle `theta`, the measured intersection must satisfy:

```text
p(theta) = q(theta) * u(theta)
|p(theta) - c| = R
u(theta) = (-sin(theta), cos(theta))
```

Equivalently, the forward radial profile is the positive ray/circle
intersection. The implementation now calibrates and fits this physical model
directly before any point-cloud recentering.

## Inputs

- Axis reference: `scan_20260908_082653` (`straight_holder_pringles`).
- Off-centre target: `scan_20260908_082939`
  (`straight_holder_pringles_ooc`).
- Known diameter: 76 mm; radius: 38 mm.
- Both scans use the straight upright mounting and zero tilt correction.

## Results

- Axis coordinate in the current `-scanner-Z` coordinate: **87.514 mm**.
- Physical formula: `radius = 87.514 mm - (-scanner_z_mm)`.
- Estimated cylinder centre in the turntable frame:
  **(-17.352, 26.553) mm**.
- Estimated eccentricity: **31.720 mm**.
- Axis clearance inside the 38 mm cylinder: **6.280 mm**.
- Profiles within 1.00 mm of the physical known-cylinder fit:
  **2001 / 2460 (81.3%)**.
- Representative measured section radius after the physical transform:
  approximately **37.790 mm**.
- Full measured height span: **221.550 mm**.
- Robust measurement-based external volume, using the median polar area over
  the central 10-90% of height across the full measured height:
  **993.958 mL**.
- Known 38 mm radius times measured height reference volume:
  **1005.053 mL**.

The measured estimate is 11.095 mL, or about 1.10%, below the known-radius
reference. Unlike the first attempt, the corrected cloud contains no synthesized
points. Every point is a transformed measurement; the known diameter is used to
calibrate the axis coordinate and constrain the centre estimate.

## Artifacts

Generated below
`sessions/scan_20260908_082939/phase3_overlap/phase4bis_physical_cylinder_v2`:

- `cylinder_offset_metadata.json`
- `cylinder_offset_review.png`
- `recentered_measured_cylinder.ply`

The full PLY reload contains 7,256,430 finite points and colours, and its file
SHA-256 matches metadata. Turntable/background points at the vertical edges are
preserved for explicit operator trimming, so the full-cloud radius distribution
must not be interpreted without the product-height selection.

## Acceptance checks

1. In the review, confirm that the blue measured radial profile follows the
   orange physical forward model around the full revolution.
2. Confirm that the reconstructed measured cross-section follows the red 76 mm
   circle and that the black turntable axis lies about 6.28 mm inside it.
3. Open the PLY and confirm that the cylinder is recentered while measured
   deviations and luminance remain present.
4. Do not reuse the per-scan product-centre offset for another placement. The
   axis coordinate is reusable only while the scanner/turntable mounting stays
   fixed.
5. Validate the axis coordinate with an independent reference before treating
   volumes for unknown objects as calibrated measurements.
