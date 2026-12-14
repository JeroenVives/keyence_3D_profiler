# Phase 2 validation - flat point cloud and derived cleanup

Date: 2026-09-04

## Data convention

The Phase 2 flat/unwrapped cloud is built only from the requested acquisition
window in `raw_scan.npz`:

| Cloud axis | Meaning | Unit |
|---|---|---|
| X | Physical scanner X coordinate | mm |
| Y | Profile position in the requested window | profile index |
| Z | Decoded scanner height | mm |

Y is deliberately not labelled as millimetres: the turntable has no encoder,
and Phase 2 does not yet claim an angle or physical tangential distance. Phase 3
will detect one revolution; Phase 4 will apply the rotation-axis calibration.

Raw height value `0` remains invalid and does not become a point. All other raw
height values are converted with `(value - 32768) * z_unit_mm`. No interpolation
or hole filling is applied.

LJ-X luminance is 10-bit (`0..1023`), unlike the 8-bit assumption in the older
LJ-S script. Export colors use grayscale RGB with
`round(clip(luminance, 0, 1023) * 255 / 1023)`. The original 10-bit luminance
remains unchanged in `raw_scan.npz`.

## Outputs

Each complete raw session can produce:

```text
session_name/
    raw_scan.npz              # immutable authoritative input
    metadata.json
    flat_cloud.ply            # full-resolution valid points
    flat_cloud.json           # units, source hash, bounds, conversion details
    flat_cloud_cleaned*.ply   # optional derived cleanup result
    flat_cloud_cleaned*.json  # parent hash and ordered cleanup history
sessions/imported_clouds/
    imported_name.ply         # verified internal copy of an external cloud
    imported_name.json        # source path, bounds, hash, and cleanup history
```

Binary little-endian PLY and binary PCD exports are supported. The custom
chunked writers avoid requiring a second full Open3D copy merely to save large
clouds. Interactive previews are downsampled to at most 300,000 display points;
the stored and exported cloud remains full resolution.

All Open3D imports, reads, cleanup operations, and verification run in separate
Python processes. Tk itself never imports Open3D. This matters on Windows:
importing/disposing Open3D's GUI dependencies from a Tk background thread
caused `main thread is not in main loop` and `Tcl_AsyncDelete` crashes after a
130-second cloud build. The worker-process boundary also releases the large
verification copy when an operation finishes.

## Cleanup behavior

The following operations are available from `rotation_scan_app.py` and from
`phase2_pointcloud.py`:

- keep inside or outside an axis-aligned `(X mm, profile index, Z mm)` box;
- statistical outlier removal;
- radius outlier removal; and
- keep the largest DBSCAN component.

Every cleanup operation creates a derived cloud. Its JSON sidecar records the
source raw-session hash, parent point-cloud hash, parameters, input/output point
counts, and ordered history. **Undo cleanup** removes only the most recent
derived export; it never changes the base cloud or raw scan.

Radius and DBSCAN parameters operate in the explicitly mixed cloud coordinates,
so one Y unit is one profile. Their UI labels and saved parameter names state
this limitation.

The cleanup dialog starts a separate live Open3D preview. Editing box bounds or
another cleanup parameter updates a display-only sample after a short debounce;
**Apply as derived** performs the same operation on the complete source cloud.
The result tree shows actual cloud files as children of their source, including
point counts and ordered cleanup history. A cleanup descendant is nested under
its immediate parent instead of being represented by an ambiguous count.
Sessions can receive an operator name before acquisition, and any session or
cloud can later receive or clear a custom display name. Renaming deliberately
changes only JSON metadata, not stable folders/files, source references, or
content hashes.

## CLI usage

Build and verify the latest complete session:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\phase2_pointcloud.py
```

Build a specific session and export PCD:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\phase2_pointcloud.py `
    PYTHON\rotation_scan\sessions\SESSION_NAME `
    --output C:\path\to\flat_cloud.pcd
```

Create a derived box crop:

```powershell
.\.venv\Scripts\python.exe PYTHON\rotation_scan\phase2_pointcloud.py `
    PYTHON\rotation_scan\sessions\SESSION_NAME `
    --crop-min -120 0 -20 --crop-max 80 2400 20
```

## Automated and real-data results

- 20 unit tests pass.
- Synthetic conversion produces exactly one point per valid raw sample and no
  point for invalid zeroes.
- Synthetic PLY and PCD round trips preserve point coordinates and colors.
- Cleanup tests confirm that source arrays are unchanged and history is added.
- The real 5-second session produced 270,662 points; full PLY save and reload
  verification passed.
- The real 120-second rotating session produced 6,492,673 points. Conversion
  took 0.22 seconds, its 97,390,330-byte PLY saved in 0.25 seconds, and complete
  Open3D reload/hash verification passed in 2.70 seconds.
- A real-data box crop produced a derived 266,700-point cloud from 270,662
  points, recorded its operation and parent hash, and reloaded identically.
- The source `raw_scan.npz` content hash was unchanged after cleanup.
- The operator's new 130-second session contains 2,600 requested profiles and
  7,032,545 valid points. Rebuilding, saving, full Open3D reload, and hash
  verification succeeded in an isolated worker process without involving Tk.
- The same worker path successfully performed derived cleanup, import, and PCD
  export with full reload/hash verification.
- On 2026-09-08, three additional complete 130-second scans were replayed
  offline. `straight_holder_pringles`, `straight_holder_pringles_ooc`, and
  `angle_holder_pringles` produced 7,683,859, 7,671,976, and 7,622,631-point
  flat PLY files respectively. All three full Open3D reload checks passed; no
  cleanup or interpolation was applied.

## Operator acceptance

Phase 2 was accepted by the operator on 2026-09-04. The following checks passed:

- the scrollbar is at the right edge and the hierarchy displays correctly;
- raw sessions and point clouds are selectable;
- flat preview, box cropping, live crop preview, cleanup, undo, and saving work;
- cleanup results have understandable parent/history entries;
- the 130-second point-cloud build no longer crashes Tk; and
- pre-scan naming and persistent rename support were implemented afterward and
  covered by the automated suite.

Phase 2 implementation is committed as `582906c` and pushed to `origin/main`.
The durable cross-account handoff is committed as `581e330`.
