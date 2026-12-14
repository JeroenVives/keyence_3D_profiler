# Phase 3 validation - offline overlap detection

Status: **accepted on 2026-09-04**.

Phase 3 is deliberately offline. It reads an immutable Phase 1 `raw_scan.npz`,
finds a candidate period from the printed luminance image, verifies the match
against full-resolution luminance, height, and validity data, and creates a
derived one-revolution slice only when every confidence check passes.

## Safety and output contract

- No controller connection or setting write occurs.
- Source `raw_scan.npz` and `metadata.json` are never modified.
- A rejected or incomplete scan produces diagnostics but no one-revolution
  artifact.
- An accepted scan produces `one_revolution.npz` with exactly one detected
  period and provenance in `one_revolution_metadata.json`.
- The full candidate score curve and the downsampled signatures are retained in
  `overlap_diagnostics.npz`; `overlap_review.png` is the human-readable check.
- The review's distance curve is the binned median absolute height difference
  in millimetres (lower is better), not the often-misleading correlation of
  temporal height derivatives. It marks the luminance-selected candidate, the
  independently best distance lag, and the existing full-resolution median-
  error limit. The header reports binned distance contrast plus full-resolution
  median and P95 errors. The legacy height-gradient correlation remains in the
  diagnostic NPZ for analysis but is no longer the displayed distance signal.
- A provenance-linked flat or cleaned flat cloud may supply an inclusion mask.
  Cloud coordinates are mapped back to exact raw profile/X samples and checked
  against the raw Z values and content hash. Correlations still use raw height
  and luminance, not quantized cloud colors or coordinates.
- With a cleaned-cloud mask, `one_revolution.npz` remains an exact raw slice.
  Removed cloud samples are not erased from it; the applied boolean mask and
  cleanup provenance are stored separately in `overlap_diagnostics.npz` and
  `overlap_result.json` (schema 2).

## Offline command

From `PYTHON/rotation_scan`, using the project Python environment:

```powershell
python phase3_overlap.py sessions/scan_20260904_142450
```

The defaults search 115-125 seconds at the frequency recorded in session
metadata. Output is placed in a new `phase3_overlap` directory below the source
session; repeated runs receive a numeric suffix and do not overwrite results.

## Acceptance checks

1. The three stable 130-second cylinder recordings are accepted at 2,458
   profiles / 122.90 seconds. Their primary correlation values are 0.905,
   0.841, and 0.589; all three have peak margins above 0.53.
2. The unstable/low-validity recording `scan_20260904_150918` is rejected rather
   than assigned a false period: primary correlation 0.349 and peak margin
   0.063 both fail conservatively.
3. Inspect each `overlap_review.png`. The first two panels show the full
   luminance and height images with the reference window, proposed repeat, ROI,
   and retained revolution marked. The next two panels place the two luminance
   windows side by side. An accepted recording must also show one sharp,
   clearly separated luminance-gradient peak in the bottom panel. Every
   adjacent verification window must independently pass either its temporal
   luminance-gradient check or the direct raw luminance + valid-mask + median
   height checks. The review header reports both counts.
4. For an accepted result, load `one_revolution.npz` and confirm its first axis
   contains exactly 2,458 profiles.
5. Confirm the source session's `raw_content_sha256` still validates after the
   run.

Automated tests cover a noisy periodic scan with missing pixels and X shift, a
weak-gradient window rescued by direct raw evidence, non-periodic data, an
incomplete turn, a repeated/symmetric ambiguous pattern, absence of luminance,
exact trimming, and source immutability.

### Additional alignment replays (2026-09-08)

Three new 130-second validation scans were all accepted conservatively:

| Scan name | Period | Primary correlation | Peak margin | Detailed luminance correlation | Height median error |
| --- | ---: | ---: | ---: | ---: | ---: |
| `straight_holder_pringles` | 2,461 profiles / 123.05 s | 0.826 | 0.666 | 0.970 | 0.064 mm |
| `straight_holder_pringles_ooc` | 2,460 profiles / 123.00 s | 0.765 | 0.649 | 0.954 | 0.016 mm |
| `angle_holder_pringles` | 2,460 profiles / 123.00 s | 0.815 | 0.445 | 0.992 | 0.032 mm |

Each accepted output contains an exact, source-hash-linked one-revolution
artifact. The nearly identical periods provide useful new evidence for a
nominal turntable period of about 123.0 seconds.

## Application workflow

1. Start `rotation_scan_app.py` and select a complete raw session.
2. Choose **Detect overlap...** in the Raw action row.
3. Keep 115-125 seconds for the current turntable. Leave automatic ROI enabled
   initially; manual ROI uses zero-based X pixel indices with an exclusive stop.
4. The detection runs in a separate process. Its review image opens
   automatically and an Accepted or Rejected overlap node appears below the
   session.
5. Select that node and choose **Review overlap** to reopen the image.
6. Confirm rejected nodes never contain `one_revolution.npz`; accepted nodes do.

To use cleanup as the overlap selection, select a local flat or cleaned-flat
cloud underneath its raw session and choose **Detect overlap using cloud...**
in the Cloud action row. The dialog and review explicitly name the cloud mask.
Imported clouds and rotational 3D clouds are rejected because they cannot be
mapped safely to authoritative raw profile/pixel samples.

### Cleaned-cloud integration replay (2026-09-09)

The one-step box-cropped `croissant2` cloud from `scan_20260909_145425` was
successfully mapped back to 5,603,446 exact raw samples. The cleaned selection
improved the proposed 122.88-second match from a raw unique-change score of
0.237 to 0.531, full-resolution luminance correlation from 0.745 to 0.952, and
height median error from 0.384 mm to 0.056 mm. An initial implementation still
rejected it because the first of four local luminance-*gradient* scores was
0.342 against a 0.400 threshold. Direct inspection showed that same window had
0.954 raw luminance correlation, 1.000 valid-mask IoU, 0.040 mm median height
error, and 18,719 common points. This was a false rejection caused by weak
local temporal texture, not a poor overlap.

The refined check accepts a local window through either strong gradient
evidence or the existing strict direct raw checks. Global unique-change score,
competing-peak margin, period agreement between windows, and the complete-
window checks remain mandatory. Replaying the same immutable scan and mask now
accepts 6,144 profiles / 122.88 seconds: three of four windows pass the gradient
test and all four pass direct raw colour + distance + validity verification.

### Distance-diagnostic correction (2026-09-09)

The previous orange curve was a temporal derivative correlation. It can be
near zero for slowly varying or nearly cylindrical geometry even when the
absolute height profiles repeat precisely, so its label/presentation was
misleading. Recorded-data checks confirmed the implementation distinction:
for example, `Ref_weight_2kg` had height-gradient correlation -0.052 but direct
full-resolution height correlation 0.986 and median error 0.016 mm.

The replacement physical-distance curve makes the repeated geometry explicit.
For accepted `croissant2_angled`, the luminance-selected period and lowest
distance-error period both equal 6,145 profiles. Its binned candidate error is
0.035 mm versus a 5.523 mm median across the search range (155.9x contrast),
and its full-resolution errors are 0.040 mm median and 0.184 mm P95. The
distance plot itself is only a diagnostic correction. The related local-
window decision was subsequently refined as documented above; its numerical
thresholds were not relaxed.

## Operator acceptance

The operator reviewed the accepted and rejected visual diagnostics, confirmed
that the profile/luminance presentation and possible-overlap location are
intuitive, and confirmed that the integrated application workflow looks good.
Phase 3 is accepted for commit and push.
