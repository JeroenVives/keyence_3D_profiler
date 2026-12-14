# LJ-X8400 rotation scanner

For a new Codex session, another OpenAI account, or another developer, begin
with [PROJECT_HANDOFF.md](PROJECT_HANDOFF.md). Codex-specific repository rules
are in [AGENTS.md](AGENTS.md), and the read-only environment check is:

```powershell
..\..\.venv\Scripts\python.exe verify_project_setup.py
```

Python acquisition tooling for a KEYENCE LJ-X8400 head connected to an
LJ-X8000A controller. The scanner observes a product on a constant-speed
turntable without an encoder.

Phase 0 is complete: controller communication, head identification, setting
inspection, bounded high-speed acquisition, luminance, height conversion,
callback continuity, and cleanup have been validated against the hardware at
`192.168.0.1`. See [PHASE0_VALIDATION.md](PHASE0_VALIDATION.md) for the evidence
and [PLAN.md](PLAN.md) for the remaining phases.

Phase 1 is complete and has passed 20 Hz hardware, 120-second rotating capture,
repeat-run, cancellation, recovery, GUI, preview, and lossless-reload tests. See
[PHASE1_VALIDATION.md](PHASE1_VALIDATION.md) for the validation record.

Phase 2 flat point-cloud processing and Phase 3 conservative overlap detection
are also complete and operator-accepted. Phase 3 detects a unique revolution,
shows the proposed seam against full height/luminance images, and saves an exact
one-revolution raw slice only after all confidence checks pass. See
[PHASE2_VALIDATION.md](PHASE2_VALIDATION.md) and
[PHASE3_VALIDATION.md](PHASE3_VALIDATION.md).

## Local setup

Use 64-bit Python and install the Python dependencies:

```powershell
python -m pip install -r requirements.txt
```

Download one matching release of the official KEYENCE LJ-X8000A Python
Communication Library and place `LJXAwrap.py` and `LJX8_IF.dll` in
`vendor/ljx/`. These vendor-owned files, the reference manual, and vendor sample
programs are intentionally excluded from this repository. See
[vendor/ljx/README.md](vendor/ljx/README.md).

Run the read-only Phase 0 diagnostic:

```powershell
python rotation_scan.py
```

Run the explicitly requested bounded capture, which temporarily changes only
the RUNNING trigger-mode setting and restores it afterward:

```powershell
python rotation_scan.py --capture --temporary-external-trigger
```

Render a saved capture:

```powershell
python plot_phase0_capture.py
```

Run a dry validation or a controller-timed Phase 1 capture:

```powershell
python phase1_capture.py --frequency 20 --duration 5
python phase1_capture.py --capture --frequency 20 --duration 5
```

Start the operator application or render a saved raw session:

```powershell
python rotation_scan_app.py
python plot_scan_session.py
```

Build a full-resolution Phase 2 flat point cloud from the newest session:

```powershell
python phase2_pointcloud.py
```

Replay Phase 3 overlap detection for a saved session:

```powershell
python phase3_overlap.py sessions\scan_YYYYMMDD_HHMMSS
```

The operator application also provides pre-scan and editable display names,
flat-cloud build, PLY/PCD import, Open3D preview, live cleanup previews, an
explicit derived-cloud history, non-destructive cleanup/undo, and PLY/PCD
export. It also provides configured offline overlap detection, accepted/rejected
result history, exact one-turn trimming, and visual overlap review. See
[PHASE2_VALIDATION.md](PHASE2_VALIDATION.md) for coordinate conventions and the
current validation checklist.

Run the offline tests:

```powershell
python -m unittest discover -s tests -v
```
