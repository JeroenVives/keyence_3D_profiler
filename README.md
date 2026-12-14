# keyence_3D_profiler

Python tools for KEYENCE 3D laser profiling.

| Controller | Application | Local KEYENCE files |
| --- | --- | --- |
| LJ-S | `PYTHON/multi_scan_volume.py` | `LJSwrap.py` and `LJS8_IF.dll` in `PYTHON/` on Windows |
| LJ-X8000A with LJ-X8400 | `PYTHON/rotation_scan/rotation_scan_app.py` | The matching LJ-X Python wrapper and `LJX8_IF.dll` in `PYTHON/rotation_scan/vendor/ljx/` |

Use 64-bit Python 3.11 with Tkinter. From the repository root, install the Python dependencies in your environment.

```powershell
python -m pip install -r PYTHON/rotation_scan/requirements.txt
```

Install the files from the KEYENCE Python Communication Library for your controller. The local SDK files are ignored by Git and need to be installed separately after cloning. See the [LJ-X SDK setup](PYTHON/rotation_scan/vendor/ljx/README.md) for the rotation scanner.

Run the application for your controller from the repository root.

```powershell
python PYTHON/multi_scan_volume.py
python PYTHON/rotation_scan/rotation_scan_app.py
```

See the [rotation scanner guide](PYTHON/rotation_scan/README.md) for its workflow. Its handoff and validation files record the history of the original rotation scanner project.

Run the rotation scanner's offline tests with:

```powershell
python -m unittest discover -s PYTHON/rotation_scan/tests
```
