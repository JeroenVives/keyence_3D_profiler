# keyence_3D_profiler

Python tools for KEYENCE 3D laser profiling.

| Controller | Application | Local KEYENCE files |
| --- | --- | --- |
| LJ-S | `PYTHON/multi_scan_volume.py` | `LJSwrap.py` and `LJS8_IF.dll` in `PYTHON/` on Windows |
| LJ-X8000A with LJ-X8400 | `PYTHON/rotation_scan/rotation_scan_app.py` | The matching LJ-X Python wrapper and `LJX8_IF.dll` in `PYTHON/rotation_scan/vendor/ljx/` |

## Set up a fresh clone on Windows

Install Git and 64-bit Python 3.11 with Tkinter. Clone the repository in PowerShell, then create your own virtual environment.

```powershell
git clone https://github.com/JonasLannoo/keyence_3D_profiler.git
cd keyence_3D_profiler
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m unittest discover -s PYTHON/rotation_scan/tests
```

The tests run without a scanner or the KEYENCE SDK.

## Connect a scanner

Download and extract the KEYENCE Python Communication Library that matches your hardware. Copy the files to the location in the table above, keeping the wrapper and DLL from the same release. The SDK files are local to each clone. [LJ-S downloads](https://www.keyence.eu/support/user/measure/lj-s8000_pc/software/) · [LJ-X downloads](https://www.keyence.eu/support/user/measure/lj-x8000a/software/) · [LJ-X SDK setup](PYTHON/rotation_scan/vendor/ljx/README.md)

From the repository root, run the command for your controller.

```powershell
.\.venv\Scripts\python.exe PYTHON/multi_scan_volume.py
.\.venv\Scripts\python.exe PYTHON/rotation_scan/rotation_scan_app.py
```

The supplied LJ-X calibrations are tied to the original scanner and mounting. For different hardware or a different mounting, use the app's reference-scan calibration workflow. [Rotation scanner guide](PYTHON/rotation_scan/README.md)
