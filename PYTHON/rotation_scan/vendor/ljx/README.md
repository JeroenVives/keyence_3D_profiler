# LJ-X8000A SDK files

Place the files from one matching release of KEYENCE's official **Python
Communication Library (Linux/Windows) for LJ-X8000A** in this directory.

The Windows 64-bit run needs at least:

- `LJXAwrap.py` (the supplied release uses this name; some releases may use
  `LJXwrap.py`), plus any Python modules it imports;
- the matching 64-bit `LJX8_IF.dll`; and
- preferably the release's headers, reference manual, and sample acquisition
  script for interface verification.

Do not place `LJSwrap.py` or `LJS8_IF.dll` here. Those belong to the LJ-S API and
are incompatible with the LJ-X8000A controller.

The currently installed pair loads successfully and the DLL reports version
`1.3.0.1`. Do not replace only one of these two files: DLL and wrapper
structure/callback definitions must remain matched.

Official download page:

https://www.keyence.eu/support/user/measure/lj-x8000a/software/

Vendor binaries are not committed as part of this project; follow the KEYENCE
licence terms for local use and redistribution.
