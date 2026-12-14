# LJ-X Vendor Python Sample Review

Reviewed on 2026-09-04:

- `sample_ImageAcquisition.py`
- `sample_HowToCallFunctions.py`
- `LJ-X8000A_Communication_Library_Reference_Manual.pdf`

## Confirmed implementation details

The current `rotation_scan.py` agrees with the vendor material on:

- command and high-speed Ethernet configuration;
- retaining the ctypes callback object for the complete session;
- SimpleArray callback arguments and 16-bit height/luminance buffers;
- `dwProfileCount` as the number of profiles accumulated per callback;
- `bySendPosition = 2` for profiles measured after pre-start;
- copying callback-owned memory before returning from the callback;
- accepting data notifications `0` and `0x10000`;
- X conversion from 0.01 um units;
- SimpleArray Z conversion using `(raw - 32768) * ZUnit / 100` um;
- zero as the invalid SimpleArray height value;
- RUNNING setting writes with four-byte values and readback verification; and
- stop, finalize, and command-channel close ordering.

The project implementation additionally preserves every documented profile
header field, uses a thread-safe event instead of a CPU-intensive busy loop,
checks every return code, bounds all waits, and restores temporary settings on
failure paths.

## Phase 1 consequences

- Continuous acquisition must be controller-timed. Configure continuous
  trigger at 20 Hz, start high-speed communication, and receive callbacks;
  Python must not issue profiles using a `sleep()`/`Trigger()` loop.
- `dwProfileCount` should be a moderate streaming chunk size, not necessarily
  the complete scan length, so overlap and safety checks can run between
  callbacks without doing work inside the callback.
- Call `StartMeasure`/`StopMeasure` only when batch measurement is enabled. The
  vendor image sample assumes a batch-configured program; factory program 0 is
  currently batch OFF.
- Timer counts in the profile headers provide 0.1 ms controller timing and
  should be used to validate the actual 20 Hz interval and missing profiles.

## Phase 0 conclusion

The initial two-trigger test returned judgment-standby zeroes because active
program 0 uses time-axis median code 1, which needs three input profiles. The
revised bounded diagnostic warms up the temporal filter and allows an additional
trigger for network packet flushing. On trigger 4, valid height data arrived.

Profiles 2 and 3 each contained the same 2708 valid points. Their common-point
absolute height difference was 0.0047 mm mean, 0.000 mm median, 0.016 mm at the
95th percentile, and 0.056 mm maximum. This validates the wrapper, callback,
conversion, static-profile stability, and lifecycle sufficiently for Phase 1.
