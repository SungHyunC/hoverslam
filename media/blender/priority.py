"""Lowers the running process's priority, because the PC is shared, and reads back the priority it
really has. build.py, check.py and render.py call lower() first (through
scene.below_normal_priority). Standard library only, so the tests run without Blender.

- Windows: SetPriorityClass(GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS), with the calls
  typed. Untyped, ctypes passes GetCurrentProcess()'s pseudo-handle (-1) cut to a 32-bit int. On
  64-bit Python the call then fails with error 6 (invalid handle), and the process stays at Normal.
  The class is read back with GetPriorityClass.
- Elsewhere: nice +10, read back with os.nice(0).

A failed call, or a read-back that is not lower than normal, raises PriorityError: the step stops
before any work, so a run never goes on at normal priority unnoticed. lower() returns what was
read back; render.py records it in render-<cmd>.json, and each script prints it."""

from __future__ import annotations

import os
import sys

BELOW_NORMAL_PRIORITY_CLASS = 0x4000
CLASS_NAMES = {0x40: "idle", 0x4000: "below normal", 0x20: "normal", 0x8000: "above normal", 0x80: "high",
               0x100: "realtime"}
NICE = 10


class PriorityError(RuntimeError):
    pass


def kernel32():
    """kernel32 with the three calls typed (HANDLE is a pointer, DWORD 32 bits, BOOL an int)."""
    import ctypes
    from ctypes import wintypes

    k = ctypes.WinDLL("kernel32", use_last_error=True)
    k.GetCurrentProcess.argtypes = ()
    k.GetCurrentProcess.restype = wintypes.HANDLE
    k.SetPriorityClass.argtypes = (wintypes.HANDLE, wintypes.DWORD)
    k.SetPriorityClass.restype = wintypes.BOOL
    k.GetPriorityClass.argtypes = (wintypes.HANDLE,)
    k.GetPriorityClass.restype = wintypes.DWORD
    return k


def last_error() -> int:
    import ctypes

    return ctypes.get_last_error()


def lower_windows(k=None, error=last_error) -> dict:
    k = k or kernel32()
    h = k.GetCurrentProcess()
    if not k.SetPriorityClass(h, BELOW_NORMAL_PRIORITY_CLASS):
        raise PriorityError(f"priority: SetPriorityClass(below normal) failed, error {error()}; "
                            "the process is still at its old priority")
    got = k.GetPriorityClass(h)
    if got != BELOW_NORMAL_PRIORITY_CLASS:
        raise PriorityError(f"priority: the process's class reads {got:#x} after SetPriorityClass, not "
                            f"{BELOW_NORMAL_PRIORITY_CLASS:#x} (below normal)")
    return {"priority_class": f"{got:#x}", "priority": CLASS_NAMES[got]}


def lower_posix(nice=None) -> dict:
    nice = nice or os.nice
    try:
        before = nice(0)
        after = nice(NICE)
    except OSError as e:
        raise PriorityError(f"priority: nice +{NICE} failed: {e}") from e
    if after < min(before + NICE, 19):
        raise PriorityError(f"priority: niceness reads {after} after nice +{NICE} (it was {before})")
    return {"nice": after, "priority": f"nice {after}"}


def lower() -> dict:
    """Lowers this process's priority; what it reads back (PriorityError if it is not lower)."""
    return lower_windows() if sys.platform == "win32" else lower_posix()
