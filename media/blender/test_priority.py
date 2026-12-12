"""priority.py: the priority is lowered, read back, and a failure stops the step. Standard library
only: python3 -m unittest discover -s media/blender -p 'test_*.py'. The Windows calls are tested
with a stand-in kernel32 everywhere, and for real on Windows (skipped elsewhere)."""

from __future__ import annotations

import os
import subprocess
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import priority  # noqa: E402


class FakeKernel32:
    """GetCurrentProcess, SetPriorityClass and GetPriorityClass of a process at Normal."""

    def __init__(self, set_ok=True, takes=True, cls=0x20, becomes=None):
        self.cls, self.set_ok, self.takes, self.calls, self.becomes = cls, set_ok, takes, [], becomes

    def GetCurrentProcess(self):  # noqa: N802
        return -1  # the pseudo-handle

    def SetPriorityClass(self, h, c):  # noqa: N802
        self.calls.append((h, c))
        if self.set_ok and self.takes:
            self.cls = self.becomes or c
        return 1 if self.set_ok else 0

    def GetPriorityClass(self, h):  # noqa: N802
        return self.cls


class Windows(unittest.TestCase):
    def test_lowered_and_read_back(self):
        k = FakeKernel32()
        self.assertEqual(priority.lower_windows(k),
                         {"priority_class": "0x4000", "priority": "below normal", "lowered": True})
        self.assertEqual(k.calls, [(-1, 0x4000)])

    def test_never_raised(self):
        # Already idle or below normal: SetPriorityClass is not called, and the class read is recorded.
        for cls, name in ((0x40, "idle"), (0x4000, "below normal")):
            with self.subTest(name):
                k = FakeKernel32(cls=cls)
                self.assertEqual(priority.lower_windows(k),
                                 {"priority_class": f"{cls:#x}", "priority": name, "lowered": False})
                self.assertEqual(k.calls, [])

    def test_idle_is_accepted_as_a_read_back(self):
        k = FakeKernel32(becomes=0x40)
        self.assertEqual(priority.lower_windows(k)["priority"], "idle")

    def test_kernel32_types_its_calls(self):
        # Runs everywhere (CI is Linux): kernel32() against a stand-in for ctypes.WinDLL. The old
        # untyped calls (no argtypes or restype) fail here.
        import ctypes
        from ctypes import wintypes

        made = {}

        def windll(name, use_last_error=False):
            made.update(name=name, use_last_error=use_last_error)
            fns = {n: types.SimpleNamespace(argtypes=None, restype=ctypes.c_int)
                   for n in ("GetCurrentProcess", "SetPriorityClass", "GetPriorityClass")}
            return types.SimpleNamespace(**fns)

        with mock.patch.object(ctypes, "WinDLL", windll, create=True):
            k = priority.kernel32()
        self.assertEqual(made, {"name": "kernel32", "use_last_error": True})
        self.assertEqual((k.GetCurrentProcess.argtypes, k.GetCurrentProcess.restype), ((), wintypes.HANDLE))
        self.assertEqual((k.SetPriorityClass.argtypes, k.SetPriorityClass.restype),
                         ((wintypes.HANDLE, wintypes.DWORD), wintypes.BOOL))
        self.assertEqual((k.GetPriorityClass.argtypes, k.GetPriorityClass.restype), ((wintypes.HANDLE,), wintypes.DWORD))
        # HANDLE is pointer-sized, so the pseudo-handle -1 is not cut to 32 bits.
        self.assertEqual(ctypes.sizeof(wintypes.HANDLE), ctypes.sizeof(ctypes.c_void_p))

    def test_a_failed_call_stops_with_the_error(self):
        # What the untyped call did on 64-bit Python: SetPriorityClass returned 0, error 6.
        with self.assertRaisesRegex(priority.PriorityError, "SetPriorityClass.*failed, error 6"):
            priority.lower_windows(FakeKernel32(set_ok=False), error=lambda: 6)

    def test_a_class_that_does_not_read_back_stops(self):
        with self.assertRaisesRegex(priority.PriorityError, "reads 0x20"):
            priority.lower_windows(FakeKernel32(takes=False))

    @unittest.skipUnless(sys.platform == "win32", "Windows only")
    def test_the_real_calls_lower_a_child_process(self):
        # In a child, so the test runner keeps its own priority. The child reads its class back
        # itself (lower_windows) and prints it.
        code = "import sys; sys.path.insert(0, sys.argv[1]); import priority; print(priority.lower())"
        r = subprocess.run([sys.executable, "-c", code, str(HERE)], capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("'priority_class': '0x4000'", r.stdout)

    @unittest.skipUnless(sys.platform == "win32", "Windows only")
    def test_the_calls_are_typed(self):
        from ctypes import wintypes

        k = priority.kernel32()
        self.assertIs(k.GetCurrentProcess.restype, wintypes.HANDLE)
        self.assertEqual(k.SetPriorityClass.argtypes, (wintypes.HANDLE, wintypes.DWORD))
        self.assertIs(k.GetPriorityClass.restype, wintypes.DWORD)


class Posix(unittest.TestCase):
    def test_lowered_and_read_back(self):
        state = {"n": 0}

        def nice(inc):
            state["n"] = min(state["n"] + inc, 19)
            return state["n"]

        self.assertEqual(priority.lower_posix(nice), {"nice": 10, "priority": "nice 10", "lowered": True})

    def test_already_at_19_passes(self):
        self.assertEqual(priority.lower_posix(lambda inc: 19)["nice"], 19)

    def test_a_failed_or_ignored_nice_stops(self):
        def refused(inc):
            if inc:
                raise PermissionError("not permitted")
            return 0

        with self.assertRaisesRegex(priority.PriorityError, "nice \\+10 failed"):
            priority.lower_posix(refused)
        with self.assertRaisesRegex(priority.PriorityError, "niceness reads 0"):
            priority.lower_posix(lambda inc: 0)

    @unittest.skipUnless(os.name == "posix", "POSIX only")
    def test_the_real_call_lowers_a_child_process(self):
        code = "import sys; sys.path.insert(0, sys.argv[1]); import priority; print(priority.lower()['nice'])"
        before = os.nice(0)
        r = subprocess.run([sys.executable, "-c", code, str(HERE)], capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(int(r.stdout), min(before + 10, 19))


class Wiring(unittest.TestCase):
    """Each Blender step lowers its priority first, and render.py records what was read back."""

    def test_each_step_calls_it_first(self):
        for name, call in (("build.py", 'scene.below_normal_priority("build.py")'),
                           ("check.py", 'S.below_normal_priority("check.py")'),
                           ("render.py", 'prio = scene.below_normal_priority("render.py")')):
            with self.subTest(name):
                text = (HERE / name).read_text(encoding="utf-8")
                main = text[text.index("def main(argv"):]
                self.assertEqual(main.splitlines()[1].strip(), call)
        scene = (HERE / "scene.py").read_text(encoding="utf-8")
        self.assertIn("got = priority.lower()", scene)
        self.assertIn("**prio})", (HERE / "render.py").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
