"""The hero clip's cut: which camera shows which span of mission elapsed time. Pure Python.

Playback is real time: video frame k shows MET = T0 + k / 30 s, every shot included, so the
video's clock, the HUD's mission time and the simulator's time agree. The clip ends on the last
truth row (the simulator stops 2 s after the vehicle has settled) and then holds that frame,
with the clock stopped, for HOLD_S (the hold is said on screen).
"""

from __future__ import annotations

T0 = 1.0       # [s] MET of the first frame: IDLE (ARMED from 1.01 s), one second before the launch command
HOLD_S = 2.0   # [s] still hold of the last frame (clock stopped)

# (MET start, camera, label). Each shot runs until the next one starts; the last until the end.
SHOTS = [
    (T0, "tele", "ignition and liftoff from LP-1"),
    (7.0, "wide", "climb to 20 m and hover"),
    (15.0, "tele", "divert toward TP-1"),
    (21.0, "wide", "arrival over TP-1"),
    (27.0, "pad", "terminal descent and touchdown on TP-1"),
]

# name: (location [m, world ENU = Blender], lens [mm, 36 mm sensor width], f-stop or None).
# Wide: locked off on the divert line's perpendicular bisector, 80 m out and 12 m up, framing
# LP-1 (0, 0), TP-1 (40, 30) and the whole divert. Tele: a tracking long lens 84 m from the
# divert's midpoint. Pad: 0.55 m above the ground, 22.6 m from TP-1's center.
CAMERAS = {
    "wide": ((68.0, -49.0, 12.0), 32.0, None),
    "tele": ((-38.0, 76.0, 7.0), 135.0, 5.6),
    "pad": ((53.0, 11.5, 0.55), 50.0, 4.0),
}

# The footer's camera captions; test_flight.py checks their numbers against CAMERAS and the pads.
CAMERA_TEXT = {
    "wide": "wide · 32 mm · 80 m from the divert line",
    "tele": "tracking · 135 mm · 84 m",
    "pad": "pad level at TP-1 · 50 mm · 23 m",
}


def shot_at(t: float) -> tuple[str, str]:
    cam, label = SHOTS[0][1], SHOTS[0][2]
    for start, c, lab in SHOTS:
        if t + 1e-9 >= start:
            cam, label = c, lab
    return cam, label
