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
    (27.0, "pad", "terminal descent and touchdown"),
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


# The fault clips' shorter picture (1920 x 680, compose.py's strip under it): the wide shot's
# 32 mm lens cannot hold both pads and the top of the DIVERT climb at that height (the S7
# flight's nose reaches 0.267 of the focal length above the aim, the pads' near edges 0.193
# below it, against 0.199 either way), so the short picture's wide shot is 24 mm, its lens
# shifted up by 0.035 picture widths: 0.213 below the aim to 0.318 above it. The pad camera's
# lens is shifted down by half of lens_shift_y, which keeps the footpads and the landed nose.
SHORT_PICTURE_H = 680
SHORT_WIDE = (24.0, 0.035)  # lens [mm], shift_y [picture widths]


def lens_shift_y(picture_h: int, full_h: int = 860, width: int = 1920) -> float:
    """The lens shift (in picture widths, Blender's unit with a horizontal sensor fit) that keeps
    a full_h-high picture's bottom edge when the picture is only picture_h high."""
    return -(full_h - picture_h) / 2 / width


def camera_setup(name: str, picture_h: int) -> tuple[float, float]:
    """(lens [mm], shift_y) of a camera for a picture picture_h high."""
    lens = CAMERAS[name][1]
    if picture_h == 860:
        return lens, 0.0
    if picture_h != SHORT_PICTURE_H:
        raise ValueError(f"no framing for a {picture_h} px picture")
    if name == "wide":
        return SHORT_WIDE
    return lens, {"pad": 0.5, "tele": 0.0}[name] * lens_shift_y(picture_h)


def camera_text(name: str, picture_h: int = 860) -> str:
    """CAMERA_TEXT with the lens the picture uses."""
    lens = camera_setup(name, picture_h)[0]
    return CAMERA_TEXT[name].replace(f"{CAMERAS[name][1]:g} mm", f"{lens:g} mm")


def shot_at(t: float) -> tuple[str, str]:
    cam, label = SHOTS[0][1], SHOTS[0][2]
    for start, c, lab in SHOTS:
        if t + 1e-9 >= start:
            cam, label = c, lab
    return cam, label
