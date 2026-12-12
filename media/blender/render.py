"""Renders the hero clip's frames and the model stills from build.py's scene (run inside Blender):

  blender -b <scene.blend> --python media/blender/render.py -- clip --out <dir> [--engine CYCLES] [--samples 48]
  blender -b <scene.blend> --python media/blender/render.py -- stills --out <dir> [--samples 512]
  blender -b <scene.blend> --python media/blender/render.py -- frames --cam wide --frames 300,600 --out <dir>

The clip's frames are the 3D picture only (1920 x 860); compose.py adds the title, the HUD and
the source line. Frames already rendered are kept (a rerun resumes), but only complete ones: each
picture is rendered to <name>.part and renamed once complete, and a rerun removes leftover .part
files and renders again any picture that does not end in a PNG's IEND chunk (frameio.py). Blender's
metadata stamps are off (no_metadata: no file path, date, host, frame, camera or scene). What Cycles
still writes is its timing (tEXt cycles.ViewLayer.samples, total_time, render_time,
synchronization_time) and an eXIf with the resolution. Blender runs at below-normal priority
(scene.below_normal_priority, as in build.py and check.py: priority.py), read back and recorded in
render-<cmd>.json; if it cannot be lowered, render.py stops before rendering.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import bpy  # noqa: E402
from mathutils import Vector  # noqa: E402

import cut  # noqa: E402
import frameio  # noqa: E402
import scene  # noqa: E402


def no_metadata(s) -> None:
    """Blender's metadata off: with any use_stamp_* on, it writes text chunks into each PNG (the
    .blend's full path, the date, the host name). Only the files change; the pixels do not (the
    burnt-in stamp, use_stamp, is off as well)."""
    for k in dir(s.render):
        if k.startswith("use_stamp") and isinstance(getattr(s.render, k), bool):
            setattr(s.render, k, False)


def render_to(path: Path) -> float:
    """Render to path's .part, exactly that name (no extension appended), then rename it to path."""
    s = bpy.context.scene
    no_metadata(s)
    s.render.use_file_extension = False
    s.render.filepath = str(frameio.part(path))
    t0 = time.perf_counter()
    bpy.ops.render.render(write_still=True)
    frameio.commit(path)
    return time.perf_counter() - t0


def clip(a) -> dict:
    s = bpy.context.scene
    scene.setup_render(a.engine, a.samples)
    a.out.mkdir(parents=True, exist_ok=True)
    f0 = s.frame_start if a.start is None else a.start
    f1 = s.frame_end if a.end is None else a.end
    times = []
    wanted = [int(x) for x in a.list.split(",")] if a.list else list(range(f0, f1 + 1, a.step))
    todo = set(frameio.resume(a.out, [f"f{f:05d}.png" for f in wanted]))
    for f in wanted:
        out = a.out / f"f{f:05d}.png"
        if out.name not in todo:
            continue
        cam, _ = cut.shot_at(f / 30.0)
        s.camera = bpy.data.objects[f"CAM_{cam}"]
        s.frame_set(f)
        times.append(render_to(out))
        print(f"render.py: frame {f} ({cam}) {times[-1]:.2f} s", flush=True)
    return {"frames": len(times), "seconds": sum(times), "s_per_frame": (sum(times) / len(times)) if times else None}


def frames(a) -> dict:
    s = bpy.context.scene
    scene.setup_render(a.engine, a.samples)
    a.out.mkdir(parents=True, exist_ok=True)
    s.camera = bpy.data.objects[f"CAM_{a.cam}"]
    times = []
    for f in [int(x) for x in a.frames.split(",")]:
        s.frame_set(f)
        times.append(render_to(a.out / f"{a.cam}_{f:05d}.png"))
    return {"frames": len(times), "seconds": sum(times), "s_per_frame": sum(times) / len(times)}


# Stills: (name, frame, camera offset from the vehicle's CoM in world axes, aim offset, lens)
STILLS = [
    ("vehicle-on-pad", 30, (-7.6, -10.2, -1.2), (0.0, 0.0, 0.2), 26.0, 2.8),
    ("engine-and-gimbal", 30, (-1.15, -1.55, -2.55), (0.0, 0.0, -2.35), 32.0, 2.8),
    ("leg-and-footpad", 30, (2.5, -2.65, -2.55), (0.95, -1.0, -2.55), 40.0, 4.0),
    ("in-flight", 360, (-9.5, -13.0, -1.0), (0.0, 0.0, -1.6), 26.0, 5.6),
]


def stills(a) -> dict:
    s = bpy.context.scene
    scene.setup_render("CYCLES", a.samples)
    s.cycles.adaptive_threshold = 0.01
    a.out.mkdir(parents=True, exist_ok=True)
    frameio.resume(a.out, [])  # a killed run's .part files; every still is rendered again
    cam_d = bpy.data.cameras.new("CAM_still")
    cam = bpy.data.objects.new("CAM_still", cam_d)
    s.collection.objects.link(cam)
    cam.rotation_mode = "QUATERNION"
    s.camera = cam
    root = bpy.data.objects["HS_vehicle"]
    times = {}
    for name, f, off, aim, lens, fstop in STILLS:
        if a.only and name not in a.only.split(","):
            continue
        s.frame_set(f)
        com = root.matrix_world.translation.copy()
        cam.location = com + Vector(off)
        cam.rotation_quaternion = (com + Vector(aim) - cam.location).to_track_quat("-Z", "Y")
        cam_d.lens = lens
        cam_d.clip_start = 0.05
        cam_d.dof.use_dof = True
        cam_d.dof.aperture_fstop = fstop
        cam_d.dof.focus_distance = (com + Vector(aim) - cam.location).length
        times[name] = render_to(a.out / f"still-{name}.png")
        print(f"render.py: still {name} {times[name]:.1f} s", flush=True)
    return {"stills": times}


def main(argv: list[str]) -> int:
    prio = scene.below_normal_priority("render.py")
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("clip")
    c.add_argument("--out", type=Path, required=True)
    c.add_argument("--engine", default="CYCLES")
    c.add_argument("--samples", type=int, default=48)
    c.add_argument("--start", type=int)
    c.add_argument("--end", type=int)
    c.add_argument("--step", type=int, default=1)
    c.add_argument("--list", default="", help="comma list of frames instead of --start..--end")
    st = sub.add_parser("stills")
    st.add_argument("--out", type=Path, required=True)
    st.add_argument("--samples", type=int, default=512)
    st.add_argument("--only", default="")
    fr = sub.add_parser("frames")
    fr.add_argument("--out", type=Path, required=True)
    fr.add_argument("--cam", required=True)
    fr.add_argument("--frames", required=True)
    fr.add_argument("--engine", default="CYCLES")
    fr.add_argument("--samples", type=int, default=48)
    a = ap.parse_args(argv)
    a.out = a.out.resolve()
    res = {"clip": clip, "stills": stills, "frames": frames}[a.cmd](a)
    res.update({"engine": getattr(a, "engine", "CYCLES"), "samples": a.samples, "cmd": a.cmd, **prio})
    print("render.py: " + json.dumps(res), flush=True)
    log = a.out / f"render-{a.cmd}.json"
    log.write_text(json.dumps(res, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    sys.exit(main(argv))
