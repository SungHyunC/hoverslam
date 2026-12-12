"""Builds the 3D scene of one flight and saves it as a .blend (run inside Blender):

  blender -b --factory-startup --python media/blender/build.py -- --flight <run dir> --out <scene.blend>

<run dir> is hs_sil.py's seed directory of a flight flown with
--sim-arg=--render-export --sim-arg=<run dir>/sim/render (make_3d.sh does this). Blender frame f
is mission elapsed time f / 30 s; every frame from 0 to the last truth row is keyed.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import bpy  # noqa: E402

import cut  # noqa: E402
import flight as F  # noqa: E402
import rocket  # noqa: E402
import scene  # noqa: E402


def main(argv: list[str]) -> int:
    scene.below_normal_priority("build.py")
    ap = argparse.ArgumentParser()
    ap.add_argument("--flight", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--picture-height", type=int, default=860,
                    help="the 3D picture's height in px (width 1920): 860 for the crosswind clip, 680 for a fault "
                         "clip, whose strip under the picture tells the fault (compose.py)")
    a = ap.parse_args(argv)

    fl = F.load_flight(a.flight)
    veh = F.load_vehicle()
    pads = {p.name: p for p in F.load_pads()}
    bad = F.check_geometry(fl.geometry, veh)
    if bad:
        print("build.py: the run's geometry disagrees with config/vehicle.toml:", *bad, sep="\n  ", file=sys.stderr)
        return 1

    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.name = "hoverslam"
    f_last = int(math.floor(fl.t_end * F.FPS + 1e-9))
    frames = list(range(0, f_last + 1))
    s.frame_start = int(round(cut.T0 * F.FPS))
    s.frame_end = f_last
    s["hs_picture"] = [1920, a.picture_height]
    scene.setup_render("CYCLES", 64)
    scene.build_world()
    scene.build_site(pads)
    rk = rocket.build(veh, fl.geometry["thrust_misalignment_rad"], fl.geometry["com_offset_m"])
    plume = scene.build_plume(rk, veh)
    socks = scene.build_windsocks(pads)
    scene.key_flight(fl, veh, rk, plume, socks, frames)
    events, puffs = scene.build_dust(fl, veh, rk["z_exit_local"], frames, 0, f_last)
    cams = scene.build_cameras(fl, frames, pads, a.picture_height)
    s.camera = cams["wide"]
    s.frame_set(s.frame_start)

    meta = {
        "flight": str(a.flight),
        "frames": [0, f_last],
        "fps": F.FPS,
        "t_end": fl.t_end,
        "dust_events": [[e[0], list(e[1]), e[2]] for e in events],
        "dust_per_event": scene.DUST_PER_EVENT,
        "puffs": len(puffs),
        "z_exit_local": rk["z_exit_local"],
        "visual_only": rocket.VISUAL_ONLY,
    }
    s["hs_meta"] = json.dumps(meta)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(a.out.resolve()), compress=True)
    print(f"build.py: {a.out} ({len(frames)} frames keyed, {len(events)} dust events, {len(puffs)} puffs)")
    return 0


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    rc = main(argv)
    if rc:
        sys.exit(rc)
