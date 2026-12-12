"""Fidelity check of the built scene against the simulator's logs (run inside Blender):

  blender -b <scene.blend> --python media/blender/check.py -- --flight <run dir> --out <check.json>

It evaluates the scene the way the renderer does (depsgraph, constraints, modifiers) at every
Blender frame and compares it with the logs. media/blender/README.md ("Fidelity check") says which
checks are independent of the code that wrote the keys and which are self-consistency only:

  independent_pose  at frames on a truth row, Blender's pose and nozzle axis against the raw CSV
                    through a Hamilton matrix written here (no flight.py): 1 mm, 0.01 deg
  properness        determinants (vehicle, cameras, pad labels), label normals and reading
                    direction, TP-1's bearing from LP-1 (pads, raw truth, rendered path) against
                    the scenario's target pad, and the pads' left-right order in CAM_wide: what a
                    mirrored or axis-swapped world cannot pass; its controls mirror the built
                    world in x and in y and require a failure
  transforms        pose at every frame against flight.sample (self-consistency) and the nozzle
                    axis against render.csv's thrust_dir: 1 mm, 0.01 deg
  contact           each footpad's lowest vertex vs the simulator's leg tip height, max(0, tip z):
                    within 1 cm at first contact and at rest on both pads, never more than 1 cm
                    below the pad
  dynamics          m a of the rendered CoM path against thrust along the rendered nozzle axis +
                    gravity + logged aero and contact forces, with the same 1/30 s kernel run on
                    the logs as its floor; one-sided controls must fail it; joint mirror controls
                    are reported only (they depend on the flight's drag)
  wind              windsock heading and dust drift vs the logged wind (self-consistency)
  scale             length and tank shell radius vs config/vehicle.toml: 1 mm
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import bpy  # noqa: E402
from mathutils import Quaternion, Vector  # noqa: E402

import cut  # noqa: E402
import flight as F  # noqa: E402
import scene as S  # noqa: E402

G0 = 9.80665
LIMITS = {"position_m": 0.001, "attitude_deg": 0.01, "nozzle_deg": 0.01, "contact_m": 0.01,
          "below_pad_m": 0.01, "dynamics_excess_mps2": 0.005, "control_factor": 5.0, "windsock_deg": 0.5, "dust_drift_deg": 2.0,
          "determinant": 1e-4, "bearing_deg": 0.5, "label_normal_z": 0.999}


def angle_deg(a, b) -> float:
    """Angle between two vectors in double precision (atan2 of |a x b| and a . b)."""
    a = [float(x) for x in a]
    b = [float(x) for x in b]
    cx = a[1] * b[2] - a[2] * b[1]
    cy = a[2] * b[0] - a[0] * b[2]
    cz = a[0] * b[1] - a[1] * b[0]
    return math.degrees(math.atan2(math.sqrt(cx * cx + cy * cy + cz * cz), sum(x * y for x, y in zip(a, b))))


def quat_angle_deg(a, b) -> float:
    """Rotation angle between two attitudes in double precision, sign-independent."""
    a = F.q_norm(tuple(float(x) for x in a))
    b = F.q_norm(tuple(float(x) for x in b))
    d = F.q_mul(F.q_conj(a), b)
    return math.degrees(2 * math.atan2(math.sqrt(d[1] ** 2 + d[2] ** 2 + d[3] ** 2), abs(d[0])))


def lowest_z(ob, dg) -> float:
    ev = ob.evaluated_get(dg)
    me = ev.to_mesh()
    mw = ev.matrix_world
    z = min((mw @ v.co).z for v in me.vertices)
    ev.to_mesh_clear()
    return z


# ---------------------------------------------------------------- independent of flight.py

def hamilton_matrix(w, x, y, z):
    """Body-to-world rotation of a Hamilton unit quaternion (w, x, y, z), written out here so the
    check does not use flight.py's resampling or quaternion code."""
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def raw_rows(path: Path) -> list[dict]:
    with path.open(newline="") as fh:
        return list(csv.DictReader(fh))


def independent_pose(run: Path, s, root, eng) -> dict:
    """At every video frame that falls exactly on a truth row (frame f = MET f/30 s; rows are
    0.01 s apart, so f % 3 == 0), Blender's evaluated pose against the raw CSV row: position,
    the three body axes through hamilton_matrix, and the nozzle axis against render.csv's
    thrust_dir rotated by the same matrix. No interpolation, no flight.py."""
    truth = raw_rows(run / "sim" / "truth.csv")
    render = raw_rows(run / "sim" / "render" / "render.csv")
    by_t = {round(float(r["met_s"]) * 100): k for k, r in enumerate(truth)}
    f_last = json.loads(s["hs_meta"])["frames"][1]
    pos = ax = noz = 0.0
    n = 0
    dets = []
    for f in range(0, f_last + 1, 3):
        k = by_t.get(f * 10 // 3)
        if k is None:
            continue
        tr, rr = truth[k], render[k]
        if tr["tick"] != rr["tick"]:
            raise ValueError(f"row {k}: truth tick {tr['tick']} != render tick {rr['tick']}")
        s.frame_set(f)
        R = hamilton_matrix(*(float(tr[c]) for c in ("q_w", "q_x", "q_y", "q_z")))
        mw = root.matrix_world
        p = [float(tr[c]) for c in ("pos_x_m", "pos_y_m", "pos_z_m")]
        pos = max(pos, math.sqrt(sum((float(mw.translation[i]) - p[i]) ** 2 for i in range(3))))
        m3 = mw.to_3x3()
        dets.append(float(m3.determinant()))
        for j in range(3):  # body axis j in the world: column j of R
            want = [R[i][j] for i in range(3)]
            got = [float(m3[i][j]) for i in range(3)]
            ax = max(ax, angle_deg(got, want))
        d = [float(rr[c]) for c in ("thrust_dir_x", "thrust_dir_y", "thrust_dir_z")]
        want = [sum(R[i][j] * d[j] for j in range(3)) for i in range(3)]
        e3 = eng.matrix_world.to_3x3()
        noz = max(noz, angle_deg([float(e3[i][2]) for i in range(3)], want))
        n += 1
    return {"frames_on_truth_rows": n, "max_position_err_m": pos, "max_axis_err_deg": ax,
            "max_nozzle_err_deg": noz, "vehicle_det_min": min(dets), "vehicle_det_max": max(dets)}


def bearing_deg(a, b) -> float:
    """Compass bearing (degrees clockwise from north) from a to b, both (east, north, ...)."""
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360


SCENARIO = "sim/scenarios/precision_crosswind.toml"  # the flight's scenario (--scenario): its target pad


def properness(run: Path, s, root, frames) -> dict:
    """Assertions a mirrored or axis-swapped world cannot pass (any mirror flips a determinant,
    a bearing or the left/right order of two pads in a fixed camera)."""
    from bpy_extras.object_utils import world_to_camera_view
    root_dir = HERE.parents[1]
    site = tomllib.loads((root_dir / "config" / "site.toml").read_text())
    scen = tomllib.loads((root_dir / SCENARIO).read_text())
    pads = {p["id"]: p for p in site["pad"]}
    lp = pads[site["site"]["launch_pad_id"]]
    tp = pads[scen["mission"]["target_pad_id"]]
    want_bearing = bearing_deg(lp["position_m"], tp["position_m"])
    out = {"scenario_target": tp["name"], "bearing_lp_to_target_deg": want_bearing}
    A = {}

    # 1. Determinants: the vehicle at every frame, and every camera.
    dets = []
    for f in frames:
        s.frame_set(f)
        dets.append(float(root.matrix_world.to_3x3().determinant()))
    out["vehicle_det_min"], out["vehicle_det_max"] = min(dets), max(dets)
    A["vehicle matrix determinant +1 at every frame"] = all(abs(d - 1) < LIMITS["determinant"] for d in dets)
    cams = {o.name: float(o.matrix_world.to_3x3().determinant()) for o in bpy.data.objects if o.type == "CAMERA"}
    out["camera_dets"] = cams
    A["camera matrix determinants +1"] = all(abs(d - 1) < LIMITS["determinant"] for d in cams.values())

    # 2. Bearings: the pads in Blender, and the flight (raw truth, first to last row, and the
    #    rendered vehicle) against the scenario's target in site.toml.
    s.frame_set(frames[0])
    pl = bpy.data.objects[f"HS_pad_{lp['name']}"].matrix_world.translation
    pt = bpy.data.objects[f"HS_pad_{tp['name']}"].matrix_world.translation
    truth = raw_rows(run / "sim" / "truth.csv")
    t0, t1 = truth[0], truth[-1]
    r0 = root.matrix_world.translation.copy()
    s.frame_set(frames[-1])
    r1 = root.matrix_world.translation.copy()
    b = {
        "blender pads": bearing_deg(pl, pt),
        "raw truth, first to last row": bearing_deg([float(t0["pos_x_m"]), float(t0["pos_y_m"])],
                                                    [float(t1["pos_x_m"]), float(t1["pos_y_m"])]),
        "rendered vehicle, first to last frame": bearing_deg(r0, r1),
    }
    out["bearings_deg"] = b
    for k, v in b.items():
        A[f"bearing of {tp['name']} from {lp['name']}: {k}"] = abs((v - want_bearing + 180) % 360 - 180) < LIMITS["bearing_deg"]

    # 3. Pad labels: determinant +1, faces up (+Z), and reading along the divert (+X of the text
    #    = the unit vector from LP-1 to TP-1), so a label cannot be mirrored.
    dx = tp["position_m"][0] - lp["position_m"][0]
    dy = tp["position_m"][1] - lp["position_m"][1]
    u = Vector((dx, dy, 0)).normalized()
    dg = bpy.context.evaluated_depsgraph_get()
    labels = {}
    for p in (lp, tp):
        ob = bpy.data.objects[f"HS_pad_{p['name']}_name"]
        m = ob.matrix_world
        ev = ob.evaluated_get(dg)
        me = ev.to_mesh()
        nz = [(m.to_3x3() @ poly.normal).normalized().z for poly in me.polygons]
        ev.to_mesh_clear()
        x_axis = (m.to_3x3() @ Vector((1, 0, 0))).normalized()
        labels[p["name"]] = {"det": float(m.to_3x3().determinant()), "min_face_normal_z": min(nz),
                             "text_x_dot_divert": float(x_axis.dot(u))}
        A[f"label {p['name']} determinant +1"] = abs(labels[p["name"]]["det"] - 1) < LIMITS["determinant"]
        A[f"label {p['name']} faces +Z"] = min(nz) > LIMITS["label_normal_z"]
        A[f"label {p['name']} reads along the divert"] = x_axis.dot(u) > 0.999
    out["labels"] = labels

    # 4. CAM_wide: TP-1 left or right of LP-1 in the picture, against the side a right-handed
    #    camera at cut.CAMERAS["wide"] looking at the divert's midpoint must see it on.
    cam = bpy.data.objects["CAM_wide"]
    c = cut.CAMERAS["wide"][0]
    mid = [(lp["position_m"][i] + tp["position_m"][i]) / 2 for i in range(2)]
    fwd = (mid[0] - c[0], mid[1] - c[1])
    right = (fwd[1], -fwd[0])  # fwd x up, with up = +z, in a right-handed frame
    want_right = right[0] * dx + right[1] * dy > 0
    x_lp = world_to_camera_view(s, cam, Vector(lp["position_m"])).x
    x_tp = world_to_camera_view(s, cam, Vector(tp["position_m"])).x
    out["cam_wide_x"] = {lp["name"]: float(x_lp), tp["name"]: float(x_tp), "target_right_expected": want_right}
    A[f"CAM_wide shows {tp['name']} on the expected side of {lp['name']}"] = (x_tp > x_lp) == want_right
    out["assertions"] = A
    return out


def properness_controls(run: Path, s, root, frames) -> dict:
    """The properness block's own controls: the whole world mirrored in x, then in y (every
    top-level object parented for the moment to an empty with scale -1 on that axis), must fail
    at least one assertion. The scene is restored afterwards."""
    out = {}
    tops = [o for o in s.objects if o.parent is None]
    for axis, sc in (("x", (-1, 1, 1)), ("y", (1, -1, 1))):
        m = bpy.data.objects.new("HS_check_mirror", None)
        s.collection.objects.link(m)
        m.scale = sc
        for o in tops:
            o.parent = m
        bpy.context.view_layer.update()
        res = properness(run, s, root, frames[::10])
        out[f"world mirrored in {axis}"] = sorted(k for k, v in res["assertions"].items() if not v)
        for o in tops:
            o.parent = None
        bpy.data.objects.remove(m)
        bpy.context.view_layer.update()
    return out


def main(argv: list[str]) -> int:
    S.below_normal_priority("check.py")
    ap = argparse.ArgumentParser()
    ap.add_argument("--flight", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--scenario", default=SCENARIO, help="the flight's scenario, relative to the repository")
    a = ap.parse_args(argv)
    globals()["SCENARIO"] = a.scenario  # properness() reads it
    fl = F.load_flight(a.flight)
    s = bpy.context.scene
    meta = json.loads(s["hs_meta"])
    f_last = meta["frames"][1]
    frames = list(range(0, f_last + 1))
    root = bpy.data.objects["HS_vehicle"]
    eng = bpy.data.objects["HS_engine"]
    pads = sorted([o for o in bpy.data.objects if o.name.startswith("HS_footpad_")], key=lambda o: o.name)
    socks = [o for o in bpy.data.objects if o.name.startswith("HS_windsock_") and o.type == "EMPTY"]
    geom = fl.geometry
    legs = [Vector(l) for l in geom["leg_contact_body_m"]]

    pos_err = att_err = noz_err = 0.0
    sock_err = 0.0
    contact = []          # per frame: [(rendered lowest z, simulator tip height)] per leg
    below = 0.0
    P, N, samples = [], [], []
    for f in frames:
        s.frame_set(f)
        dg = bpy.context.evaluated_depsgraph_get()
        t = f / F.FPS
        smp = F.sample(fl, t)
        samples.append(smp)
        mw = root.matrix_world
        p = mw.translation.copy()
        q = mw.to_quaternion()
        pos_err = max(pos_err, math.sqrt(sum((float(p[i]) - smp.pos[i]) ** 2 for i in range(3))))
        att_err = max(att_err, quat_angle_deg(q, smp.quat))
        n = (eng.matrix_world.to_3x3() @ Vector((0, 0, 1))).normalized()
        i, u = F.bracket(fl.t, t)
        d_body = Vector([F.lerp_col(fl.render[c], i, u) for c in ("thrust_dir_x", "thrust_dir_y", "thrust_dir_z")])
        noz_err = max(noz_err, angle_deg(n, F.q_rotate(smp.quat, d_body)))
        P.append(p)
        N.append(n)
        row = []
        for k, pad in enumerate(pads):
            z = lowest_z(pad, dg)
            tip = Vector(smp.pos) + Quaternion(smp.quat) @ legs[k]
            row.append((z, max(0.0, tip.z)))
            below = min(below, z)
        contact.append(row)
        for sk in socks:
            x = sk.matrix_world.to_3x3() @ Vector((1, 0, 0))
            hd = math.degrees(math.atan2(x.y, x.x))
            want = math.degrees(math.atan2(smp.wind[1], smp.wind[0]))
            sock_err = max(sock_err, abs((hd - want + 180) % 360 - 180))

    # Contact at first contact and at rest.
    t_c = F.first_contact_time(fl)
    f_c = int(round(t_c * F.FPS))
    contact_err = lambda f: max(abs(z - tip) for z, tip in contact[f])  # noqa: E731
    lift = F.liftoff_time(fl)
    rest_lp = [f for f in frames if f / F.FPS < lift - 0.5]
    rest_tp = [f for f in frames if f / F.FPS > t_c + 1.5]
    res_contact = {
        "first_contact_met_s": t_c, "first_contact_frame": f_c,
        "first_contact_lowest_z_m": [round(z, 5) for z, _ in contact[f_c]],
        "first_contact_sim_tip_z_m": [round(tip, 5) for _, tip in contact[f_c]],
        "first_contact_max_err_m": contact_err(f_c),
        "rest_lp1_max_err_m": max(contact_err(f) for f in rest_lp),
        "rest_tp1_max_err_m": max(contact_err(f) for f in rest_tp),
        "rest_tp1_lowest_z_m": [round(z, 5) for z, _ in contact[rest_tp[-1]]],
        "all_frames_max_err_m": max(contact_err(f) for f in frames),
        "lowest_below_pad_m": -below,
    }

    # Dynamics: m * (second difference of rendered positions) vs the force model on the
    # rendered nozzle axis, both seen through the same 1/30 s triangle kernel.
    h = 1.0 / F.FPS

    def model(k, Nk):
        smp = samples[k]
        nk = Nk[k]
        thrust = nk * smp.thrust_n
        return (thrust + Vector(smp.aero_n) + Vector(smp.contact_n)) / smp.mass_kg - Vector((0, 0, G0))

    def residuals(Pk, Nk):
        out = []
        for k in range(1, len(frames) - 1):
            # Skip frames whose kernel straddles a change in leg contact (the 1 kHz contact
            # force is not linear across 1/30 s), and the engine's ignition transient.
            nc = [samples[j].legs_in_contact for j in (k - 1, k, k + 1)]
            if len(set(nc)) > 1 or nc[1] > 0:
                continue
            acc = (Pk[k + 1] - 2 * Pk[k] + Pk[k - 1]) / (h * h)
            m = (model(k - 1, Nk) + 4 * model(k, Nk) + model(k + 1, Nk)) / 6
            out.append((acc - m).length)
        return out

    def stats(r):
        return {"n": len(r), "rms_mps2": math.sqrt(sum(x * x for x in r) / len(r)), "max_mps2": max(r)}

    nominal = stats(residuals(P, N))
    # The method's own floor: the same kernel on the logs themselves (double precision truth
    # positions, logged thrust line). The render may add at most LIMITS["dynamics_excess_mps2"].
    dirs = []
    for smp in samples:
        i, u = F.bracket(fl.t, smp.t)
        d = [F.lerp_col(fl.render[c], i, u) for c in ("thrust_dir_x", "thrust_dir_y", "thrust_dir_z")]
        dirs.append(Vector(F.q_rotate(smp.quat, d)))
    floor = stats(residuals([Vector(smp.pos) for smp in samples], dirs))
    mirror_x = lambda v: Vector((-v.x, v.y, v.z))  # noqa: E731
    swap_xy = lambda v: Vector((v.y, v.x, v.z))  # noqa: E731
    mirror_y = lambda v: Vector((v.x, -v.y, v.z))  # noqa: E731
    controls = {
        "positions mirrored in x": stats(residuals([mirror_x(p) for p in P], N)),
        "positions with x and y swapped": stats(residuals([swap_xy(p) for p in P], N)),
        "nozzle axis mirrored in x": stats(residuals(P, [mirror_x(n) for n in N])),
        "attitude conjugated (world-to-body)": stats(residuals(
            P, [Quaternion(smp.quat).conjugated() @ (Quaternion(smp.quat).conjugated() @ n) for smp, n in
                zip(samples, N)])),
    }
    # A consistent convention error mirrors the path and the nozzle together; only the logged aero
    # force stays unmirrored, so how far these rise above the floor depends on the flight's drag.
    # They are reported, not relied on: properness below is what a mirror cannot pass.
    joint = {
        "path and nozzle mirrored in x": stats(residuals([mirror_x(p) for p in P], [mirror_x(n) for n in N])),
        "path and nozzle mirrored in y": stats(residuals([mirror_y(p) for p in P], [mirror_y(n) for n in N])),
        "path and nozzle with x and y swapped": stats(residuals([swap_xy(p) for p in P], [swap_xy(n) for n in N])),
    }
    for c in joint.values():
        c["excess_mps2"] = c["rms_mps2"] - floor["rms_mps2"]
        c["separated"] = c["excess_mps2"] > LIMITS["dynamics_excess_mps2"]
    # Typical size of the lateral specific force, for scale.
    lat = [math.hypot((N[k] * samples[k].thrust_n / samples[k].mass_kg).x, (N[k] * samples[k].thrust_n / samples[k].mass_kg).y)
           for k in range(len(frames)) if samples[k].legs_in_contact == 0 and samples[k].thrust_n > 0]

    # Dust: centroid drift of each event's puffs vs the logged wind integral.
    dust_err = 0.0
    dust_n = 0
    per = meta["dust_per_event"]
    life_f = int(S.DUST_LIFE_S * F.FPS)
    for e_i, (fb, center, strength) in enumerate(meta["dust_events"]):
        obs = [bpy.data.objects[f"HS_dust_{e_i:03d}_{j}"] for j in range(per)]
        for k in (life_f // 2, life_f):
            f = fb + k
            if f > f_last:
                continue
            s.frame_set(f)
            c = sum((o.matrix_world.translation for o in obs), Vector()) / per
            drift = Vector((c.x - center[0], c.y - center[1], 0))
            want = S.wind_integral(fl, fb / F.FPS, f / F.FPS)
            if want.length > 0.5:
                dust_err = max(dust_err, angle_deg(drift, want))
                dust_n += 1

    independent = independent_pose(a.flight, s, root, eng)
    proper = properness(a.flight, s, root, frames)
    proper["mirror_controls_failed_assertions"] = properness_controls(a.flight, s, root, frames)

    # Scale, from the evaluated model.
    s.frame_set(0)
    dg = bpy.context.evaluated_depsgraph_get()
    st = bpy.data.objects["HS_structure"]
    inv = st.matrix_world.inverted()
    zs = []
    for ob in st.children_recursive:
        if ob.type == "MESH" and not ob.name.startswith(("HS_footpad", "HS_piston", "HS_leg_switch")):
            ev = ob.evaluated_get(dg)
            me = ev.to_mesh()
            zs += [(inv @ (ev.matrix_world @ v.co)) for v in me.vertices]
            ev.to_mesh_clear()
    veh = F.load_vehicle()
    tip = max(v.z for v in zs)
    shell = []  # the tank shells alone (seams, lines and raceway stand proud of them)
    for name in ("HS_lox_tank", "HS_fuel_tank"):
        ev = bpy.data.objects[name].evaluated_get(dg)
        me = ev.to_mesh()
        shell += [math.hypot(*(inv @ (ev.matrix_world @ v.co)).xy) for v in me.vertices]
        ev.to_mesh_clear()
    scale = {"nose_tip_z_m": tip, "vehicle_length_m": tip - (-veh.com_height_m), "length_config_m": veh.length_m,
             "tank_radius_max_m": max(shell), "tank_radius_min_m": min(shell), "radius_config_m": veh.diameter_m / 2}

    res = {
        "frames": len(frames), "fps": F.FPS,
        "transforms": {"max_position_err_m": pos_err, "max_attitude_err_deg": att_err,
                       "max_nozzle_axis_err_deg": noz_err},
        "contact": res_contact,
        "independent_pose": independent,
        "properness": proper,
        "dynamics": {"rendered": nominal, "floor_from_logs": floor, "controls": controls,
                     "joint_mirror_controls_reported_only": joint,
                     "lateral_thrust_accel_rms_mps2": math.sqrt(sum(x * x for x in lat) / len(lat))},
        "wind": {"max_windsock_heading_err_deg": sock_err, "max_dust_drift_heading_err_deg": dust_err,
                 "dust_checks": dust_n},
        "scale": scale,
        "limits": LIMITS,
    }
    fails = []
    if pos_err > LIMITS["position_m"]:
        fails.append("position")
    if att_err > LIMITS["attitude_deg"]:
        fails.append("attitude")
    if noz_err > LIMITS["nozzle_deg"]:
        fails.append("nozzle axis")
    for k in ("first_contact_max_err_m", "rest_lp1_max_err_m", "rest_tp1_max_err_m"):
        if res_contact[k] > LIMITS["contact_m"]:
            fails.append(k)
    if res_contact["lowest_below_pad_m"] > LIMITS["below_pad_m"]:
        fails.append("footpad below the pad")
    if nominal["rms_mps2"] > floor["rms_mps2"] + LIMITS["dynamics_excess_mps2"]:
        fails.append("dynamics")
    for name, c in controls.items():
        if c["rms_mps2"] < LIMITS["control_factor"] * nominal["rms_mps2"]:
            fails.append(f"dynamics control not caught: {name}")
    if independent["max_position_err_m"] > LIMITS["position_m"]:
        fails.append("independent position")
    if independent["max_axis_err_deg"] > LIMITS["attitude_deg"]:
        fails.append("independent attitude")
    if independent["max_nozzle_err_deg"] > LIMITS["nozzle_deg"]:
        fails.append("independent nozzle axis")
    fails += [f"properness: {k}" for k, v in proper["assertions"].items() if not v]
    fails += [f"properness control not caught: {k}" for k, v in proper["mirror_controls_failed_assertions"].items()
              if not v]
    if sock_err > LIMITS["windsock_deg"]:
        fails.append("windsock")
    if dust_err > LIMITS["dust_drift_deg"]:
        fails.append("dust drift")
    if abs(scale["vehicle_length_m"] - veh.length_m) > 0.001:
        fails.append("vehicle length")
    if max(abs(scale[k] - veh.diameter_m / 2) for k in ("tank_radius_max_m", "tank_radius_min_m")) > 0.001:
        fails.append("tank radius")  # the lathe's vertices lie on the simulator's radius
    res["fails"] = fails
    res["pass"] = not fails
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(res, indent=2) + "\n")
    print(json.dumps(res, indent=2))
    return 0 if not fails else 1


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    sys.exit(main(argv))
