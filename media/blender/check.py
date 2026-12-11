"""Fidelity check of the built scene against the simulator's logs (run inside Blender):

  blender -b <scene.blend> --python media/blender/check.py -- --flight <run dir> --out <check.json>

It evaluates the scene the way the renderer does (depsgraph, constraints, modifiers) at every
frame of the flight and compares with the logs, independently of the keys build.py wrote:

  transforms  HS_vehicle's world position and attitude vs truth resampled to the frame time:
              at most 1 mm and 0.01 deg
  nozzle      HS_engine's +Z axis in the world vs the logged thrust line (render.csv's
              thrust_dir in body axes, rotated by the truth attitude): at most 0.01 deg
  contact     each footpad's lowest vertex vs the simulator's leg tip height, max(0, tip z):
              within 1 cm at first contact, at rest on both pads, and never more than 1 cm
              below the pad surface in any frame
  dynamics    m a of the rendered CoM path (second difference over 1/30 s) against thrust along
              the rendered nozzle axis + gravity + logged aerodynamic and contact forces, with
              the same 1/30 s kernel; a mirrored or swapped axis (controls below) must fail it
  wind        windsock heading vs the logged wind heading; each dust event's puff centroid drift
              vs the logged wind integral over the puffs' age
  scale       length (base plane to nose tip) and the tank shells' radius vs config/vehicle.toml:
              within 1 mm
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
from mathutils import Quaternion, Vector  # noqa: E402

import flight as F  # noqa: E402
import scene as S  # noqa: E402

G0 = 9.80665
LIMITS = {"position_m": 0.001, "attitude_deg": 0.01, "nozzle_deg": 0.01, "contact_m": 0.01,
          "below_pad_m": 0.01, "dynamics_excess_mps2": 0.005, "control_factor": 5.0, "windsock_deg": 0.5, "dust_drift_deg": 2.0}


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


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--flight", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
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
    controls = {
        "positions mirrored in x": stats(residuals([mirror_x(p) for p in P], N)),
        "positions with x and y swapped": stats(residuals([swap_xy(p) for p in P], N)),
        "nozzle axis mirrored in x": stats(residuals(P, [mirror_x(n) for n in N])),
        "attitude conjugated (world-to-body)": stats(residuals(
            P, [Quaternion(smp.quat).conjugated() @ (Quaternion(smp.quat).conjugated() @ n) for smp, n in
                zip(samples, N)])),
    }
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
        "dynamics": {"rendered": nominal, "floor_from_logs": floor, "controls": controls,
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
