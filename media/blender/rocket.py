"""The hopper, built procedurally (Blender's Python). An original design: a white single-engine
vertical lander with a dark composite nose and intertank, four landing legs and a gimballed
bell nozzle. No real vehicle, company or agency is depicted.

Dimensions from config/vehicle.toml (read by flight.load_vehicle, never retyped here):
diameter, length, base-to-CoM height, the leg layout (count, footprint radius, first azimuth),
the gimbal pivot, the GNSS antenna and altimeter mounts. Everything else is a design choice and
visual only (see VISUAL_ONLY).

Object hierarchy (names are what check.py and build.py look up):

  HS_vehicle            the simulator's body frame: location = CoM, rotation = attitude q
    HS_structure        the airframe, offset by -(the run's CoM offset): its origin is the
                        nominal CoM, base plane at z = -com_height, nose tip at length - com_height
      HS_gimbal_ring    at the gimbal pivot; rotates about body y by (dy + my)
        HS_engine       rotates about the ring's x by (dx + mx): R = Ry Rx, the ICD thrust line
          HS_nozzle_exit  empty at the nozzle exit plane, on the engine axis
          HS_plume_*      the plume (effects in scene.py)
      HS_foot_<i>       leg i's contact point (vehicle.toml layout) plus the leg's logged stroke
        HS_footpad_<i>  footpad, origin at its lowest point, kept level by a ball joint
        HS_piston_<i>   shock absorber rod, tracking the leg's hinge
      HS_strut_<i>      shock absorber body, from the hinge, tracking the footpad's joint
"""

from __future__ import annotations

import math

import bpy
from mathutils import Matrix, Vector

import geo
from geo import TAU, bevel, box, empty, lathe, merge, mesh_object, round_profile, torus, tube

VISUAL_ONLY = [
    "every dimension of the airframe, engine and legs except: diameter, length, base-to-CoM height, "
    "leg count, footprint radius and azimuth, gimbal pivot (config/vehicle.toml)",
    "section breaks, seams, raceway, feed and pressurant lines, panels, wordmark",
    "engine size (throat and exit sized for 20 kN at 2 MPa chamber pressure, area ratio about 5)",
    "the gimbal actuators' layout (the simulator models the angles, not the actuators)",
    "footpads kept level by a ball joint; leg hinge and brace layout",
    "GNSS patches on the nose at the simulator's antenna azimuths and heights "
    "(the simulator's phase centres sit 7-8 cm inboard of the nose skin)",
    "altimeter housings under the aft skirt at the simulator's units B and C positions; unit A's "
    "mount is on the axis, inside the engine, so its housing is drawn at azimuth 240 deg",
]


def build(veh, misalignment=(0.0, 0.0), com_offset=(0.0, 0.0, 0.0)):
    """Builds the vehicle. Returns a dict of the named objects."""
    R = veh.diameter_m / 2
    H = veh.com_height_m
    z_base = -H
    z_tip = veh.length_m - H
    gp = Vector(veh.gimbal_point_m)

    M = {
        "white": geo.painted("HS_paint_white", (0.86, 0.865, 0.87), rough=0.34, soot_below=z_base + 1.15,
                             soot_span=0.75),
        "white_clean": geo.painted("HS_paint_white_clean", (0.86, 0.865, 0.87), rough=0.34),
        "dark": geo.composite("HS_composite"),
        "aft": geo.painted("HS_aft_skirt_paint", (0.05, 0.052, 0.056), rough=0.55, soot_below=z_base + 1.0,
                           soot_span=0.5, grime=0.12),
        "black_paint": geo.painted("HS_paint_black", (0.025, 0.026, 0.028), rough=0.45, grime=0.0),
        "al": geo.metal("HS_aluminium", (0.80, 0.81, 0.83), rough=0.30, aniso=0.4),
        "al_dark": geo.metal("HS_aluminium_anodized", (0.22, 0.23, 0.25), rough=0.35),
        "steel": geo.metal("HS_steel", (0.62, 0.62, 0.63), rough=0.24),
        "primer": geo.painted("HS_primer", (0.36, 0.42, 0.33), rough=0.6, grime=0.15),
        "interior": geo.painted("HS_interior", (0.10, 0.10, 0.11), rough=0.6, grime=0.0),
        "copper": geo.metal("HS_chamber", (0.72, 0.45, 0.32), rough=0.32),
        "nozzle": geo.metal("HS_nozzle", (0.58, 0.56, 0.55), rough=0.36, heat=(-0.27, -0.46),
                            soot=None),
        "nozzle_in": geo.metal("HS_nozzle_inner", (0.15, 0.13, 0.12), rough=0.55, heat=None),
        "foil": geo.foil("HS_foil"),
        "rubber": geo.rubber("HS_rubber"),
        "lens": geo.metal("HS_lens", (0.05, 0.06, 0.08), rough=0.05),
        "patch": geo.painted("HS_antenna_radome", (0.78, 0.76, 0.70), rough=0.5, grime=0.0),
    }
    M["nozzle"].name = "HS_nozzle"

    root = empty("HS_vehicle", size=0.5)
    root.rotation_mode = "QUATERNION"
    st = empty("HS_structure", root, loc=(-com_offset[0], -com_offset[1], -com_offset[2]), size=0.3)

    # ------------------------------------------------------------ airframe stations (struct z)
    z_skirt = z_base + 0.65          # bottom of the aft skirt (open)
    z_aft = z_base + 1.20            # aft skirt / LOX tank joint
    z_it0, z_it1 = H - 3.0, H - 2.78  # intertank band (0.0 .. 0.22 for the 3 m CoM)
    z_nose = z_tip - 1.30            # forward skirt / nose
    z_fwd = z_nose - 0.48            # fuel tank / forward skirt
    seg = 128

    # Shells: aft skirt (sooted toward the base), tanks, forward skirt; outer and inner skins.
    skin = lathe([(R, z_skirt + 0.02), (R, z_aft)], seg)
    mesh_object("HS_aft_skirt", skin, M["aft"], st)
    inner = lathe([(R - 0.012, z_aft - 0.02), (R - 0.012, z_skirt + 0.02)], seg)
    mesh_object("HS_aft_skirt_inner", inner, M["interior"], st)
    mesh_object("HS_lox_tank", lathe([(R, z_aft), (R, z_it0)], seg), M["white_clean"], st)
    mesh_object("HS_fuel_tank", lathe([(R, z_it1), (R, z_fwd)], seg), M["white_clean"], st)
    mesh_object("HS_fwd_skirt", lathe([(R, z_fwd), (R, z_nose)], seg), M["white_clean"], st)

    # External hat stringers on the aft skirt (between the legs) and the forward skirt.
    strs = []
    for k in range(32):
        az = TAU * (k + 0.5) / 32
        if any(abs(((az - la + math.pi) % TAU) - math.pi) < math.radians(9) for la in
               [veh.first_leg_azimuth_rad + j * TAU / veh.leg_count for j in range(veh.leg_count)]):
            continue
        m = geo.rot_z(az)
        strs.append(geo.transformed(box((0.018, 0.034, z_aft - z_skirt - 0.09), (R + 0.006, 0, (z_aft + z_skirt) / 2)), m))
    so = mesh_object("HS_aft_stringers", merge(*strs), M["aft"], st)
    bevel(so, 0.004, 2)
    strs = []
    for k in range(24):
        az = TAU * (k + 0.5) / 24
        m = geo.rot_z(az)
        strs.append(geo.transformed(box((0.012, 0.026, z_nose - z_fwd - 0.07), (R + 0.004, 0, (z_nose + z_fwd) / 2)), m))
    so = mesh_object("HS_fwd_stringers", merge(*strs), M["white_clean"], st)
    bevel(so, 0.003, 2)
    welds = []
    for z0, z1, az in [(z_aft + 0.02, z_it0 - 0.02, math.radians(135)), (z_it1 + 0.02, z_fwd - 0.02, math.radians(315))]:
        welds.append(geo.transformed(box((0.006, 0.018, z1 - z0), (R + 0.0005, 0, (z0 + z1) / 2)), geo.rot_z(az)))
    wo = mesh_object("HS_long_welds", merge(*welds), M["al"], st)
    bevel(wo, 0.002, 2)

    # Intertank: corrugated composite band.
    bm = corrugated(R, z_it0, z_it1, 96, 0.006)
    mesh_object("HS_intertank", bm, M["dark"], st, sharp_deg=60)

    # Nose: tangent ogive in composite, blunt tip carrying GNSS antenna A's radome.
    Ln = z_tip - z_nose - 0.03
    rho = (R * R + Ln * Ln) / (2 * R)
    prof = []
    for k in range(0, 41):
        x = Ln * (1 - k / 40) ** 1.0
        r = math.sqrt(max(0.0, rho * rho - (Ln - x) ** 2)) + R - rho
        prof.append((r, z_nose + Ln - x))
    tip_r = prof[-1][0]
    cut = [p for p in prof if p[0] >= 0.075]
    cut.append((0.0, cut[-1][1] + 0.004))
    mesh_object("HS_nose", lathe(cut, seg), M["white_clean"], st)
    z_cap = cut[-1][1]
    # Antenna A: a low radome on the axis at the tip (vehicle.toml: unit A on the axis, top).
    dome = lathe(round_profile([(0.0, z_cap - 0.002), (0.07, z_cap - 0.002), (0.07, z_cap + 0.012),
                                (0.0, z_tip)], 0.008), 48)
    mesh_object("HS_gnss_A", dome, M["dark"], st)
    del tip_r

    # Ring frames (bare aluminium) at the section breaks, and weld seams on the tanks.
    for name, z, h in [("aft", z_skirt, 0.045), ("skirt_tank", z_aft, 0.03), ("it0", z_it0, 0.024),
                       ("it1", z_it1, 0.024), ("fwd", z_fwd, 0.03), ("nose", z_nose, 0.03)]:
        prof = round_profile([(R - 0.002, z - h / 2), (R + 0.006, z - h / 2), (R + 0.006, z + h / 2),
                              (R - 0.002, z + h / 2)], 0.003)
        mesh_object(f"HS_ring_{name}", lathe(prof, seg), M["al"], st)
    for k, z in enumerate([z_aft + 0.6, z_aft + 1.2, z_it1 + 0.7]):
        mesh_object(f"HS_weld_{k}", torus(R + 0.0005, 0.0035, z, seg, 8), M["al"], st)

    # LOX tank aft dome inside the open skirt (primer), with the outlet at its apex.
    dome_h = 0.36
    prof = [(R - 0.014, z_aft)]
    for k in range(1, 25):
        a = (math.pi / 2) * k / 24
        prof.append(((R - 0.014) * math.cos(a), z_aft - dome_h * math.sin(a)))
    prof[-1] = (0.0, z_aft - dome_h)
    mesh_object("HS_lox_dome", lathe(prof, 96), M["primer"], st)
    z_outlet = z_aft - dome_h

    # Thrust structure: 8 struts from the skirt to the gimbal mount frame above the pivot.
    z_mount = gp.z + 0.085
    frame = merge(box((0.24, 0.24, 0.05), (gp.x, gp.y, z_mount)))
    mf = mesh_object("HS_gimbal_mount", frame, M["al_dark"], st)
    bevel(mf, 0.006, 2)
    struts = []
    for k in range(8):
        a = TAU * (k + 0.5) / 8
        top = Vector(((R - 0.03) * math.cos(a), (R - 0.03) * math.sin(a), z_aft - 0.30))
        corner = Vector((gp.x + 0.11 * math.copysign(1, math.cos(a)) * min(1, abs(math.cos(a)) * 1.5),
                         gp.y + 0.11 * math.copysign(1, math.sin(a)) * min(1, abs(math.sin(a)) * 1.5),
                         z_mount + 0.02))
        struts.append(tube(top, corner, 0.016, 16))
        struts.append(tube(top + Vector((0, 0, -0.03)), top + Vector((0, 0, 0.03)), 0.024, 16))
    mesh_object("HS_thrust_struts", merge(*struts), M["al_dark"], st)
    # Yoke arms down to the ring's y pins.
    arms = [box((0.05, 0.03, 0.12), (gp.x, gp.y + s * 0.165, gp.z + 0.04)) for s in (1, -1)]
    ya = mesh_object("HS_gimbal_yoke", merge(*arms), M["al_dark"], st)
    bevel(ya, 0.005, 2)

    # LOX feed line from the dome outlet down to the injector, with a flex bellows above it.
    lox = [tube((0, 0, z_outlet + 0.02), (0, 0, z_mount + 0.03), 0.034, 24)]
    for k in range(7):  # bellows convolutions
        z = z_mount - 0.03 - k * 0.009
        lox.append(torus(0.036, 0.006, z, 32, 8))
    lox.append(tube((0, 0, z_mount + 0.03), (0, 0, gp.z + 0.05), 0.030, 24))
    mesh_object("HS_lox_feed", merge(*lox), M["steel"], st)
    # Main valve on the fuel side, and the fuel line coming down the outside of the LOX tank.
    fuel_az = math.radians(200)
    fx, fy = math.cos(fuel_az), math.sin(fuel_az)
    standoff = R + 0.05
    fuel = [tube((standoff * fx, standoff * fy, z_it1 + 0.05), (standoff * fx, standoff * fy, z_aft - 0.10), 0.032, 24),
            tube((standoff * fx, standoff * fy, z_aft - 0.10), (0.30 * fx, 0.30 * fy, gp.z + 0.20), 0.032, 24),
            tube((0.30 * fx, 0.30 * fy, gp.z + 0.20), (0.12 * fx, 0.12 * fy, gp.z + 0.06), 0.028, 24)]
    for z in [z_it1 - 0.25, z_aft + 1.0, z_aft + 0.55, z_aft + 0.1]:  # standoff clamps
        fuel.append(box((0.07, 0.07, 0.03), (standoff * fx * 0.97, standoff * fy * 0.97, z)))
    fl = mesh_object("HS_fuel_line", merge(*fuel), M["steel"], st)
    fl.rotation_euler = (0, 0, 0)
    valve = box((0.11, 0.09, 0.09), (0.30 * fx, 0.30 * fy, gp.z + 0.24))
    vv = mesh_object("HS_fuel_valve", valve, M["al_dark"], st)
    bevel(vv, 0.008, 3)
    # Pressurant line (helium, forward skirt to the LOX tank's aft end), and the cable raceway.
    pz_az = math.radians(160)
    px, py = math.cos(pz_az), math.sin(pz_az)
    pr = [tube(((R + 0.03) * px, (R + 0.03) * py, z_fwd + 0.25), ((R + 0.03) * px, (R + 0.03) * py, z_aft + 0.08),
               0.014, 16)]
    for z in [z_fwd, z_fwd - 0.5, z_it1, z_it0 - 0.5, z_aft + 0.6]:
        pr.append(box((0.045, 0.045, 0.022), ((R + 0.022) * px, (R + 0.022) * py, z)))
    mesh_object("HS_pressurant_line", merge(*pr), M["al"], st)
    rw = [box((0.05, 0.11, z_nose - 0.05 - (z_skirt + 0.08)), (R + 0.026, 0, (z_nose - 0.05 + z_skirt + 0.08) / 2))]
    rway = mesh_object("HS_raceway", merge(*rw), M["white_clean"], st)
    bevel(rway, 0.006, 3)
    clamps = []
    z = z_skirt + 0.25
    while z < z_nose - 0.1:
        clamps.append(box((0.058, 0.125, 0.025), (R + 0.027, 0, z)))
        z += 0.38
    cl = mesh_object("HS_raceway_clamps", merge(*clamps), M["al_dark"], st)
    bevel(cl, 0.004, 2)

    # Forward skirt access panels and the umbilical plate on the aft skirt.
    panels = []
    for az_deg in (60, 125, 235, 300):
        a = math.radians(az_deg)
        m = Matrix.Translation((0, 0, (z_fwd + z_nose) / 2)) @ geo.rot_z(a)
        panels.append(geo.transformed(box((0.008, 0.26, 0.30), (R + 0.002, 0, 0)), m))
    pn = mesh_object("HS_access_panels", merge(*panels), M["white_clean"], st)
    bevel(pn, 0.003, 2)
    ua = math.radians(270)
    um = geo.transformed(box((0.012, 0.22, 0.16), (R + 0.004, 0, 0)), Matrix.Translation((0, 0, z_aft - 0.25)) @ geo.rot_z(ua))
    ump = mesh_object("HS_umbilical_plate", um, M["al_dark"], st)
    bevel(ump, 0.004, 2)

    # GNSS antennas B and C: radome patches on the nose skin at the simulator's azimuth and height.
    for unit, mount in zip("BC", veh.gnss_antennas_m[1:]):
        az = math.atan2(mount[1], mount[0])
        zz = mount[2]
        rr = nose_radius(zz, z_nose, Ln, R, rho)
        n = Vector((math.cos(az), math.sin(az), 0.0))
        slope = (nose_radius(zz - 0.01, z_nose, Ln, R, rho) - nose_radius(zz + 0.01, z_nose, Ln, R, rho)) / 0.02
        normal = (n + Vector((0, 0, slope))).normalized()
        p = Vector((rr * n.x, rr * n.y, zz))
        patch = lathe(round_profile([(0.0, -0.004), (0.055, -0.004), (0.05, 0.010), (0.0, 0.013)], 0.004), 48)
        geo.transformed(patch, Matrix.Translation(p) @ normal.to_track_quat("Z", "Y").to_matrix().to_4x4())
        mesh_object(f"HS_gnss_{unit}", patch, M["patch"], st)

    # Laser altimeters looking down from the thrust structure (units B, C at their mounts).
    alts = []
    lenses = []
    for unit, mount in zip("ABC", veh.altimeters_m):
        x, y = mount[0], mount[1]
        if math.hypot(x, y) < 0.15:  # unit A's mount is on the axis, inside the engine
            x, y = 0.3 * math.cos(math.radians(240)), 0.3 * math.sin(math.radians(240))
        alts.append(box((0.085, 0.085, 0.07), (x, y, z_aft - 0.31)))
        lenses.append(tube((x, y, z_aft - 0.348), (x, y, z_aft - 0.344), 0.025, 24))
    al = mesh_object("HS_altimeters", merge(*alts), M["al_dark"], st)
    bevel(al, 0.006, 2)
    mesh_object("HS_altimeter_lenses", merge(*lenses), M["lens"], st)

    # Wordmark and vehicle id (Blender's built-in font, converted to mesh and wrapped).
    body = bpy.data.objects["HS_lox_tank"]
    for side, az in (("E", 90), ("W", 270)):
        wordmark(f"HS_wordmark_{side}", "HOVERSLAM", math.radians(az), (z_aft + z_it0) / 2, 0.215, R, st,
                 M["black_paint"], body)
    wordmark("HS_vehicle_id", "H-1", math.radians(325), z_fwd + 0.25, 0.16, R, st, M["black_paint"],
             bpy.data.objects["HS_fwd_skirt"], None, along_axis=False)

    # ------------------------------------------------------------ engine on a two-axis gimbal
    ring = empty("HS_gimbal_ring", st, loc=tuple(gp), size=0.15)
    ring.rotation_mode = "XYZ"
    rbm = merge(torus(0.135, 0.016, 0.0, 64, 12),
                tube((0, 0.12, 0), (0, 0.20, 0), 0.022, 20),   # y pins into the yoke
                tube((0, -0.12, 0), (0, -0.20, 0), 0.022, 20))
    mesh_object("HS_gimbal_ring_mesh", rbm, M["steel"], ring)
    eng = empty("HS_engine", ring, size=0.12)
    eng.rotation_mode = "XYZ"
    ebm = merge(tube((0.085, 0, 0), (0.15, 0, 0), 0.02, 20), tube((-0.085, 0, 0), (-0.15, 0, 0), 0.02, 20))
    mesh_object("HS_engine_trunnions", ebm, M["steel"], eng)
    inj = lathe(round_profile([(0.0, 0.045), (0.06, 0.045), (0.098, 0.012), (0.104, -0.02), (0.092, -0.055),
                               (0.0, -0.055)], 0.01), 64)
    injector = mesh_object("HS_injector", inj, M["steel"], eng)
    del injector
    z_exit = (z_base + 0.06) - gp.z           # exit plane 6 cm above the gear plane
    z_throat = -0.27
    r_throat, r_exit = 0.048, 0.112
    outer = [(0.088, -0.05), (0.088, -0.19), (0.058, -0.25), (r_throat + 0.006, z_throat)]
    bell_out, bell_in = [], []
    for k in range(1, 25):
        u = k / 24
        zz = z_throat + (z_exit - z_throat) * u
        rr = r_throat + (r_exit - r_throat) * (1 - (1 - u) ** 1.9)  # parabolic bell
        bell_out.append((rr + 0.004, zz))
        bell_in.append((rr, zz))
    lip = [(r_exit + 0.008, z_exit - 0.002), (r_exit + 0.004, z_exit - 0.005), (r_exit - 0.001, z_exit - 0.003)]
    prof = round_profile(outer, 0.012) + bell_out + lip + list(reversed(bell_in)) + [(r_throat - 0.004, z_throat + 0.01),
                                                                                    (0.0, z_throat + 0.02)]
    nspan = len(prof) - 1
    n_out = len(round_profile(outer, 0.012))
    idx = [0] * (n_out - 1) + [1] * (len(bell_out) + len(lip) + 1) + [2] * (nspan - (n_out - 1) - len(bell_out) - len(lip) - 1)
    nb = lathe(prof, 96, mat_index=idx)
    mesh_object("HS_thrust_chamber", nb, [M["copper"], M["nozzle"], M["nozzle_in"]], eng)
    # Regenerative cooling manifold and an exit stiffener ring.
    mesh_object("HS_manifold", merge(torus(0.072, 0.011, -0.30, 64, 10), torus(r_exit + 0.009, 0.004, z_exit + 0.012, 96, 8)),
                M["steel"], eng)
    exit_e = empty("HS_nozzle_exit", eng, loc=(0, 0, z_exit), size=0.1)

    # Two linear actuators: body anchors on the mount, engine anchors on the chamber.
    acts = []
    for axis, (bx, by) in (("x", (0.0, 1.0)), ("y", (1.0, 0.0))):
        # Actuator "x" (in the y-z plane) turns the engine about x; actuator "y" about y.
        a_body = empty(f"HS_act_{axis}_body_anchor", st, loc=(gp.x + 0.30 * bx, gp.y + 0.30 * by, gp.z + 0.13), size=0.03)
        a_eng = empty(f"HS_act_{axis}_engine_anchor", eng, loc=(0.096 * bx, 0.096 * by, -0.17), size=0.03)
        cyl = mesh_object(f"HS_act_{axis}_cylinder", merge(tube((0, 0, 0), (0, 0, 0.21), 0.026, 24),
                                                         tube((0, 0, -0.015), (0, 0, 0.02), 0.032, 24)),
                          M["al_dark"], st, loc=tuple(a_body.location))
        track(cyl, a_eng)
        rod = mesh_object(f"HS_act_{axis}_rod", merge(tube((0, 0, 0), (0, 0, 0.19), 0.013, 16),
                                                    tube((0, 0, -0.012), (0, 0, 0.018), 0.022, 16)),
                          M["steel"], eng, loc=tuple(a_eng.location))
        track(rod, a_body)
        acts += [cyl, rod]
        # Clevis brackets at both ends.
        brk = box((0.05, 0.05, 0.05), tuple(a_body.location))
        b = mesh_object(f"HS_act_{axis}_bracket", brk, M["al_dark"], st)
        bevel(b, 0.006, 2)

    # ------------------------------------------------------------ landing legs
    level = bpy.data.objects.get("HS_world_level") or empty("HS_world_level", None, size=0.01)
    feet, pads, pistons, struts_o = [], [], [], []
    legs = veh.legs_body()
    for i, foot in enumerate(legs):
        az = math.atan2(foot[1], foot[0])
        c, s = math.cos(az), math.sin(az)
        hinge = Vector(((R + 0.05) * c, (R + 0.05) * s, z_aft - 0.08))
        f_e = empty(f"HS_foot_{i}", st, loc=tuple(foot), size=0.12)
        joint_h = 0.11
        joint = Vector(foot) + Vector((0, 0, joint_h))
        h_e = empty(f"HS_hinge_{i}", st, loc=tuple(hinge), size=0.05)
        j_e = empty(f"HS_joint_{i}", f_e, loc=(0, 0, joint_h), size=0.05)
        L = (joint - hinge).length
        # Hinge fitting on the skirt.
        hm = Matrix.Translation(hinge - Vector((0.025 * c, 0.025 * s, 0))) @ geo.rot_z(az)
        fit = geo.transformed(merge(box((0.07, 0.16, 0.20), (0, 0, 0.02)),
                                    tube((0, -0.07, 0), (0, 0.07, 0), 0.028, 20)), hm)
        fo = mesh_object(f"HS_leg_fitting_{i}", fit, M["al_dark"], st)
        bevel(fo, 0.006, 2)
        # Shock absorber body (composite) and rod (steel).
        so = mesh_object(f"HS_strut_{i}", merge(tube((0, 0, 0), (0, 0, 0.66 * L), 0.058, 32),
                                                torus(0.059, 0.009, 0.66 * L - 0.01, 32, 8),
                                                tube((0, 0, -0.03), (0, 0, 0.05), 0.036, 24)),
                         M["dark"], st, loc=tuple(hinge))
        track(so, j_e)
        po = mesh_object(f"HS_piston_{i}", merge(tube((0, 0, 0), (0, 0, 0.50 * L), 0.040, 32),
                                                 tube((0, 0, -0.01), (0, 0, 0.06), 0.04, 24)),
                         M["steel"], f_e, loc=(0, 0, joint_h))
        track(po, h_e)
        # Brace: two struts from the skirt's bottom ring to a collar at 55 % down the strut.
        collar = hinge + (joint - hinge) * 0.55
        br = []
        for side in (-1, 1):
            a2 = az + side * math.radians(24)
            base = Vector(((R + 0.01) * math.cos(a2), (R + 0.01) * math.sin(a2), z_skirt + 0.05))
            br.append(tube(base, collar, 0.028, 20))
            br.append(geo.transformed(box((0.06, 0.08, 0.06), (0, 0, 0)),
                                      Matrix.Translation(base) @ geo.rot_z(a2)))
        br.append(tube(collar - (joint - hinge).normalized() * 0.05, collar + (joint - hinge).normalized() * 0.05,
                       0.07, 32))
        bo = mesh_object(f"HS_brace_{i}", merge(*br), M["al_dark"], st)
        bevel(bo, 0.004, 2)
        # Footpad: origin at its lowest point (the contact point), ball socket on top.
        fp = lathe(round_profile([(0.0, 0.0), (0.19, 0.0), (0.205, 0.022), (0.17, 0.05), (0.07, 0.072),
                                  (0.05, 0.085), (0.0, 0.085)], 0.012), 64)
        sock = lathe([(0.0, 0.07), (0.045, 0.085), (0.048, joint_h), (0.03, joint_h + 0.03), (0.0, joint_h + 0.035)],
                     32)
        pad = mesh_object(f"HS_footpad_{i}", merge(fp, sock), M["al"], f_e)
        cr = pad.constraints.new("COPY_ROTATION")
        cr.target = level
        cr.owner_space = "WORLD"
        cr.target_space = "WORLD"
        # Touchdown switch (the simulator models one per leg): a small box on the rod end.
        sw = geo.transformed(box((0.05, 0.035, 0.05), (0, 0.045, 0.02)), Matrix.Identity(4))
        swo = mesh_object(f"HS_leg_switch_{i}", sw, M["al_dark"], po)
        bevel(swo, 0.004, 2)
        feet.append(f_e)
        pads.append(pad)
        pistons.append(po)
        struts_o.append(so)

    # Bevels on the shells' open edges and smooth shading are set per object above.
    return {"root": root, "structure": st, "ring": ring, "engine": eng, "exit": exit_e, "feet": feet,
            "footpads": pads, "materials": M, "z_exit_local": z_exit, "r_exit": r_exit, "z_skirt": z_skirt}


def nose_radius(z, z_nose, Ln, R, rho):
    x = (z_nose + Ln) - z  # distance from the (unblunted) tip
    x = max(0.0, min(Ln, x))
    return math.sqrt(max(0.0, rho * rho - (Ln - x) ** 2)) + R - rho


def corrugated(R, z0, z1, n, depth):
    import bmesh
    bm = bmesh.new()
    rings = []
    k_tot = n * 4
    for z in (z0, z1):
        ring = []
        for k in range(k_tot):
            a = TAU * k / k_tot
            r = R + (depth if (k // 2) % 2 == 0 else 0.001)
            ring.append(bm.verts.new((r * math.cos(a), r * math.sin(a), z)))
        rings.append(ring)
    for k in range(k_tot):
        a, b = rings[0], rings[1]
        bm.faces.new((a[k], a[(k + 1) % k_tot], b[(k + 1) % k_tot], b[k]))
    bm.normal_update()
    return bm


def track(ob, target):
    c = ob.constraints.new("DAMPED_TRACK")
    c.target = target
    c.track_axis = "TRACK_Z"
    return c


def wordmark(name, text, az, z_center, size, R, parent, mat, target, target2=None, along_axis=True):
    """Flat text (built-in font) placed tangent to the body at azimuth az, then wrapped onto the
    skin by a shrinkwrap 1.5 mm above it. along_axis: reads bottom to top along the vehicle."""
    cu = bpy.data.curves.new(name + "_curve", "FONT")
    cu.body = text
    cu.size = size
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    cu.space_character = 1.1
    cu.offset = size * 0.028  # heavier than the built-in font's regular weight
    tob = bpy.data.objects.new(name + "_text", cu)
    bpy.context.scene.collection.objects.link(tob)
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(tob.evaluated_get(dg))
    bpy.data.objects.remove(tob)
    bpy.data.curves.remove(cu)
    n = Vector((math.cos(az), math.sin(az), 0))
    t = Vector((math.sin(az), -math.cos(az), 0))
    ez = Vector((0, 0, 1))
    if along_axis:
        rot = Matrix((ez, t, n)).transposed()  # text x -> +z, text y -> t, normal -> n
    else:
        rot = Matrix((-t, ez, n)).transposed()  # text x -> around the body, text y -> +z
    m = Matrix.Translation(n * (R + 0.004) + Vector((0, 0, z_center))) @ rot.to_4x4()
    me.transform(m)
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    ob.parent = parent
    me.materials.append(mat)
    sub = ob.modifiers.new("Subdivide", "SUBSURF")
    sub.subdivision_type = "SIMPLE"
    sub.levels = sub.render_levels = 3
    sw = ob.modifiers.new("Wrap", "SHRINKWRAP")
    sw.target = target
    sw.wrap_method = "NEAREST_SURFACEPOINT"
    sw.offset = 0.0015
    if target2 is not None:
        sw2 = ob.modifiers.new("Wrap2", "SHRINKWRAP")
        sw2.target = target2
        sw2.wrap_method = "NEAREST_SURFACEPOINT"
        sw2.offset = 0.0015
    return ob
