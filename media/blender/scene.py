"""The test site, sky, effects and cameras, and the keys that drive them from the logs
(Blender's Python).

What moves, and from which log channel (nothing else moves):

  HS_vehicle         location, rotation_quaternion  truth.csv pos, q (linear / slerp to frame time)
  HS_gimbal_ring     rotation y                      truth.csv gimbal_y_rad + the run's misalignment y
  HS_engine          rotation x                      truth.csv gimbal_x_rad + the run's misalignment x
  HS_foot_<i>        location                        render.csv leg_compression_<i>_m (the stroke)
  HS_plume_*         scale z, color (brightness)     truth.csv thrust_n
  HS_plume_light     energy                          truth.csv thrust_n
  HS_windsock_*      rotation z (heading)            truth.csv wind_x_mps, wind_y_mps
  HS_dust_*          location, scale, color          thrust_n, the plume axis's ground hit, wind
  cameras            rotation                        follow the vehicle (operator moves only)

Plume and dust are illustrative: their shapes, colours, lifetimes and spread are design choices;
only their timing, strength, direction and drift come from the logs.
"""

from __future__ import annotations

import math
import random

import bmesh
import bpy
from bpy_extras import anim_utils
from mathutils import Matrix, Quaternion, Vector

import cut
import flight as F
import geo
from geo import box, empty, lathe, merge, mesh_object, round_profile, tube

SUN_ELEVATION_DEG = 28.0
SUN_AZIMUTH_DEG = 250.0   # the direction the sun is in, clockwise from north
PICTURE = (1920, 860)     # the 3D picture; compose.py adds the title and HUD bands (1920 x 1080)

# Dust model (illustrative)
DUST_MAX_HEIGHT_M = 9.0   # the plume raises dust when its axis hits the ground closer than this
DUST_EVENTS_PER_S = 7.0   # at full strength
DUST_PER_EVENT = 8        # puffs per event, evenly spaced around the impingement point
DUST_LIFE_S = 2.6
PLUME_LENGTH_M = 4.2      # outer plume length at full thrust (illustrative)


def below_normal_priority(who: str) -> dict:
    """Lowers this Blender process's priority (the PC is shared): below normal on Windows, nice 10
    elsewhere (priority.py). build.py, check.py and render.py call it first. Prints the priority
    read back and returns it; a failure raises, so the step stops before any work."""
    import priority

    got = priority.lower()
    print(f"{who}: priority {got['priority']} (read back)", flush=True)
    return got


# ---------------------------------------------------------------- keys

def bake(obj, path, frames, values):
    """Keys obj.<path> at every frame (LINEAR), values a list of tuples (one per frame)."""
    size = len(values[0])
    for i in range(size):
        obj.keyframe_insert(path, index=i, frame=frames[0])
    ad = obj.animation_data if path != "color" or True else None
    cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot)
    n = len(frames)
    for i in range(size):
        fc = cb.fcurves.find(path, index=i)
        kp = fc.keyframe_points
        kp.add(n - 1)
        co = [0.0] * (2 * n)
        for k in range(n):
            co[2 * k] = frames[k]
            co[2 * k + 1] = values[k][i]
        kp.foreach_set("co", co)
        kp.foreach_set("interpolation", [1] * n)  # LINEAR
        fc.update()


def bake_data(datablock, path, frames, values):
    """bake() for a data block (a light's energy)."""
    datablock.keyframe_insert(path, frame=frames[0])
    ad = datablock.animation_data
    cb = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot)
    fc = cb.fcurves.find(path, index=0)
    kp = fc.keyframe_points
    n = len(frames)
    kp.add(n - 1)
    co = []
    for f, v in zip(frames, values):
        co += [f, v]
    kp.foreach_set("co", co)
    kp.foreach_set("interpolation", [1] * n)
    fc.update()


# ---------------------------------------------------------------- render settings

def setup_render(engine="CYCLES", samples=64, res=None):
    """res: the picture's size; default the scene's own (build.py's --picture-height), else PICTURE."""
    s = bpy.context.scene
    if res is None:
        res = tuple(s.get("hs_picture", PICTURE))
    s.render.engine = engine
    s.render.resolution_x, s.render.resolution_y = res
    s.render.resolution_percentage = 100
    s.render.fps = F.FPS
    s.render.fps_base = 1.0
    s.render.use_motion_blur = True
    s.render.motion_blur_shutter = 0.5
    s.view_settings.view_transform = "AgX"
    s.view_settings.look = "AgX - Medium High Contrast"
    s.view_settings.exposure = 0.0
    s.render.image_settings.file_format = "PNG"
    s.render.image_settings.color_mode = "RGB"
    s.render.film_transparent = False
    if engine == "CYCLES":
        prefs = bpy.context.preferences.addons["cycles"].preferences
        for kind in ("OPTIX", "CUDA"):
            try:
                prefs.compute_device_type = kind
                prefs.get_devices()
                gpus = [d for d in prefs.devices if d.type == kind]
                if gpus:
                    for d in prefs.devices:
                        d.use = d.type == kind
                    s.cycles.device = "GPU"
                    break
            except TypeError:
                continue
        s.cycles.samples = samples
        s.cycles.use_adaptive_sampling = True
        s.cycles.adaptive_threshold = 0.02
        s.cycles.use_denoising = True
        s.cycles.denoiser = "OPENIMAGEDENOISE"
        s.cycles.denoising_use_gpu = s.cycles.device == "GPU"
        s.cycles.denoising_prefilter = "ACCURATE"
        s.cycles.max_bounces = 6
        s.cycles.volume_bounces = 0
        # Ray-marched (biased) volumes: Blender 5's unbiased path builds a density structure per
        # dust puff at every frame (about 14 s of sync for 64 puffs); marching is 2.5x faster.
        s.cycles.volume_biased = True
        s.cycles.volume_step_rate = 1.0
        s.cycles.seed = 1
    else:
        e = s.eevee
        e.taa_render_samples = samples
        e.use_raytracing = True
        e.use_shadows = True
        e.volumetric_end = 400.0
        e.volumetric_tile_size = "4"
        e.use_volumetric_shadows = True


# ---------------------------------------------------------------- world

def sun_vector():
    el, az = math.radians(SUN_ELEVATION_DEG), math.radians(SUN_AZIMUTH_DEG)
    return Vector((math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el)))


def build_world():
    s = bpy.context.scene
    w = bpy.data.worlds.new("HS_world")
    s.world = w
    w.use_nodes = True
    nt = w.node_tree
    bg = nt.nodes["Background"]
    sky = nt.nodes.new("ShaderNodeTexSky")
    sky.sky_type = "MULTIPLE_SCATTERING"
    sky.sun_disc = False
    sky.sun_elevation = math.radians(SUN_ELEVATION_DEG)
    # Sky texture: rotation 0 puts the sun on +Y (north) and turns it counterclockwise (seen
    # from above); our azimuth turns clockwise from north.
    sky.sun_rotation = math.radians(-SUN_AZIMUTH_DEG)
    sky.altitude = 900.0
    sky.air_density = 1.0
    sky.aerosol_density = 1.6
    nt.links.new(sky.outputs[0], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 0.07
    sun = bpy.data.objects.new("HS_sun", bpy.data.lights.new("HS_sun", "SUN"))
    s.collection.objects.link(sun)
    sun.data.energy = 4.0
    sun.data.angle = math.radians(0.53)
    sun.data.color = (1.0, 0.955, 0.90)
    sun.rotation_mode = "QUATERNION"
    sun.rotation_quaternion = (-sun_vector()).to_track_quat("-Z", "Y")
    return sun


# ---------------------------------------------------------------- site

def ground_material():
    m = bpy.data.materials.new("HS_ground")
    m.use_nodes = True
    nt = m.node_tree
    p = nt.nodes["Principled BSDF"]
    tc = nt.nodes.new("ShaderNodeTexCoord")
    n1 = nt.nodes.new("ShaderNodeTexNoise")
    n1.inputs["Scale"].default_value = 0.035
    n1.inputs["Detail"].default_value = 8.0
    n1.inputs["Roughness"].default_value = 0.62
    nt.links.new(tc.outputs["Object"], n1.inputs["Vector"])
    n2 = nt.nodes.new("ShaderNodeTexNoise")
    n2.inputs["Scale"].default_value = 1.6
    n2.inputs["Detail"].default_value = 10.0
    n2.inputs["Roughness"].default_value = 0.7
    nt.links.new(tc.outputs["Object"], n2.inputs["Vector"])
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    cr = ramp.color_ramp
    cr.elements[0].position = 0.30
    cr.elements[0].color = (0.20, 0.155, 0.11, 1)
    cr.elements[1].position = 0.72
    cr.elements[1].color = (0.50, 0.41, 0.30, 1)
    e = cr.elements.new(0.5)
    e.color = (0.36, 0.29, 0.21, 1)
    mix = nt.nodes.new("ShaderNodeMix")
    mix.data_type = "FLOAT"
    mix.inputs["Factor"].default_value = 0.45
    nt.links.new(n1.outputs["Fac"], mix.inputs["A"])
    nt.links.new(n2.outputs["Fac"], mix.inputs["B"])
    nt.links.new(mix.outputs["Result"], ramp.inputs["Fac"])
    nt.links.new(ramp.outputs["Color"], p.inputs["Base Color"])
    p.inputs["Roughness"].default_value = 0.93
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.35
    bump.inputs["Distance"].default_value = 0.05
    n3 = nt.nodes.new("ShaderNodeTexNoise")
    n3.inputs["Scale"].default_value = 9.0
    n3.inputs["Detail"].default_value = 6.0
    nt.links.new(tc.outputs["Object"], n3.inputs["Vector"])
    nt.links.new(n3.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], p.inputs["Normal"])
    return m


def concrete_material(name, tone=0.56, scorch=True, gravel=False):
    """Concrete (or compacted gravel); scorch: blast soot falling off from the object origin."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    p = nt.nodes["Principled BSDF"]
    tc = nt.nodes.new("ShaderNodeTexCoord")
    n = nt.nodes.new("ShaderNodeTexNoise")
    n.inputs["Scale"].default_value = 0.9 if not gravel else 6.0
    n.inputs["Detail"].default_value = 9.0
    n.inputs["Roughness"].default_value = 0.6
    nt.links.new(tc.outputs["Object"], n.inputs["Vector"])
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    cr = ramp.color_ramp
    base = (tone, tone * 0.97, tone * 0.92) if not gravel else (tone * 0.95, tone * 0.85, tone * 0.70)
    cr.elements[0].position = 0.3
    cr.elements[0].color = (base[0] * 0.78, base[1] * 0.78, base[2] * 0.78, 1)
    cr.elements[1].position = 0.75
    cr.elements[1].color = (*base, 1)
    nt.links.new(n.outputs["Fac"], ramp.inputs["Fac"])
    last = ramp.outputs["Color"]
    if scorch:
        length = nt.nodes.new("ShaderNodeVectorMath")
        length.operation = "LENGTH"
        sep = nt.nodes.new("ShaderNodeSeparateXYZ")
        comb = nt.nodes.new("ShaderNodeCombineXYZ")
        nt.links.new(tc.outputs["Object"], sep.inputs["Vector"])
        nt.links.new(sep.outputs["X"], comb.inputs["X"])
        nt.links.new(sep.outputs["Y"], comb.inputs["Y"])
        nt.links.new(comb.outputs["Vector"], length.inputs[0])
        n2 = nt.nodes.new("ShaderNodeTexNoise")
        n2.inputs["Scale"].default_value = 0.8
        n2.inputs["Detail"].default_value = 4.0
        nt.links.new(tc.outputs["Object"], n2.inputs["Vector"])
        add = nt.nodes.new("ShaderNodeMath")
        add.operation = "MULTIPLY_ADD"
        nt.links.new(n2.outputs["Fac"], add.inputs[0])
        add.inputs[1].default_value = 1.8
        nt.links.new(length.outputs["Value"], add.inputs[2])
        mr = nt.nodes.new("ShaderNodeMapRange")
        mr.inputs["From Min"].default_value = 1.6
        mr.inputs["From Max"].default_value = 5.2
        mr.inputs["To Min"].default_value = 0.78
        mr.inputs["To Max"].default_value = 0.0
        nt.links.new(add.outputs[0], mr.inputs["Value"])
        mix, ma, mb, mf, mres = geo.mix_rgba(nt)
        nt.links.new(last, ma)
        mb.default_value = (0.05, 0.045, 0.04, 1)
        nt.links.new(mr.outputs["Result"], mf)
        last = mres
    nt.links.new(last, p.inputs["Base Color"])
    p.inputs["Roughness"].default_value = 0.86
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.12 if not gravel else 0.5
    bump.inputs["Distance"].default_value = 0.01
    n3 = nt.nodes.new("ShaderNodeTexNoise")
    n3.inputs["Scale"].default_value = 30.0 if not gravel else 60.0
    n3.inputs["Detail"].default_value = 6.0
    nt.links.new(tc.outputs["Object"], n3.inputs["Vector"])
    nt.links.new(n3.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], p.inputs["Normal"])
    return m


def text_mesh(name, text, size, mat, matrix, parent=None, extrude=0.0):
    cu = bpy.data.curves.new(name + "_c", "FONT")
    cu.body = text
    cu.size = size
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    cu.extrude = extrude
    cu.offset = size * 0.035  # a heavier stroke than the built-in font's regular weight
    t = bpy.data.objects.new(name + "_t", cu)
    bpy.context.scene.collection.objects.link(t)
    me = bpy.data.meshes.new_from_object(t.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bpy.data.objects.remove(t)
    bpy.data.curves.remove(cu)
    me.transform(matrix)
    me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    ob.parent = parent
    return ob


def build_site(pads):
    """Ground to the horizon, the apron, LP-1 and TP-1 at site.toml's positions with their landing
    zones (landing_zone_radius_m) marked, and objects for scale. Pad surfaces are at z = 0, the
    simulator's ground plane; the apron is 2 cm and the open ground 6 cm below it."""
    col = bpy.data.collections.new("HS_site")
    bpy.context.scene.collection.children.link(col)

    # Open ground out to 4 km, then distant low hills on the horizon.
    bm = bmesh.new()
    bmesh.ops.create_grid(bm, x_segments=8, y_segments=8, size=4000.0)
    bmesh.ops.translate(bm, vec=(20, 15, -0.06), verts=bm.verts)
    mesh_object("HS_ground", bm, ground_material(), coll=col, smooth=False)
    hills = bmesh.new()
    n_az, n_r = 240, 6
    verts = []
    for j in range(n_r):
        r = 2600.0 + j * 500.0
        row = []
        for k in range(n_az):
            a = 2 * math.pi * k / n_az
            h = (35 * math.sin(3 * a + 0.7) + 22 * math.sin(7 * a + 2.1) + 14 * math.sin(13 * a + 0.3)
                 + 9 * math.sin(23 * a + 1.3) + 60) * math.sin(math.pi * j / (n_r - 1)) ** 0.8
            row.append(hills.verts.new((20 + r * math.cos(a), 15 + r * math.sin(a), max(0.0, h) - 0.5)))
        verts.append(row)
    for j in range(n_r - 1):
        for k in range(n_az):
            hills.faces.new((verts[j][k], verts[j][(k + 1) % n_az], verts[j + 1][(k + 1) % n_az], verts[j + 1][k]))
    hm = ground_material()
    hm.name = "HS_hills"
    mesh_object("HS_hills", hills, hm, coll=col, sharp_deg=80)

    # Apron (compacted gravel) along the LP-1 -> TP-1 line, and a service road.
    lp = Vector(pads["LP-1"].position_m)
    tp = Vector(pads["TP-1"].position_m)
    d = (tp - lp)
    ang = math.atan2(d.y, d.x)
    mid = (lp + tp) / 2
    ap = box((d.length + 34.0, 30.0, 0.04), (0, 0, -0.04))
    geo.transformed(ap, Matrix.Translation(mid) @ geo.rot_z(ang))
    apron = mesh_object("HS_apron", ap, concrete_material("HS_gravel", 0.50, scorch=False, gravel=True), coll=col,
                        smooth=False)
    geo.bevel(apron, 0.02, 2)
    road = box((240.0, 7.0, 0.03), (120.0 + (d.length + 34.0) / 2 - 2, 0, -0.045))
    geo.transformed(road, Matrix.Translation(mid) @ geo.rot_z(ang + math.radians(180 + 28)))
    mesh_object("HS_road", road, concrete_material("HS_asphalt", 0.16, scorch=False, gravel=True), coll=col,
                smooth=False)

    paint = geo.painted("HS_pad_paint", (0.85, 0.84, 0.80), rough=0.6, grime=0.25)
    paint_y = geo.painted("HS_pad_paint_yellow", (0.85, 0.62, 0.08), rough=0.6, grime=0.25)
    for name, pad in pads.items():
        c = Vector(pad.position_m)
        slab = box((14.0, 14.0, 0.30), (0, 0, -0.15))
        so = mesh_object(f"HS_pad_{name}", slab, concrete_material(f"HS_concrete_{name}", 0.56), coll=col, smooth=False,
                         loc=tuple(c))
        geo.bevel(so, 0.03, 2)
        so.rotation_euler = (0, 0, ang)
        # Landing zone ring (radius from site.toml), center cross, name.
        zr = pad.zone_radius_m
        ring = lathe([(zr - 0.16, 0.002), (zr, 0.002)], 192)
        mesh_object(f"HS_pad_{name}_zone", ring, paint_y, so, smooth=False)
        cross = merge(box((1.6, 0.14, 0.004), (0, 0, 0.002)), box((0.14, 1.6, 0.004), (0, 0, 0.002)))
        mesh_object(f"HS_pad_{name}_cross", cross, paint, so, smooth=False)
        for k in range(4):  # quarter ticks outside the zone ring
            tick = geo.transformed(box((0.9, 0.14, 0.004), (zr + 0.9, 0, 0.002)), geo.rot_z(k * math.pi / 2))
            mesh_object(f"HS_pad_{name}_tick{k}", tick, paint, so, smooth=False)
        text_mesh(f"HS_pad_{name}_name", name, 1.1, paint,
                  Matrix.Translation((0, -5.2, 0.0025)) @ Matrix.Identity(4), so)

    props(col, lp, tp, ang)
    scatter(col, mid, ang, d.length + 34.0)
    return col


def scatter(col, mid, ang, apron_len):
    """Rocks and dry scrub on the open ground (deterministic positions; visual only)."""
    rng = random.Random(7)
    rock_m = geo.painted("HS_rock", (0.30, 0.26, 0.22), rough=0.85, grime=0.3)
    bush_m = geo.painted("HS_scrub", (0.15, 0.14, 0.085), rough=0.95, grime=0.5)
    rocks = []
    for k in range(4):
        bm = bmesh.new()
        bmesh.ops.create_icosphere(bm, subdivisions=2, radius=1.0)
        for v in bm.verts:
            v.co *= 0.75 + 0.5 * rng.random()
            v.co.z *= 0.55
        me = bpy.data.meshes.new(f"HS_rock_{k}")
        bm.to_mesh(me)
        bm.free()
        me.materials.append(rock_m)
        rocks.append(me)
    bushes = []
    for k in range(3):
        parts = []
        for j in range(7):
            bm = bmesh.new()
            bmesh.ops.create_icosphere(bm, subdivisions=2, radius=0.3 + 0.25 * rng.random())
            for v in bm.verts:
                v.co *= 0.8 + 0.4 * rng.random()
            a = rng.uniform(0, 2 * math.pi)
            r = rng.uniform(0, 0.45)
            bmesh.ops.translate(bm, vec=(r * math.cos(a), r * math.sin(a), 0.25 + 0.2 * rng.random()), verts=bm.verts)
            parts.append(bm)
        bm = merge(*parts)
        me = bpy.data.meshes.new(f"HS_scrub_{k}")
        bm.to_mesh(me)
        bm.free()
        me.shade_smooth()
        me.materials.append(bush_m)
        bushes.append(me)
    inv = Matrix.Rotation(-ang, 4, "Z") @ Matrix.Translation(-mid)
    placed = 0
    while placed < 1600:
        r = 22.0 + 500.0 * rng.random() ** 2
        a = rng.uniform(0, 2 * math.pi)
        p = mid + Vector((r * math.cos(a), r * math.sin(a), 0))
        q = inv @ p
        if abs(q.x) < apron_len / 2 + 4 and abs(q.y) < 19:
            continue
        bush = rng.random() < 0.45
        me = rng.choice(bushes if bush else rocks)
        ob = bpy.data.objects.new(f"HS_scatter_{placed:03d}", me)
        col.objects.link(ob)
        sc = (0.35 + 0.65 * rng.random()) * (0.55 if bush else 0.22)
        ob.scale = (sc, sc, sc)
        ob.rotation_euler = (0, 0, rng.uniform(0, 2 * math.pi))
        ob.location = (p.x, p.y, -0.07)
        placed += 1


def props(col, lp, tp, ang):
    """Objects that give scale (all visual only)."""
    gray = geo.painted("HS_prop_gray", (0.42, 0.43, 0.44), rough=0.5, grime=0.2)
    blue = geo.painted("HS_prop_blue", (0.10, 0.22, 0.38), rough=0.45, grime=0.2)
    yellow = geo.painted("HS_prop_yellow", (0.78, 0.55, 0.06), rough=0.45, grime=0.25)
    steel = geo.metal("HS_prop_steel", (0.6, 0.6, 0.6), 0.4)
    lamp = geo.metal("HS_lamp_glass", (0.85, 0.86, 0.88), 0.08)
    u = Vector((math.cos(ang), math.sin(ang), 0))
    v = Vector((-math.sin(ang), math.cos(ang), 0))

    # A 20 ft shipping container and a service van near the apron edge.
    m = Matrix.Translation(lp - u * 18 + v * 13) @ geo.rot_z(ang + 0.35)
    ct = geo.transformed(box((6.06, 2.44, 2.59), (0, 0, 1.295 - 0.06)), m)
    for k in range(-14, 15):  # corrugations
        ct = merge(ct, geo.transformed(box((0.06, 2.48, 2.3), (k * 0.2, 0, 1.25)), m))
    c = mesh_object("HS_container", ct, blue, coll=col, sharp_deg=40)
    geo.bevel(c, 0.01, 1)
    m = Matrix.Translation(tp + u * 16 - v * 14) @ geo.rot_z(ang - 0.6)
    van = merge(box((5.2, 2.1, 1.9), (0, 0, 1.45)), box((1.4, 2.05, 1.1), (3.0, 0, 1.05)),
                box((6.6, 2.0, 0.4), (0.5, 0, 0.55)))
    for x in (-1.6, 2.9):
        for y in (-0.95, 0.95):
            van = merge(van, geo.transformed(tube((0, -0.14, 0), (0, 0.14, 0), 0.38, 24), Matrix.Translation((x, y, 0.32))))
    vo = mesh_object("HS_service_van", geo.transformed(van, m), gray, coll=col)
    geo.bevel(vo, 0.03, 2)

    # Light towers (trailer, mast, lamp head).
    for k, pos in enumerate([lp - u * 16 - v * 12, tp + u * 14 + v * 13]):
        m = Matrix.Translation(pos) @ geo.rot_z(ang + 0.5 * k)
        parts = [box((3.2, 1.6, 1.1), (0, 0, 0.75)), box((3.6, 0.12, 0.12), (0, 0.85, 0.3)),
                 box((3.6, 0.12, 0.12), (0, -0.85, 0.3))]
        for x in (-1.4, 1.4):
            for y in (-1.2, 1.2):
                parts.append(tube((x * 0.6, y * 0.4, 0.5), (x, y, -0.06), 0.05, 12))
                parts.append(tube((x, y, -0.06), (x, y, 0.02), 0.16, 16))
        # Telescoping mast: three sections, and a bar with four lamp heads.
        for j, (z0, z1, r) in enumerate([(1.3, 4.6, 0.10), (4.5, 7.6, 0.08), (7.5, 9.6, 0.06)]):
            parts.append(tube((0, 0, z0), (0, 0, z1), r, 16))
        parts.append(box((2.2, 0.12, 0.12), (0, 0, 9.6)))
        for x in (-0.8, -0.27, 0.27, 0.8):
            parts.append(box((0.42, 0.16, 0.34), (x, 0.08, 9.85)))
        t = merge(*parts)
        to = mesh_object(f"HS_light_tower_{k}", geo.transformed(t, m), yellow, coll=col)
        geo.bevel(to, 0.015, 1)
        lamps = merge(*[box((0.36, 0.02, 0.28), (x, 0.165, 9.85)) for x in (-0.8, -0.27, 0.27, 0.8)])
        mesh_object(f"HS_light_tower_{k}_lamps", geo.transformed(lamps, m), lamp, coll=col, smooth=False)

    # Concrete jersey barriers along the far apron edge.
    for k in range(10):
        pos = lp + u * (k * 4.2 - 4) + v * 16.5
        jb = lathe([(0.0, 0.0)], 4)  # placeholder replaced below
        jb.free()
        prof = box((3.8, 0.6, 0.8), (0, 0, 0.34))
        bo = mesh_object(f"HS_barrier_{k}", geo.transformed(prof, Matrix.Translation(pos) @ geo.rot_z(ang)),
                         concrete_material(f"HS_barrier_c{k}", 0.6, scorch=False), coll=col, smooth=False)
        geo.bevel(bo, 0.08, 3, 60)

    del steel


def build_windsocks(pads):
    """Windsock masts beside both pads. The sock's heading follows the logged wind at the
    vehicle (truth.csv wind); its droop with wind speed is a design choice."""
    lp = Vector(pads["LP-1"].position_m)
    tp = Vector(pads["TP-1"].position_m)
    pole_m = geo.painted("HS_pole", (0.82, 0.82, 0.80), rough=0.4)
    sock_m = sock_material()
    socks = []
    for k, pos in enumerate([lp + Vector((9.0, -9.0, 0)), tp + Vector((-11.0, 6.0, 0))]):
        pole = mesh_object(f"HS_windsock_mast_{k}", merge(tube((0, 0, -0.06), (0, 0, 6.0), 0.06, 16),
                                                          tube((0, 0, -0.06), (0, 0, 0.25), 0.25, 24)),
                           pole_m, loc=tuple(pos))
        piv = empty(f"HS_windsock_{k}", pole, loc=(0, 0, 6.0), size=0.3)
        piv.rotation_mode = "XYZ"
        ring = geo.torus(0.24, 0.015, 0.0, 32, 8)
        geo.transformed(ring, Matrix.Rotation(math.pi / 2, 4, "Y") @ Matrix.Translation((0, 0, 0)))
        sock = lathe([(0.23, 0.0), (0.21, 0.6), (0.18, 1.2), (0.15, 1.8), (0.12, 2.4)], 32)
        geo.transformed(sock, Matrix.Rotation(math.pi / 2, 4, "Y"))  # along local +X
        mesh_object(f"HS_windsock_sock_{k}", merge(sock, ring), sock_m, piv)
        socks.append(piv)
    return socks


def sock_material():
    """Orange and white bands along the sock (object x)."""
    m = bpy.data.materials.new("HS_windsock_fabric")
    m.use_nodes = True
    nt = m.node_tree
    p = nt.nodes["Principled BSDF"]
    tc = nt.nodes.new("ShaderNodeTexCoord")
    sep = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(tc.outputs["Object"], sep.inputs["Vector"])
    mul = nt.nodes.new("ShaderNodeMath")
    mul.operation = "MULTIPLY"
    mul.inputs[1].default_value = 2.5 / 2.4
    nt.links.new(sep.outputs["X"], mul.inputs[0])
    fl = nt.nodes.new("ShaderNodeMath")
    fl.operation = "PINGPONG"
    fl.inputs[1].default_value = 1.0
    nt.links.new(mul.outputs[0], fl.inputs[0])
    gt = nt.nodes.new("ShaderNodeMath")
    gt.operation = "GREATER_THAN"
    gt.inputs[1].default_value = 0.5
    nt.links.new(fl.outputs[0], gt.inputs[0])
    mix, ma, mb, mf, mres = geo.mix_rgba(nt)
    ma.default_value = (0.95, 0.30, 0.04, 1)
    mb.default_value = (0.92, 0.92, 0.90, 1)
    nt.links.new(gt.outputs[0], mf)
    nt.links.new(mres, p.inputs["Base Color"])
    p.inputs["Roughness"].default_value = 0.8
    p.inputs["Sheen Weight"].default_value = 0.3
    m.use_backface_culling = False
    return m


# ---------------------------------------------------------------- plume

def plume_material(name, inner, outer, strength, alpha, falloff, diamonds=0.0):
    """Emission + transparency along a unit-length cone (object z from 0 at the exit to -1),
    radial falloff, brightness scaled by the object's colour (red = thrust / max thrust), and
    cut off just above the ground plane (world z)."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    m.surface_render_method = "BLENDED"
    m.use_transparent_shadow = True
    nt = m.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    tc = nt.nodes.new("ShaderNodeTexCoord")
    oi = nt.nodes.new("ShaderNodeObjectInfo")
    sep = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(tc.outputs["Object"], sep.inputs["Vector"])
    # u: 0 at the exit, 1 at the tail
    u = nt.nodes.new("ShaderNodeMath")
    u.operation = "MULTIPLY"
    u.inputs[1].default_value = -1.0
    u.use_clamp = True
    nt.links.new(sep.outputs["Z"], u.inputs[0])
    fall = nt.nodes.new("ShaderNodeMath")
    fall.operation = "POWER"
    one_minus = nt.nodes.new("ShaderNodeMath")
    one_minus.operation = "SUBTRACT"
    one_minus.inputs[0].default_value = 1.0
    one_minus.use_clamp = True
    nt.links.new(u.outputs[0], one_minus.inputs[1])
    nt.links.new(one_minus.outputs[0], fall.inputs[0])
    fall.inputs[1].default_value = falloff
    # Facing ratio: soft edges.
    lw = nt.nodes.new("ShaderNodeLayerWeight")
    lw.inputs["Blend"].default_value = 0.35
    edge = nt.nodes.new("ShaderNodeMath")
    edge.operation = "SUBTRACT"
    edge.inputs[0].default_value = 1.0
    edge.use_clamp = True
    nt.links.new(lw.outputs["Facing"], edge.inputs[1])
    edge2 = nt.nodes.new("ShaderNodeMath")
    edge2.operation = "POWER"
    edge2.inputs[1].default_value = 1.6
    nt.links.new(edge.outputs[0], edge2.inputs[0])
    shape = nt.nodes.new("ShaderNodeMath")
    shape.operation = "MULTIPLY"
    nt.links.new(fall.outputs[0], shape.inputs[0])
    nt.links.new(edge2.outputs[0], shape.inputs[1])
    if diamonds > 0:
        wave = nt.nodes.new("ShaderNodeMath")
        wave.operation = "SINE"
        sc = nt.nodes.new("ShaderNodeMath")
        sc.operation = "MULTIPLY"
        sc.inputs[1].default_value = diamonds * math.pi
        nt.links.new(u.outputs[0], sc.inputs[0])
        nt.links.new(sc.outputs[0], wave.inputs[0])
        ab = nt.nodes.new("ShaderNodeMath")
        ab.operation = "ABSOLUTE"
        nt.links.new(wave.outputs[0], ab.inputs[0])
        dm = nt.nodes.new("ShaderNodeMapRange")
        dm.inputs["To Min"].default_value = 0.55
        dm.inputs["To Max"].default_value = 1.25
        nt.links.new(ab.outputs[0], dm.inputs["Value"])
        s2 = nt.nodes.new("ShaderNodeMath")
        s2.operation = "MULTIPLY"
        nt.links.new(shape.outputs[0], s2.inputs[0])
        nt.links.new(dm.outputs["Result"], s2.inputs[1])
        shape = s2
    # Thrust fraction from the object colour, and the ground cut.
    sepc = nt.nodes.new("ShaderNodeSeparateColor")
    nt.links.new(oi.outputs["Color"], sepc.inputs["Color"])
    geo_n = nt.nodes.new("ShaderNodeNewGeometry")
    sepw = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(geo_n.outputs["Position"], sepw.inputs["Vector"])
    cut = nt.nodes.new("ShaderNodeMapRange")
    cut.inputs["From Min"].default_value = 0.0
    cut.inputs["From Max"].default_value = 0.25
    nt.links.new(sepw.outputs["Z"], cut.inputs["Value"])
    k1 = nt.nodes.new("ShaderNodeMath")
    k1.operation = "MULTIPLY"
    nt.links.new(shape.outputs[0], k1.inputs[0])
    nt.links.new(sepc.outputs["Red"], k1.inputs[1])
    k2 = nt.nodes.new("ShaderNodeMath")
    k2.operation = "MULTIPLY"
    nt.links.new(k1.outputs[0], k2.inputs[0])
    nt.links.new(cut.outputs["Result"], k2.inputs[1])
    col, ca, cb, cf, cres = geo.mix_rgba(nt)
    ca.default_value = (*outer, 1)
    cb.default_value = (*inner, 1)
    nt.links.new(fall.outputs[0], cf)
    em = nt.nodes.new("ShaderNodeEmission")
    nt.links.new(cres, em.inputs["Color"])
    es = nt.nodes.new("ShaderNodeMath")
    es.operation = "MULTIPLY"
    es.inputs[1].default_value = strength
    nt.links.new(k2.outputs[0], es.inputs[0])
    nt.links.new(es.outputs[0], em.inputs["Strength"])
    tr = nt.nodes.new("ShaderNodeBsdfTransparent")
    mixs = nt.nodes.new("ShaderNodeMixShader")
    al = nt.nodes.new("ShaderNodeMath")
    al.operation = "MULTIPLY"
    al.use_clamp = True
    al.inputs[1].default_value = alpha
    nt.links.new(k2.outputs[0], al.inputs[0])
    nt.links.new(al.outputs[0], mixs.inputs["Fac"])
    nt.links.new(tr.outputs[0], mixs.inputs[1])
    add = nt.nodes.new("ShaderNodeAddShader")
    nt.links.new(em.outputs[0], add.inputs[0])
    nt.links.new(tr.outputs[0], add.inputs[1])
    # Fully additive glow: transparent everywhere, plus emission.
    nt.links.new(add.outputs[0], out.inputs["Surface"])
    return m


def build_plume(rk, veh):
    exit_e = rk["exit"]
    r_exit = rk["r_exit"]
    core = lathe([(r_exit * 0.92, 0.0), (r_exit * 0.80, -0.25), (r_exit * 0.55, -0.6), (r_exit * 0.25, -0.9),
                  (0.0, -1.0)], 48)
    outer = lathe([(r_exit * 1.02, 0.0), (r_exit * 1.25, -0.15), (r_exit * 1.9, -0.45), (r_exit * 2.6, -0.8),
                   (r_exit * 2.9, -1.0)], 48)
    mc = plume_material("HS_plume_core_m", (1.0, 0.92, 0.70), (1.0, 0.55, 0.12), 28.0, 0.9, 1.3, diamonds=5.0)
    mo = plume_material("HS_plume_outer_m", (1.0, 0.58, 0.18), (0.95, 0.32, 0.06), 16.0, 0.6, 1.6)
    co = mesh_object("HS_plume_core", core, mc, exit_e)
    oo = mesh_object("HS_plume_outer", outer, mo, exit_e)
    for o in (co, oo):
        o.visible_shadow = False
        o.color = (0, 0, 0, 1)
    light = bpy.data.lights.new("HS_plume_light", "POINT")
    light.color = (1.0, 0.62, 0.30)
    light.shadow_soft_size = 0.35
    light.energy = 0.0
    lo = bpy.data.objects.new("HS_plume_light", light)
    bpy.context.scene.collection.objects.link(lo)
    lo.parent = exit_e
    lo.location = (0, 0, -0.55)
    return {"core": co, "outer": oo, "light": lo}


# ---------------------------------------------------------------- dust

def dust_material():
    m = bpy.data.materials.new("HS_dust")
    m.use_nodes = True
    nt = m.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    vol = nt.nodes.new("ShaderNodeVolumePrincipled")
    vol.inputs["Color"].default_value = (0.62, 0.53, 0.42, 1)
    vol.inputs["Anisotropy"].default_value = 0.25
    tc = nt.nodes.new("ShaderNodeTexCoord")
    oi = nt.nodes.new("ShaderNodeObjectInfo")
    ln = nt.nodes.new("ShaderNodeVectorMath")
    ln.operation = "LENGTH"
    nt.links.new(tc.outputs["Object"], ln.inputs[0])
    fall = nt.nodes.new("ShaderNodeMapRange")
    fall.inputs["From Min"].default_value = 1.0
    fall.inputs["From Max"].default_value = 0.2
    nt.links.new(ln.outputs["Value"], fall.inputs["Value"])
    nz = nt.nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 1.4
    nz.inputs["Detail"].default_value = 3.0
    nt.links.new(tc.outputs["Object"], nz.inputs["Vector"])
    w = nt.nodes.new("ShaderNodeVectorMath")
    w.operation = "ADD"
    nt.links.new(tc.outputs["Object"], w.inputs[0])
    nt.links.new(oi.outputs["Random"], w.inputs[1])
    nt.links.new(w.outputs[0], nz.inputs["Vector"])
    nm = nt.nodes.new("ShaderNodeMapRange")
    nm.inputs["From Min"].default_value = 0.4
    nm.inputs["From Max"].default_value = 0.7
    nt.links.new(nz.outputs["Fac"], nm.inputs["Value"])
    a = nt.nodes.new("ShaderNodeMath")
    a.operation = "MULTIPLY"
    nt.links.new(fall.outputs["Result"], a.inputs[0])
    nt.links.new(nm.outputs["Result"], a.inputs[1])
    sepc = nt.nodes.new("ShaderNodeSeparateColor")
    nt.links.new(oi.outputs["Color"], sepc.inputs["Color"])
    b = nt.nodes.new("ShaderNodeMath")
    b.operation = "MULTIPLY"
    nt.links.new(a.outputs[0], b.inputs[0])
    nt.links.new(sepc.outputs["Red"], b.inputs[1])
    d = nt.nodes.new("ShaderNodeMath")
    d.operation = "MULTIPLY"
    d.inputs[1].default_value = 2.6
    nt.links.new(b.outputs[0], d.inputs[0])
    nt.links.new(d.outputs[0], vol.inputs["Density"])
    nt.links.new(vol.outputs[0], out.inputs["Volume"])
    return m


def plume_ground_hit(s: F.Sample, geom, z_exit_local):
    """Where the plume axis (the thrust line reversed, from the nozzle exit) meets z = 0, and the
    distance along the axis; None if it points up or misses within DUST_MAX_HEIGHT_M."""
    mis = geom["thrust_misalignment_rad"]
    d_body = F.thrust_direction((s.gimbal[0] + mis[0], s.gimbal[1] + mis[1]))
    c = geom["com_offset_m"]
    gp = [g for g in geom["gimbal_point_body_m"]]
    exit_body = [gp[i] - d_body[i] * (-z_exit_local) for i in range(3)]
    del c
    ex = F.q_rotate(s.quat, exit_body)
    exit_w = Vector((s.pos[0] + ex[0], s.pos[1] + ex[1], s.pos[2] + ex[2]))
    a = Vector(F.q_rotate(s.quat, d_body)) * -1.0
    if a.z >= -0.2:
        return None
    dist = exit_w.z / -a.z
    if dist > DUST_MAX_HEIGHT_M:
        return None
    return exit_w + a * dist, dist


def dust_schedule(fl: F.Flight, veh, z_exit_local, frames):
    """Deterministic dust events: (birth frame, center, strength, phase). Strength follows the
    thrust fraction and the plume's distance to the ground."""
    rng = random.Random(20261211)
    events = []
    credit = 0.0
    for f in frames:
        t = f / F.FPS
        s = F.sample(fl, t)
        if s.thrust_n < 500.0:
            continue
        hit = plume_ground_hit(s, fl.geometry, z_exit_local)
        if hit is None:
            continue
        p, dist = hit
        strength = (s.thrust_n / veh.max_thrust_n) * (1.0 - dist / DUST_MAX_HEIGHT_M) ** 1.5
        credit += DUST_EVENTS_PER_S * strength / F.FPS
        if credit >= 1.0:
            credit -= 1.0
            events.append((f, p.copy(), strength, rng.uniform(0, 2 * math.pi), rng.uniform(0.85, 1.15)))
    return events


def wind_integral(fl: F.Flight, t0: float, t1: float):
    """Horizontal displacement of air moving with the logged wind from t0 to t1 [m]."""
    if t1 <= t0:
        return Vector((0, 0, 0))
    n = max(1, int((t1 - t0) * 100))
    dt = (t1 - t0) / n
    x = y = 0.0
    for k in range(n):
        w = F.sample(fl, t0 + (k + 0.5) * dt).wind
        x += w[0] * dt
        y += w[1] * dt
    return Vector((x, y, 0.0))


def build_dust(fl: F.Flight, veh, z_exit_local, frames, f_first, f_last):
    """One volume puff object per puff, keyed over its life only (hidden at scale 0 otherwise).
    Each event's puffs leave its center symmetrically, so their centroid drifts with the wind."""
    events = dust_schedule(fl, veh, z_exit_local, frames)
    mat = dust_material()
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=2, radius=1.0)
    me = bpy.data.meshes.new("HS_dust_puff")
    bm.to_mesh(me)
    bm.free()
    me.materials.append(mat)
    col = bpy.data.collections.new("HS_dust")
    bpy.context.scene.collection.children.link(col)
    life_f = int(DUST_LIFE_S * F.FPS)
    # Wind displacement from each frame to the next, accumulated once.
    wcum = [Vector((0, 0, 0))]
    for f in range(f_first, f_last + life_f + 2):
        wcum.append(wcum[-1] + wind_integral(fl, f / F.FPS, (f + 1) / F.FPS))
    puffs = []
    for e_i, (fb, center, strength, phase, speed_k) in enumerate(events):
        for j in range(DUST_PER_EVENT):
            a = phase + 2 * math.pi * j / DUST_PER_EVENT
            u = Vector((math.cos(a), math.sin(a), 0))
            ob = bpy.data.objects.new(f"HS_dust_{e_i:03d}_{j}", me)
            col.objects.link(ob)
            ob.visible_shadow = False
            fr, locs, scales, cols = [], [], [], []
            for k in range(-1, life_f + 2):
                f = fb + k
                age = max(0.0, k / F.FPS)
                alive = 0 <= k <= life_f
                v0 = (7.0 + 6.0 * strength) * speed_k
                tau = 0.75
                radial = 1.4 + v0 * tau * (1 - math.exp(-age / tau))
                drift = wcum[min(len(wcum) - 1, max(0, f - f_first))] - wcum[max(0, fb - f_first)]
                size = (0.55 + 1.9 * (1 - math.exp(-age / 0.9))) * (0.6 + 0.6 * strength)
                pos = center + u * radial + drift + Vector((0, 0, size * 0.45 + 0.25 * age))
                op = strength * min(1.0, age / 0.2) * max(0.0, 1 - age / DUST_LIFE_S) ** 1.4 if alive else 0.0
                fr.append(f)
                locs.append(tuple(pos))
                sc = size if alive else 0.001
                scales.append((sc, sc, sc * 0.72))
                cols.append((op, 0.0, 0.0, 1.0))
            bake(ob, "location", fr, locs)
            bake(ob, "scale", fr, scales)
            bake(ob, "color", fr, cols)
            # Hidden outside its life (and its first/last key) so nothing lingers at scale 0.
            ob.hide_render = True
            ob.keyframe_insert("hide_render", frame=fb - 2)
            ob.hide_render = False
            ob.keyframe_insert("hide_render", frame=fb - 1)
            ob.keyframe_insert("hide_render", frame=fb + life_f + 1)
            ob.hide_render = True
            ob.keyframe_insert("hide_render", frame=fb + life_f + 2)
            puffs.append(ob)
    return events, puffs


# ---------------------------------------------------------------- cameras

def camera(name, loc, lens, dof_f=None, sensor=36.0):
    cam = bpy.data.cameras.new(name)
    cam.lens = lens
    cam.sensor_width = sensor
    cam.sensor_fit = "HORIZONTAL"
    cam.clip_start = 0.3
    cam.clip_end = 8000.0
    if dof_f:
        cam.dof.use_dof = True
        cam.dof.aperture_fstop = dof_f
    ob = bpy.data.objects.new(name, cam)
    bpy.context.scene.collection.objects.link(ob)
    ob.location = loc
    ob.rotation_mode = "QUATERNION"
    return ob


def look_quat(frm, to):
    return (Vector(to) - Vector(frm)).to_track_quat("-Z", "Y")


def damped_follow(targets, omega, dt):
    """A critically damped second-order follower of a target sequence (a camera operator), from
    rest on the first target. Moves the camera's aim only, never the vehicle."""
    x = Vector(targets[0])
    v = Vector((0, 0, 0))
    out = []
    sub = 10
    h = dt / sub
    for tgt in targets:
        tgt = Vector(tgt)
        for _ in range(sub):
            a = omega * omega * (tgt - x) - 2 * omega * v
            v += a * h
            x += v * h
        out.append(x.copy())
    return out


def centered_smooth(targets, sigma_s, dt):
    """A Gaussian moving average centred on each frame: an operator who anticipates the move,
    so a steady climb or divert has no lag (a causal follower at omega lags 2 v / omega).
    Moves the camera's aim only, never the vehicle."""
    r = int(math.ceil(3 * sigma_s / dt))
    w = [math.exp(-0.5 * (k * dt / sigma_s) ** 2) for k in range(-r, r + 1)]
    n = len(targets)
    out = []
    for i in range(n):
        acc = Vector((0, 0, 0))
        tot = 0.0
        for k, wk in zip(range(-r, r + 1), w):
            j = min(n - 1, max(0, i + k))
            acc += Vector(targets[j]) * wk
            tot += wk
        out.append(acc / tot)
    return out


CAMERAS = cut.CAMERAS  # positions, lenses and f-stops: pure Python, tested


def build_cameras(fl: F.Flight, frames, pads, picture_h: int = PICTURE[1]):
    """picture_h: 860 (the crosswind clip) or cut.SHORT_PICTURE_H (a fault clip's shorter
    picture), whose lenses and shifts cut.camera_setup gives."""
    tp = Vector(pads["TP-1"].position_m)
    cams = {}
    for name, (loc, lens, fstop) in CAMERAS.items():
        cams[name] = camera(f"CAM_{name}", loc, lens, fstop)
        cams[name].data.lens, cams[name].data.shift_y = cut.camera_setup(name, picture_h)
    # Wide: locked off, framing both pads and the whole divert.
    cams["wide"].rotation_quaternion = look_quat(CAMERAS["wide"][0], (20.0, 15.0, 15.0))
    samples = [F.sample(fl, f / F.FPS) for f in frames]
    # Tele: follows the vehicle's middle, low enough to keep the plume and the pad in frame.
    tgt = [Vector(s.pos) + Vector((0, 0, -0.9)) for s in samples]
    aim = centered_smooth(tgt, 0.3, 1.0 / F.FPS)
    q = [tuple(look_quat(CAMERAS["tele"][0], a)) for a in aim]
    bake(cams["tele"], "rotation_quaternion", frames, q)
    focus_t = empty("CAM_tele_focus", None, size=0.2)
    bake(focus_t, "location", frames, [tuple(Vector(s.pos)) for s in samples])
    cams["tele"].data.dof.focus_object = focus_t
    # Pad: low at TP-1, aim between the pad and the vehicle so the pad stays in frame.
    tgt = []
    for s in samples:
        p = Vector(s.pos)
        h = max(0.0, s.altitude_m)
        w = min(1.0, h / 14.0)
        tgt.append(tp.lerp(p, 0.35 + 0.35 * w) + Vector((0, 0, 1.7 + 0.25 * min(h, 8.0))))
    aim = damped_follow(tgt, 2.4, 1.0 / F.FPS)
    q = [tuple(look_quat(CAMERAS["pad"][0], a)) for a in aim]
    bake(cams["pad"], "rotation_quaternion", frames, q)
    focus_p = empty("CAM_pad_focus", None, size=0.2)
    bake(focus_p, "location", frames, [tuple(Vector(s.pos) + Vector((0, 0, -1.5))) for s in samples])
    cams["pad"].data.dof.focus_object = focus_p
    return cams


# ---------------------------------------------------------------- the flight

def key_flight(fl: F.Flight, veh, rk, plume, socks, frames):
    """Keys every moving part at every frame from the logs (see the module docstring)."""
    geom = fl.geometry
    mis = geom["thrust_misalignment_rad"]
    legs_nom = veh.legs_body()
    samples = [F.sample(fl, f / F.FPS) for f in frames]
    bake(rk["root"], "location", frames, [F.to_blender_vec(s.pos) for s in samples])
    bake(rk["root"], "rotation_quaternion", frames,
         F.continuous([F.to_blender_quat(s.quat) for s in samples]))
    bake(rk["ring"], "rotation_euler", frames, [(0.0, s.gimbal[1] + mis[1], 0.0) for s in samples])
    bake(rk["engine"], "rotation_euler", frames, [(s.gimbal[0] + mis[0], 0.0, 0.0) for s in samples])
    for i, foot in enumerate(rk["feet"]):
        vals = []
        for s in samples:
            # The leg's stroke: its compression, straight up in the world, in body axes.
            d = F.q_rotate(F.q_conj(s.quat), (0.0, 0.0, s.compressions[i]))
            vals.append((legs_nom[i][0] + d[0], legs_nom[i][1] + d[1], legs_nom[i][2] + d[2]))
        bake(foot, "location", frames, vals)
    frac = [max(0.0, s.thrust_n / veh.max_thrust_n) for s in samples]
    for name, length in (("core", 0.32 * PLUME_LENGTH_M), ("outer", PLUME_LENGTH_M)):
        ob = plume[name]
        bake(ob, "scale", frames, [(0.85 + 0.15 * x, 0.85 + 0.15 * x, max(1e-3, length * x)) for x in frac])
        bake(ob, "color", frames, [(x, 0.0, 0.0, 1.0) for x in frac])
    bake_data(plume["light"].data, "energy", frames, [2600.0 * x for x in frac])
    for sock in socks:
        vals = []
        for s in samples:
            w = s.wind
            hs = math.hypot(w[0], w[1])
            droop = math.radians(70.0) * max(0.0, 1.0 - hs / 7.7)  # visual: full at 15 kt
            vals.append((0.0, droop, math.atan2(w[1], w[0])))
        bake(sock, "rotation_euler", frames, vals)
    return samples
