"""Mesh, object and material helpers for the procedural model (Blender's Python, bpy + bmesh).

Everything is built from numbers in code: no image textures, no imported assets. The same
script on the same Blender version gives the same scene.
"""

from __future__ import annotations

import math

import bmesh
import bpy
from mathutils import Matrix, Vector

TAU = 2 * math.pi


# ---------------------------------------------------------------- objects

def link(obj, parent=None, coll=None):
    (coll or bpy.context.scene.collection).objects.link(obj)
    if parent is not None:
        obj.parent = parent
    return obj


def empty(name, parent=None, loc=(0, 0, 0), size=0.2, coll=None):
    e = bpy.data.objects.new(name, None)
    e.empty_display_size = size
    e.location = loc
    return link(e, parent, coll)


def mesh_object(name, bm, mat=None, parent=None, loc=(0, 0, 0), smooth=True, sharp_deg=32.0, coll=None):
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    if smooth:
        me.shade_smooth()
        me.set_sharp_from_angle(angle=math.radians(sharp_deg))
    if mat is not None:
        if isinstance(mat, (list, tuple)):
            for m in mat:
                me.materials.append(m)
        else:
            me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    ob.location = loc
    return link(ob, parent, coll)


def bevel(ob, width=0.004, segments=2, angle_deg=30.0):
    m = ob.modifiers.new("Bevel", "BEVEL")
    m.width = width
    m.segments = segments
    m.limit_method = "ANGLE"
    m.angle_limit = math.radians(angle_deg)
    m.harden_normals = True
    m.use_clamp_overlap = True
    return m


# ---------------------------------------------------------------- bmesh builders

def lathe(profile, segments=96, cap_bottom=False, cap_top=False, mat_index=None, phase=0.0):
    """Surface of revolution about +Z through (r, z) points, bottom to top. r = 0 points close
    the surface at the axis. mat_index: optional per-span material indices (len(profile) - 1)."""
    bm = bmesh.new()
    rings = []
    for (r, z) in profile:
        if r <= 1e-9:
            rings.append([bm.verts.new((0.0, 0.0, z))])
        else:
            rings.append([bm.verts.new((r * math.cos(phase + TAU * k / segments),
                                        r * math.sin(phase + TAU * k / segments), z))
                          for k in range(segments)])
    for j in range(len(rings) - 1):
        a, b = rings[j], rings[j + 1]
        faces = []
        if len(a) == 1 and len(b) == 1:
            continue
        if len(a) == 1:
            for k in range(segments):
                faces.append(bm.faces.new((a[0], b[k], b[(k + 1) % segments])))
        elif len(b) == 1:
            for k in range(segments):
                faces.append(bm.faces.new((a[k], a[(k + 1) % segments], b[0])))
        else:
            for k in range(segments):
                faces.append(bm.faces.new((a[k], a[(k + 1) % segments], b[(k + 1) % segments], b[k])))
        if mat_index is not None:
            for f in faces:
                f.material_index = mat_index[j]
    if cap_bottom and len(rings[0]) > 1:
        bm.faces.new(list(reversed(rings[0])))
    if cap_top and len(rings[-1]) > 1:
        bm.faces.new(rings[-1])
    bm.normal_update()
    return bm


def round_profile(points, radius=0.004, steps=3):
    """Rounds the interior corners of an (r, z) polyline with small arcs (a lathe bevel)."""
    out = [points[0]]
    for i in range(1, len(points) - 1):
        p0, p1, p2 = Vector(points[i - 1]), Vector(points[i]), Vector(points[i + 1])
        d0, d1 = (p0 - p1), (p2 - p1)
        if d0.length < 1e-9 or d1.length < 1e-9:
            out.append(points[i])
            continue
        rr = min(radius, d0.length * 0.45, d1.length * 0.45)
        a, b = p1 + d0.normalized() * rr, p1 + d1.normalized() * rr
        for s in range(steps + 1):
            u = s / steps
            q = (1 - u) ** 2 * a + 2 * (1 - u) * u * p1 + u ** 2 * b  # quadratic Bezier
            out.append((max(0.0, q.x), q.y))
    out.append(points[-1])
    return out


def box(size, center=(0, 0, 0)):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=Vector(size), verts=bm.verts)
    bmesh.ops.translate(bm, vec=Vector(center), verts=bm.verts)
    return bm


def tube(p0, p1, r, segments=24, r1=None, caps=True):
    """A cylinder (or cone frustum, r1) from p0 to p1."""
    p0, p1 = Vector(p0), Vector(p1)
    d = p1 - p0
    L = d.length
    bm = lathe([(r, 0.0), (r if r1 is None else r1, L)], segments, cap_bottom=caps, cap_top=caps)
    rot = d.to_track_quat("Z", "Y").to_matrix().to_4x4()
    bmesh.ops.transform(bm, matrix=Matrix.Translation(p0) @ rot, verts=bm.verts)
    return bm


def torus(R, r, z=0.0, segments=96, minor=12):
    bm = bmesh.new()
    rings = []
    for k in range(segments):
        a = TAU * k / segments
        c, s = math.cos(a), math.sin(a)
        ring = []
        for j in range(minor):
            b = TAU * j / minor
            rr = R + r * math.cos(b)
            ring.append(bm.verts.new((rr * c, rr * s, z + r * math.sin(b))))
        rings.append(ring)
    for k in range(segments):
        a, b = rings[k], rings[(k + 1) % segments]
        for j in range(minor):
            bm.faces.new((a[j], b[j], b[(j + 1) % minor], a[(j + 1) % minor]))
    bm.normal_update()
    return bm


def merge(*bms):
    """Joins bmeshes (each consumed) into one."""
    out = bmesh.new()
    for b in bms:
        me = bpy.data.meshes.new("tmp")
        b.to_mesh(me)
        b.free()
        out.from_mesh(me)
        bpy.data.meshes.remove(me)
    return out


def transformed(bm, matrix):
    bmesh.ops.transform(bm, matrix=matrix, verts=bm.verts)
    return bm


def rot_z(a):
    return Matrix.Rotation(a, 4, "Z")


# ---------------------------------------------------------------- materials

def _bsdf(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    p = nt.nodes.get("Principled BSDF")
    return m, nt, p


def _set(p, **kw):
    names = {"base": "Base Color", "metal": "Metallic", "rough": "Roughness", "coat": "Coat Weight",
             "coat_rough": "Coat Roughness", "aniso": "Anisotropic", "spec": "Specular IOR Level",
             "emit": "Emission Color", "emit_strength": "Emission Strength", "alpha": "Alpha"}
    for k, v in kw.items():
        p.inputs[names[k]].default_value = v


def _noise(nt, scale, detail=6.0, rough=0.55, coord="Object"):
    tc = nt.nodes.new("ShaderNodeTexCoord")
    n = nt.nodes.new("ShaderNodeTexNoise")
    n.inputs["Scale"].default_value = scale
    n.inputs["Detail"].default_value = detail
    n.inputs["Roughness"].default_value = rough
    nt.links.new(tc.outputs[coord], n.inputs["Vector"])
    return n, tc


def mix_rgba(nt):
    """A Mix node in colour mode, with its colour sockets: (node, A, B, factor, result)."""
    mx = nt.nodes.new("ShaderNodeMix")
    mx.data_type = "RGBA"
    ins = {i.identifier: i for i in mx.inputs}
    outs = {o.identifier: o for o in mx.outputs}
    return mx, ins["A_Color"], ins["B_Color"], ins["Factor_Float"], outs["Result_Color"]


def _map(nt, src, a, b, c, d):
    mr = nt.nodes.new("ShaderNodeMapRange")
    mr.inputs["From Min"].default_value = a
    mr.inputs["From Max"].default_value = b
    mr.inputs["To Min"].default_value = c
    mr.inputs["To Max"].default_value = d
    nt.links.new(src, mr.inputs["Value"])
    return mr.outputs["Result"]


def painted(name, color, rough=0.38, soot_below=None, soot_span=0.6, grime=0.06):
    """Painted metal: a slightly uneven gloss, faint grime, and optional soot toward the base
    (object-space z below soot_below, the engine's end of the vehicle)."""
    m, nt, p = _bsdf(name)
    _set(p, base=(*color, 1), metal=0.0, rough=rough, coat=0.25, coat_rough=0.25)
    n, tc = _noise(nt, 18.0)
    nt.links.new(_map(nt, n.outputs["Fac"], 0.3, 0.7, rough * 0.8, rough * 1.35), p.inputs["Roughness"])
    col, ca, cb, cf, cres = mix_rgba(nt)
    ca.default_value = (*color, 1)
    cb.default_value = (color[0] * 0.55, color[1] * 0.53, color[2] * 0.5, 1)
    n2, _ = _noise(nt, 3.5, 4.0, 0.6)
    fac = _map(nt, n2.outputs["Fac"], 0.55, 0.75, 0.0, grime)
    if soot_below is not None:
        sep = nt.nodes.new("ShaderNodeSeparateXYZ")
        nt.links.new(tc.outputs["Object"], sep.inputs["Vector"])
        s = _map(nt, sep.outputs["Z"], soot_below, soot_below - soot_span, 0.0, 0.92)
        n3, _ = _noise(nt, 6.0, 5.0, 0.65)
        streak = _map(nt, n3.outputs["Fac"], 0.35, 0.65, 0.55, 1.15)
        mul = nt.nodes.new("ShaderNodeMath")
        mul.operation = "MULTIPLY"
        mul.use_clamp = True
        nt.links.new(s, mul.inputs[0])
        nt.links.new(streak, mul.inputs[1])
        add = nt.nodes.new("ShaderNodeMath")
        add.operation = "MAXIMUM"
        nt.links.new(fac, add.inputs[0])
        nt.links.new(mul.outputs[0], add.inputs[1])
        fac = add.outputs[0]
        cb.default_value = (0.035, 0.032, 0.03, 1)
    nt.links.new(fac, cf)
    nt.links.new(cres, p.inputs["Base Color"])
    return m


def metal(name, color=(0.80, 0.80, 0.82), rough=0.28, aniso=0.0, heat=None, soot=None):
    """Bare metal. heat: (z_hot, z_cool) object-space span for heat tint (straw, bronze, blue);
    soot: (z_from, z_to) darkening."""
    m, nt, p = _bsdf(name)
    _set(p, base=(*color, 1), metal=1.0, rough=rough, aniso=aniso)
    n, tc = _noise(nt, 40.0, 4.0, 0.5)
    nt.links.new(_map(nt, n.outputs["Fac"], 0.3, 0.7, rough * 0.75, rough * 1.3), p.inputs["Roughness"])
    if heat is not None:
        sep = nt.nodes.new("ShaderNodeSeparateXYZ")
        nt.links.new(tc.outputs["Object"], sep.inputs["Vector"])
        ramp = nt.nodes.new("ShaderNodeValToRGB")
        cr = ramp.color_ramp
        cr.elements[0].position = 0.0
        cr.elements[0].color = (*color, 1)
        cr.elements[1].position = 1.0
        cr.elements[1].color = (0.20, 0.18, 0.30, 1)
        for pos, c in [(0.22, (0.86, 0.70, 0.42)), (0.45, (0.62, 0.36, 0.20)), (0.68, (0.36, 0.22, 0.42)),
                       (0.85, (0.24, 0.30, 0.55))]:
            e = cr.elements.new(pos)
            e.color = (*c, 1)
        nt.links.new(_map(nt, sep.outputs["Z"], heat[1], heat[0], 0.0, 1.0), ramp.inputs["Fac"])
        last = ramp.outputs["Color"]
        if soot is not None:
            mix, ma, mb, mf, mres = mix_rgba(nt)
            nt.links.new(last, ma)
            mb.default_value = (0.03, 0.028, 0.026, 1)
            nt.links.new(_map(nt, sep.outputs["Z"], soot[0], soot[1], 0.0, 0.85), mf)
            last = mres
        nt.links.new(last, p.inputs["Base Color"])
    return m


def composite(name, color=(0.035, 0.037, 0.04), rough=0.42):
    """Carbon composite: dark, a fine woven sheen (two crossed waves) under a clear coat."""
    m, nt, p = _bsdf(name)
    _set(p, base=(*color, 1), metal=0.0, rough=rough, coat=0.6, coat_rough=0.12)
    tc = nt.nodes.new("ShaderNodeTexCoord")
    w1 = nt.nodes.new("ShaderNodeTexWave")
    w1.inputs["Scale"].default_value = 160.0
    w1.wave_type = "BANDS"
    w1.bands_direction = "DIAGONAL"
    nt.links.new(tc.outputs["Object"], w1.inputs["Vector"])
    nt.links.new(_map(nt, w1.outputs["Fac"], 0.0, 1.0, rough * 0.7, rough * 1.25), p.inputs["Roughness"])
    return m


def rubber(name, color=(0.02, 0.02, 0.02)):
    m, nt, p = _bsdf(name)
    _set(p, base=(*color, 1), metal=0.0, rough=0.75)
    return m


def foil(name, color=(0.85, 0.66, 0.30)):
    """Crinkled thermal blanket foil."""
    m, nt, p = _bsdf(name)
    _set(p, base=(*color, 1), metal=1.0, rough=0.22)
    n, _ = _noise(nt, 26.0, 8.0, 0.7)
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.45
    bump.inputs["Distance"].default_value = 0.004
    nt.links.new(n.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], p.inputs["Normal"])
    return m


def emissive(name, color, strength):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    for n in list(nt.nodes):
        nt.nodes.remove(n)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*color, 1)
    em.inputs["Strength"].default_value = strength
    nt.links.new(em.outputs[0], out.inputs["Surface"])
    return m
