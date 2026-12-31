"""Write a rigged character, or one of its dances, from a Blender file to the .glb the engine reads.

The Blender file is a "phone" file: a plain skeleton (no controls) and one mesh with its pictures already baked.
It is only read, never saved. Nothing here knows which character it is; the paths say.

    BLENDER=/Applications/Blender.app/Contents/MacOS/Blender
    SRC=...   # for Catherine, what tools/standard_character.py writes: her phone file on the shared bones

    # the character, standing as at the action's first frame (a clip called "stand"): about 10 s
    $BLENDER -b $SRC -P tools/export_character.py -- character assets/characters/catherine/catherine.glb "Phone hair" \
        --over "Phone leather" "Phone stockings"

    # (the names after the file are materials painted with strands: which way they run is read off the picture and
    #  written beside each vertex as _STRAND, so the engine can stretch a highlight across them. --over: where the first
    #  material lies on the second it moves with it, or her boots cut into her thighs when her knees fold)

    # a dance alone, no mesh or pictures (every frame of every bone): a minute or more, so only when the dance changes
    $BLENDER -b $SRC -P tools/export_character.py -- dance assets/characters/catherine/gabriela-1.glb

The two can run at the same time. The .glb files stay out of git (.gitignore); character.lua beside them says how the
engine uses them.
"""
import heapq
import os
import sys
import time

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree
from mathutils.interpolate import poly_3d_calc


def fail(why):
    print("export_character:", why)
    sys.exit(1)


def colour_picture(material):
    """The picture a material's colour comes from, as brightness by [row, column], row 0 at v = 0."""
    shader = next((n for n in material.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
    links = list(shader.inputs["Base Color"].links) if shader else []
    while links:                                   # back through whatever mixes it, to the picture
        node = links.pop(0).from_node
        if node.type == "TEX_IMAGE" and node.image:
            wide, high = node.image.size
            rgba = np.empty(wide * high * 4, np.float32)
            node.image.pixels.foreach_get(rgba)
            return rgba.reshape(high, wide, 4)[..., :3] @ np.float32([0.3, 0.6, 0.1])
        links += [link for socket in node.inputs for link in socket.links]
    fail("the material '%s' has no colour picture to read strands from" % material.name)


def write_strands(mesh, names):
    """Which way the painted strands run at each vertex of the materials `names`, as the attribute _STRAND.

    A strand is a line and not an arrow, so directions are gathered as d * d-transposed, which is the same for d and -d.
    Afterwards neighbours are made to agree on which end is which: between two that point opposite ways a renderer's
    blend would pass through nothing.
    """
    mesh.calc_loop_triangles()
    tris, count = mesh.loop_triangles, len(mesh.vertices)
    corner, loop, wears = np.empty(len(tris) * 3, np.int32), np.empty(len(tris) * 3, np.int32), np.empty(len(tris), np.int32)
    tris.foreach_get("vertices", corner)
    tris.foreach_get("loops", loop)
    tris.foreach_get("material_index", wears)
    corner, loop = corner.reshape(-1, 3), loop.reshape(-1, 3)
    at, normal = np.empty(count * 3), np.empty(count * 3)
    mesh.vertices.foreach_get("co", at)
    mesh.vertices.foreach_get("normal", normal)
    at, normal = at.reshape(-1, 3), normal.reshape(-1, 3)
    uv = np.empty(len(mesh.loops) * 2)
    mesh.uv_layers.active.data.foreach_get("uv", uv)
    uv = uv.reshape(-1, 2)

    gathered = np.zeros((count, 3, 3))
    beside = [dict() for _ in range(count)]
    chosen = np.zeros(count, bool)
    for name in names:
        index = mesh.materials.find(name)
        if index < 0:
            fail("the mesh has no material '%s'" % name)
        light = colour_picture(mesh.materials[index])
        high, wide = light.shape
        for t in np.flatnonzero(wears == index):
            v = corner[t]
            chosen[v] = True
            for a, b in ((0, 1), (1, 2), (2, 0)):
                beside[v[a]][int(v[b])] = beside[v[b]][int(v[a])] = True
            p = uv[loop[t]] * (wide, high) - 0.5
            e = np.array((p[1] - p[0], p[2] - p[0]))
            area = np.linalg.det(e)
            if abs(area) < 1e-6:
                continue
            # the picture's slopes at the pixels inside the triangle (its middle, when it is too small to hold one)
            lo, hi = np.floor(p.min(0)).astype(int), np.ceil(p.max(0)).astype(int) + 1
            x, y = (g.ravel() for g in np.meshgrid(np.arange(lo[0], hi[0]), np.arange(lo[1], hi[1])))
            inside = np.linalg.solve(e.T, np.array((x - p[0, 0], y - p[0, 1])))
            keep = (inside[0] >= 0) & (inside[1] >= 0) & (inside.sum(0) <= 1)
            x, y = (x[keep], y[keep]) if keep.any() else np.round(p.mean(0)).astype(int).reshape(2, 1)
            x, y = np.clip(x, 1, wide - 2), np.clip(y, 1, high - 2)
            gx, gy = light[y, x + 1] - light[y, x - 1], light[y + 1, x] - light[y - 1, x]
            slopes = np.array(((gx @ gx, gx @ gy), (gx @ gy, gy @ gy)), np.float64)
            size, axes = np.linalg.eigh(slopes)
            if size.sum() < 1e-9:
                continue
            clear = (size[1] - size[0]) / size.sum()         # 1: all one way; 0: no way in particular
            sides = np.array((at[v[1]] - at[v[0]], at[v[2]] - at[v[0]]))
            along = axes[:, 0] @ np.linalg.solve(e, sides)   # brightness changes least along a strand
            length = np.linalg.norm(along)
            if length < 1e-12:
                continue
            along /= length
            gathered[v] += clear * np.linalg.norm(np.cross(*sides)) * np.outer(along, along)

    # Each vertex leans on its neighbours, so one with no clear paint takes theirs
    who = np.flatnonzero(chosen)
    for _ in range(4):
        gathered[who] = [gathered[i] + 0.5 * sum(gathered[j] for j in beside[i]) / len(beside[i]) for i in who]
    strand = np.zeros((count, 3))
    for i in who:
        flat = np.eye(3) - np.outer(normal[i], normal[i])
        strand[i] = np.linalg.eigh(flat @ gathered[i] @ flat)[1][:, 2]

    # Which end is which: outward from one vertex of each piece, always over the pair that agree best
    done = np.zeros(count, bool)
    for start in who:
        if done[start]:
            continue
        ahead = [(0.0, int(start), int(start))]
        while ahead:
            _, here, before = heapq.heappop(ahead)
            if done[here]:
                continue
            done[here] = True
            if strand[here] @ strand[before] < 0:
                strand[here] = -strand[here]
            for j in beside[here]:
                if not done[j]:
                    heapq.heappush(ahead, (-abs(float(strand[here] @ strand[j])), j, here))

    out = strand[:, (0, 2, 1)] * (1, 1, -1)      # glTF has y up; the exporter turns positions, but not an extra like this
    mesh.attributes.new("_STRAND", "FLOAT_VECTOR", "POINT").data.foreach_set("vector", out.astype(np.float32).ravel())
    print("strands: %d vertices of %s" % (len(who), ", ".join(names)))


def wear_together(body, outer, inner):
    """Where the material `outer` lies on `inner` (a boot on a stocking), the outer goes with the bones as the inner does.

    Two layers a few millimetres apart that follow a joint in different shares pass through each other when it folds.
    All of the inner's shares within LIES of it, its own again beyond LEAVES (metres), and in between some of each.
    """
    LIES, LEAVES = 0.015, 0.045
    mesh = body.data
    index = [mesh.materials.find(name) for name in (outer, inner)]
    if min(index) < 0:
        fail("the mesh has no material '%s'" % (outer, inner)[index.index(-1)])
    mesh.calc_loop_triangles()
    under = [tuple(t.vertices) for t in mesh.loop_triangles if t.material_index == index[1]]
    over = sorted({v for p in mesh.polygons if p.material_index == index[0] for v in p.vertices} - {v for t in under for v in t})
    at = [body.matrix_world @ v.co for v in mesh.vertices]
    tree = BVHTree.FromPolygons(at, under)
    shares = [{g.group: g.weight for g in v.groups} for v in mesh.vertices]
    changed = 0
    for v in over:
        near, _, which, far = tree.find_nearest(at[v], LEAVES)
        if near is None:
            continue
        part = min(1.0, (LEAVES - far) / (LEAVES - LIES))
        part = part * part * (3 - 2 * part)
        corners = under[which]
        theirs = {}
        for corner, much in zip(corners, poly_3d_calc([at[c] for c in corners], near)):
            for group, weight in shares[corner].items():
                theirs[group] = theirs.get(group, 0.0) + much * weight
        for group in set(theirs) | set(shares[v]):
            body.vertex_groups[group].add([v], (1 - part) * shares[v].get(group, 0.0) + part * theirs.get(group, 0.0), "REPLACE")
        changed += 1
    print("worn together: %d vertices of %s go with %s" % (changed, outer, inner))


args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
over_under = []
while "--over" in args:
    k = args.index("--over")
    if len(args) < k + 3:
        fail("wanted two materials after --over: the outer and the inner")
    over_under.append((args[k + 1], args[k + 2]))
    del args[k:k + 3]
if len(args) < 2 or args[0] not in ("character", "dance") or (args[0] == "dance" and (len(args) > 2 or over_under)):
    fail("wanted: -- character OUT.glb [MATERIAL WITH STRANDS ...] [--over OUTER INNER] | dance OUT.glb")
what, out, stranded = args[0], os.path.abspath(os.path.expanduser(args[1])), args[2:]

# the mesh that wears a skeleton, and that skeleton
worn = [(o, m.object) for o in bpy.context.scene.objects if o.type == "MESH"
        for m in o.modifiers if m.type == "ARMATURE" and m.object]
skeletons = {rig.name for _, rig in worn}
if len(skeletons) != 1:
    fail("wanted one skeleton wearing a mesh, found %s" % (sorted(skeletons) or "none"))
rig = worn[0][1]
if not (rig.animation_data and rig.animation_data.action):
    fail("the skeleton '%s' has no action to pose it" % rig.name)

scene = bpy.context.scene
first, last = (int(round(f)) for f in rig.animation_data.action.frame_range)
if what == "character":
    last = first + 1          # a clip needs two frames to have a length
scene.frame_start, scene.frame_end = first, last
scene.frame_set(first)

chosen = {rig} | ({mesh for mesh, _ in worn} if what == "character" else set())
for o in scene.objects:
    if o in chosen:
        o.hide_set(False)
    o.select_set(o in chosen)
bpy.context.view_layer.objects.active = rig

name = "stand" if what == "character" else os.path.splitext(os.path.basename(out))[0]
os.makedirs(os.path.dirname(out), exist_ok=True)
began = time.time()
if stranded:
    if len(worn) != 1:
        fail("strands are read from one mesh, found %d" % len(worn))
    write_strands(worn[0][0].data, stranded)
for outer, inner in over_under:
    if len(worn) != 1:
        fail("layers are read from one mesh, found %d" % len(worn))
    wear_together(worn[0][0], outer, inner)
# (export_extras: the skeleton's own notes go along. One is `skeleton_standard`, which version of the shared bones it has:
# the engine plays a dance only on the version it was made for)
bpy.ops.export_scene.gltf(
    filepath=out, export_format="GLB", use_selection=True, export_yup=True, export_extras=True,
    export_skins=True, export_influence_nb=4, export_def_bones=False, export_morph=False,
    export_attributes=bool(stranded),
    export_animations=True, export_animation_mode="ACTIVE_ACTIONS", export_nla_strips_merged_animation_name=name,
    export_frame_range=True, export_force_sampling=True, export_optimize_animation_size=True)
print("WROTE %s: %s '%s', frames %d to %d, %d bones, %.1f MB in %.0f s" % (
    out, what, name, first, last, len(rig.data.bones), os.path.getsize(out) / 1e6, time.time() - began))
