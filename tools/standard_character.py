"""Put a character and a dance on the bones every character shares, as the plain .blend that export_character.py reads.

What is wanted is spread over three files, all of the same body, point for point:

    LOOK.blend     the mesh with its materials and textures (a phone file, whose skeleton may be an older one)
    MASTER.blend   the shared skeleton, and which bones each point follows (~/Blender/pipeline/assets/characters/...)
    DANCE.usdz     the movement, already on the shared skeleton (virtual-set's phone file)

    BLENDER=/Applications/Blender.app/Contents/MacOS/Blender
    $BLENDER -b --factory-startup LOOK.blend -P tools/standard_character.py -- MASTER.blend DANCE.usdz OUT.blend

None of the three is changed. Nothing here knows which character it is.

The dance's bones are not used, only its movement: Blender's USD import makes bones that share a place (the 8 of an
eyelid) without a length, and loses which way they point. The movement itself is measured from the file's own rest pose,
so on the master's bones, whose rest pose is the same, it is right.
"""
import os
import sys

import bpy
import numpy as np

PREFIX = "mixamorig"


def fail(why):
    print("standard_character:", why)
    sys.exit(1)


def short(name):
    """A bone's name without its prefix: USD has no ':' in names and writes '_'."""
    return name[len(PREFIX) + 1:] if name.startswith(PREFIX) else name


def worn_skeleton(objects):
    """The skeleton with the shared bones among `objects`, and the one mesh that wears it."""
    rigs = [o for o in objects if o.type == "ARMATURE" and any(short(b.name) == "LeftForeArm" for b in o.data.bones)]
    worn = [(o, m.object) for o in objects if o.type == "MESH" for m in o.modifiers if m.type == "ARMATURE" and m.object in rigs]
    if len(worn) != 1:
        fail("wanted one mesh on one skeleton, found %s" % [(o.name, r.name) for o, r in worn])
    return worn[0][1], worn[0][0]


def points(mesh):
    at = np.empty(len(mesh.data.vertices) * 3)
    mesh.data.vertices.foreach_get("co", at)
    return at.reshape(-1, 3) @ np.array(mesh.matrix_world)[:3, :3].T


def curves(rig):
    """The animation curves of a skeleton's action, wherever this version of Blender keeps them."""
    action, slot = rig.animation_data.action, rig.animation_data.action_slot
    return next(bag.fcurves for layer in action.layers for strip in layer.strips for bag in strip.channelbags if bag.slot == slot)


args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if len(args) != 3:
    fail("wanted: LOOK.blend -P standard_character.py -- MASTER.blend DANCE.usdz OUT.blend")
master_file, dance_file, out = (os.path.abspath(os.path.expanduser(a)) for a in args)

scene = bpy.context.scene
rig, mesh = worn_skeleton(scene.objects)
fps, base = scene.render.fps, scene.render.fps_base
parents = {short(b.name): short(b.parent.name) if b.parent else None for b in rig.data.bones}

# The master's skeleton and weights
with bpy.data.libraries.load(master_file) as (there, here):
    here.objects = there.objects
master_rig, master_mesh = worn_skeleton([o for o in here.objects if o])
if len(master_mesh.data.vertices) != len(mesh.data.vertices) or np.abs(points(master_mesh) - points(mesh)).max() > 1e-5:
    fail("%s and %s are not the same body, point for point" % (os.path.basename(master_file), bpy.data.filepath))
bones = {short(b.name): (b.matrix_local.copy(), b.length, short(b.parent.name) if b.parent else None)
         for b in master_rig.data.bones if b.use_deform}      # (its helper bones move nothing)
weights = {}
group_names = {g.index: short(g.name) for g in master_mesh.vertex_groups}
for v in master_mesh.data.vertices:
    for g in v.groups:
        if g.weight > 0 and group_names[g.group] in bones:
            weights.setdefault(group_names[g.group], []).append((v.index, g.weight))
kept = {k: master_rig[k] for k in ("skeleton_standard", "forearm_twist") if k in master_rig}

# The dance's movement
before = set(bpy.data.objects)
bpy.ops.wm.usd_import(filepath=dance_file)
imported = [o for o in bpy.data.objects if o not in before]
dance_rig, _ = worn_skeleton(imported)
missing = set(bones) ^ {short(b.name) for b in dance_rig.data.bones}
if missing:
    fail("the dance and the master have different bones: %s" % sorted(missing))
movement = {}
for c in curves(dance_rig):
    owner, _, channel = c.data_path.rpartition("\"].")
    keys = np.empty(len(c.keyframe_points) * 2)
    c.keyframe_points.foreach_get("co", keys)
    movement[(short(owner.split("[\"")[1]), channel, c.array_index)] = keys

# The bones, in the look's own skeleton. The master hangs a skirt by constraints, so a bone that has no parent there hangs
# from what it hung from before.
bpy.ops.object.select_all(action="DESELECT")
rig.hide_set(False)
rig.select_set(True)
bpy.context.view_layer.objects.active = rig
rig.animation_data_clear()
bpy.ops.object.mode_set(mode="EDIT")
edit = rig.data.edit_bones
for b in list(edit):
    edit.remove(b)
for name, (matrix, length, _) in bones.items():
    b = edit.new("%s:%s" % (PREFIX, name))
    b.head, b.tail = (0, 0, 0), (0, max(length, 1e-3), 0)
    b.matrix = matrix
    b.use_deform = True
for name, (_, _, parent) in bones.items():
    parent = parent or parents.get(name)
    if parent:
        edit["%s:%s" % (PREFIX, name)].parent = edit["%s:%s" % (PREFIX, parent)]
bpy.ops.object.mode_set(mode="OBJECT")
for p in rig.pose.bones:
    p.rotation_mode = "QUATERNION"
    p.matrix_basis.identity()
for k, value in kept.items():
    rig[k] = value

mesh.vertex_groups.clear()
for name, follows in weights.items():
    group = mesh.vertex_groups.new(name="%s:%s" % (PREFIX, name))
    for index, weight in follows:
        group.add((index,), weight, "REPLACE")

action = bpy.data.actions.new("dance")
rig.animation_data_create().action = action
slot = action.slots.new(id_type="OBJECT", name=rig.name)
rig.animation_data.action_slot = slot
bag = action.layers.new("dance").strips.new(type="KEYFRAME").channelbag(slot, ensure=True)
for (name, channel, index), keys in movement.items():
    c = bag.fcurves.new('pose.bones["%s:%s"].%s' % (PREFIX, name, channel), index=index)
    c.keyframe_points.add(len(keys) // 2)
    c.keyframe_points.foreach_set("co", keys)
    c.keyframe_points.foreach_set("interpolation", [1] * (len(keys) // 2))      # straight lines between the keys
    c.update()

for o in imported + [o for o in here.objects if o]:
    bpy.data.objects.remove(o)
scene.render.fps, scene.render.fps_base = fps, base
scene.frame_start, scene.frame_end = (int(round(f)) for f in action.frame_range)
bpy.data.orphans_purge(do_recursive=True)
bpy.ops.wm.save_as_mainfile(filepath=out)
print("WROTE %s: %d bones, frames %d to %d at %g a second, %s" % (
    out, len(bones), scene.frame_start, scene.frame_end, fps / base, kept))
