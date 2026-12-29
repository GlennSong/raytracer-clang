"""Write a rigged character, or one of its dances, from a Blender file to the .glb the engine reads.

The Blender file is a "phone" file: a plain skeleton (no controls) and one mesh with its pictures already baked.
It is only read, never saved. Nothing here knows which character it is; the paths say.

    BLENDER=/Applications/Blender.app/Contents/MacOS/Blender
    SRC=~/Blender/Catherine/phone/gabriela-1-v18.blend

    # the character, standing as at the action's first frame (a clip called "stand"): about 10 s
    $BLENDER -b $SRC -P tools/export_character.py -- character assets/characters/catherine/catherine.glb

    # a dance alone, no mesh or pictures (every frame of every bone): a minute or more, so only when the dance changes
    $BLENDER -b $SRC -P tools/export_character.py -- dance assets/characters/catherine/gabriela-1.glb

The two can run at the same time. The .glb files stay out of git (.gitignore); character.lua beside them says how the
engine uses them.
"""
import os
import sys
import time

import bpy


def fail(why):
    print("export_character:", why)
    sys.exit(1)


args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if len(args) != 2 or args[0] not in ("character", "dance"):
    fail("wanted: -- character|dance OUT.glb")
what, out = args[0], os.path.abspath(os.path.expanduser(args[1]))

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
bpy.ops.export_scene.gltf(
    filepath=out, export_format="GLB", use_selection=True, export_yup=True,
    export_skins=True, export_influence_nb=4, export_def_bones=False, export_morph=False,
    export_animations=True, export_animation_mode="ACTIVE_ACTIONS", export_nla_strips_merged_animation_name=name,
    export_frame_range=True, export_force_sampling=True, export_optimize_animation_size=True)
print("WROTE %s: %s '%s', frames %d to %d, %d bones, %.1f MB in %.0f s" % (
    out, what, name, first, last, len(rig.data.bones), os.path.getsize(out) / 1e6, time.time() - began))
