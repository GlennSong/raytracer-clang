-- CATHERINE (src/engine/anim/character_kit.h): one particular person, drawn as she was made, not a set of parts to deal
-- people from. Her model stays out of git: tools/export_character.py writes catherine.glb here from her Blender file.
-- Without it, a level she stands in opens without her and the log says so.

character = {
  rig = "mixamo",                 -- how her bones are named (rigs.lua)
  forward = "+z",
  bodies = { adult = "catherine.glb" },
  as_made = true,                 -- every mesh, in the file's own materials and pictures
  height = 1.911,                 -- m, to the top of her cap: 6'0" of her and 4.5 % of cap, as the phone app has her
  clips = { stand = "stand" },
}
