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
  -- What is changed from the file, by its material's name. `coat` is a clear coat, 0 none to 1 all over, with a roughness
  -- of its own; `roughness` multiplies the picture's. The phone app's amounts (Finish.swift), but for the hair's. Not
  -- here: the visor's patent and her eyes, whose full coats come with the file.
  -- `strand_stretch`, 0 to 1, draws a highlight out across the strands into a band; the roughness is then the one along
  -- them. A hair is smooth along its length: at the phone's 0.9 and 0.6 the band was too faint to see.
  materials = {
    ["Phone dress"] = { roughness = 0.8, coat = 0.5, coat_roughness = 0.25 },
    ["Phone leather"] = { roughness = 0.8, coat = 0.5, coat_roughness = 0.25 },
    ["Phone hair"] = { coat = 0, roughness = 0.5, strand_stretch = 0.8 },
  },
}
