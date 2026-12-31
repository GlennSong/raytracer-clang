-- CATHERINE (src/engine/anim/character_kit.h): one particular person, drawn as she was made, not a set of parts to deal
-- people from. Her model stays out of git: tools/export_character.py writes catherine.glb here from her Blender file.
-- Without it, a level she stands in opens without her and the log says so.

character = {
  rig = "mixamo",                 -- how her bones are named (rigs.lua)
  forward = "+z",
  bodies = { adult = "catherine.glb" },
  as_made = true,                 -- every mesh, in the file's own materials and pictures
  height = 1.911,                 -- m, to the top of her cap: 6'0" of her and 4.5 % of cap, as the phone app has her
  stride = 30,                    -- degrees her thighs open in a walk or a run made for others: her dress is tight (ADR-0825)
  gives = 45,                     -- ...and the furthest it lets them, when she puts a foot out to stay up (ADR-0834)
  -- Her bones that no other character has, by how their names begin. Those everyone shares are sorted in rigs.lua.
  sets = {
    -- Her hair: ten locks, each a chain of two or three bones, springing back to how it is styled (ADR-0826). `spring` and
    -- `tip`: how many times a second it would swing about there, at the root and at the end. `strays`: the furthest it gets
    -- from there, as a share of how far down the lock it is. `damping`: how soon it is still again (a second). `thick`: how
    -- far it stays off her body (m). `bend`: how much a lock gives to being bent (0: not at all).
    hair = { bones = "Hair", soft = { spring = 8, tip = 4, strays = 0.6, damping = 12, thick = 0.012, bend = 0.00005 } },
    -- Her skirt goes with her legs where no clip moves it (ADR-0825), and is one net of four rows of twenty bones, the
    -- waist's first (ADR-0826). `along`, `across`: how much it gives, down and sideways: it crumples. `on`: what
    -- of her it lies on (rigs.solids). Not her hands: under one, so tight a skirt has nowhere to go, and leaps out from it.
    -- `sinks`: the furthest it goes in (m), so that it spans the gap between her thighs.
    skirt = { bones = "Skirt", with_thighs = true,
              soft = { rows = { "Skirt4_", "Skirt3_", "Skirt2_", "Skirt1_" }, on = { "hips", "thigh.L", "thigh.R", "shin.L", "shin.R" },
                       spring = 14, tip = 8, strays = 0.4, sinks = 0.01, damping = 12, thick = 0.008,
                       along = 0.001, across = 0.001, bend = 0.0005 } },
    -- The pulls of her front zip, at the collar and the hem, swing (ADR-0826). `away`: out from the dress behind them, as she
    -- was modelled. How far each goes, in degrees: `behind` into the dress, `lift` out from it, `side` to either side.
    -- `damping`: 0 swings for ever, 1 not once past the middle. All but `lift` are the phone app's (its Dangle.swift).
    zips = { bones = "Zip", hangs = { away = { 0, 0, 1 }, behind = 2, lift = 100, side = 55, damping = 0.13 } },
  },
  -- The dance is a file of its own (character_kit.h, ClipSource). She ends it 1.7 m from where she began, so she keeps
  -- her last pose for `hold` seconds before she is back at her first. `blinks`: she was recorded blinking, so the engine
  -- adds no blinks of its own (gaze.lua) while it plays. `fade`: how many seconds it takes to come in over what she was
  -- doing (0.3 if not said).
  clips = {
    stand = "stand",
    gabriela = { file = "gabriela-1.glb", hold = 2, blinks = true },
  },
  -- What is changed from the file, by its material's name. `coat` is a clear coat, 0 none to 1 all over, with a roughness
  -- of its own; `roughness` multiplies the picture's. The phone app's amounts (Finish.swift), but for the hair's. Not
  -- here: the visor's patent and her eyes, whose full coats come with the file.
  -- `strand_stretch`, 0 to 1, draws a highlight out across the strands into a band; the roughness is then the one along
  -- them. A hair is smooth along its length: at the phone's 0.9 and 0.6 the band was too faint to see.
  -- `scatter_red`, `_green`, `_blue`: how far light travels inside, in mm, before it comes out again. Measured on real skin
  -- (Jensen and others 2001, their "skin1"). She stands life-size here, so they are true as they are; 3 times as much shows
  -- her triangles.
  materials = {
    ["Phone skin"] = { scatter_red = 3.67, scatter_green = 1.37, scatter_blue = 0.68 },
    ["Phone lid edge"] = { scatter_red = 3.67, scatter_green = 1.37, scatter_blue = 0.68 },
    ["Phone dress"] = { roughness = 0.8, coat = 0.5, coat_roughness = 0.25 },
    ["Phone leather"] = { roughness = 0.8, coat = 0.5, coat_roughness = 0.25 },
    ["Phone hair"] = { coat = 0, roughness = 0.5, strand_stretch = 0.8 },
  },
}
