-- THE LOW-POLY PEOPLE (src/engine/anim/character_kit.h, ADR-0684): one kit per body type, every person dealt from
-- it. Made in Blender by ~/Claude/characters/lowpoly-person (build_v2.py -> anim_walk.py -> export_kit.py; the
-- .blend stays there). Each .glb holds the rig (the humanoid of rigs.lua, `ours` names), the body with one material per
-- REGION ("region.torso_hi"), every piece with one material per colour SLOT ("slot.hair"), and the clips.
--
-- A person = a body type, a top, a bottom, a hair, a shoe, and a colour per slot. The outfit tables say which body
-- regions each top / bottom colours (the rest are skin), which regions a bottom HIDES (nothing under a skirt can
-- poke through it), and which pieces it adds. A new top, bottom, hair or palette colour is an edit here.

character = {
  rig = "ours",
  forward = "+z",                 -- which way the files' people face (Blender -Y, exported Y-up)
  bodies = { adult = "adult.glb", child = "child.glb", elder = "elder.glb" },
  -- the engine's clip name = the file's animation name. walk and run loop (a stride each); sit, sit_ground and lie_*
  -- are held poses (sitting on a seat, on the grass, lying on the back three ways -- the lying ones in the standing
  -- frame, the engine turns them over), and so are drive (a car's or a bus's driver: reclined, hands on the wheel, feet
  -- on the pedals) and ride (astride a motorbike: leaning to the bars); the rest are LOOPS ON THE SPOT, 5 s each, starting and ending on the stand
  -- (anim_idle.py): talk, listen and laugh for a chat (activities.lua roles' `idle`), the others for waiting.
  -- sprint loops as run does, its stride starting on the same foot, so the two mix. jump and leap (a running jump) are
  -- played by how fast the body rises or falls: first frame the take-off, middle the top, last reaching for the ground;
  -- fall loops, for a longer drop (anim_air.py, ADR-0767).
  -- (A clip not named here is still found by its own name.)
  clips = { walk = "walk", run = "run", sprint = "sprint", jump = "jump", leap = "leap", fall = "fall", stand = "stand", sit = "sit", sit_ground = "sit_ground",
            drive = "drive", ride = "ride",
            lie_0 = "lie_0", lie_1 = "lie_1", lie_2 = "lie_2",
            talk = "talk", listen = "listen", laugh = "laugh",
            look_about = "look_about", watch = "watch", arms_folded = "arms_folded", hands_behind = "hands_behind" },
  -- what a person does stood still a while on its own (waiting at a crossing, a stop, a door): one loop after another,
  -- each picked by who it is and which turn it is on. A name twice is picked twice as often.
  idles = {
    wait = { "look_about", "look_about", "watch", "arms_folded", "hands_behind" },
  },

  pieces = { "head", "neck" },    -- on everyone
  tops = {
    tee  = { colours = { "torso_hi", "torso_lo", "upper_arm_hi" } },
    long = { colours = { "torso_hi", "torso_lo", "upper_arm_hi", "upper_arm_lo", "forearm" } },
    vest = { colours = { "torso_hi", "torso_lo" } },
  },
  bottoms = {
    trousers = { colours = { "pelvis", "thigh_hi", "thigh_lo", "shin" } },
    shorts   = { colours = { "pelvis", "thigh_hi" } },
    skirt    = { colours = { "pelvis" }, hides = { "pelvis", "thigh_hi" }, pieces = { "skirt" } },
  },
  hairs = { "hair_cap", "hair_bob", "hair_pony", "hair_tuft" },
  shoes = {
    shoe_sneaker = { sole = { 0.92, 0.90, 0.86 } },
    shoe_boot    = { sole = { 0.10, 0.08, 0.07 } },
  },

  -- colours (sRGB 0..1), dealt per person
  palettes = {
    skin   = { { 0.98, 0.82, 0.70 }, { 0.90, 0.68, 0.52 }, { 0.72, 0.50, 0.36 }, { 0.52, 0.34, 0.22 }, { 0.34, 0.22, 0.15 } },
    top    = { { 0.85, 0.30, 0.25 }, { 0.35, 0.50, 0.38 }, { 0.98, 0.85, 0.45 }, { 0.95, 0.95, 0.92 }, { 0.75, 0.25, 0.35 },
               { 0.30, 0.60, 0.62 }, { 0.25, 0.32, 0.55 }, { 0.55, 0.55, 0.58 } },
    bottom = { { 0.22, 0.28, 0.45 }, { 0.18, 0.18, 0.20 }, { 0.40, 0.28, 0.55 }, { 0.58, 0.48, 0.32 }, { 0.15, 0.15, 0.18 },
               { 0.48, 0.42, 0.36 } },
    shoes  = { { 0.12, 0.12, 0.12 }, { 0.40, 0.25, 0.14 }, { 0.85, 0.85, 0.85 }, { 0.25, 0.35, 0.70 }, { 0.92, 0.92, 0.92 } },
    hair   = { { 0.15, 0.10, 0.06 }, { 0.08, 0.08, 0.08 }, { 0.60, 0.38, 0.16 }, { 0.05, 0.05, 0.05 }, { 0.10, 0.07, 0.05 },
               { 0.80, 0.62, 0.30 } },
    grey   = { { 0.78, 0.78, 0.76 }, { 0.55, 0.55, 0.55 }, { 0.92, 0.91, 0.88 }, { 0.66, 0.64, 0.60 } },
  },
  hair_palette = { elder = "grey" },   -- a body type whose hair is dealt from another palette

  -- WHO THE PLAYER IS until there is a way to choose (ADR-0765): the red jacket. Any body, top, bottom, hair and shoe
  -- named above, and a colour (sRGB) per slot.
  player = {
    body = "adult", top = "long", bottom = "trousers", hair = "hair_cap", shoe = "shoe_sneaker",
    colours = { skin = { 0.90, 0.68, 0.52 }, top = { 0.80, 0.16, 0.13 }, bottom = { 0.22, 0.28, 0.45 },
                shoes = { 0.92, 0.92, 0.92 }, sole = { 0.92, 0.90, 0.86 }, hair = { 0.15, 0.10, 0.06 } },
  },
}
