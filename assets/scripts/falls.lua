-- FALLING, AND GETTING UP AGAIN (src/engine/anim/posture.h, ADR-0831). Somebody knocked off their feet is not a sack: their
-- muscles hold them braced as they go over, give way as they land, and are at ease once they lie. Then they get up.
-- It is written by role (rigs.lua), so it fits everyone on the shared bones. The postures are the phone app's (its moves.json,
-- "falls" and "get up"), tuned there on Catherine; the times are this engine's.
--
-- A POSTURE is in degrees from standing straight with the arms down; lengths are in how tall the body stands.
--   pelvis, chest, head   tipped forward, each from upright
--   up, ahead             the hips, from where they are standing
--   both, left, right     each side's:
--     arm_ahead, arm_out, arm_turn, elbow   the upper arm forward and out to its side, turned about itself, and the elbow
--     leg_ahead, leg_out, knee, toes        (falling) the thigh forward and out, the knee, and the toes pointed
--     foot_ahead, foot_tip, knee_out        (getting up) where the foot is put, tipped up onto its toes; the knee turned out
--     kneels                                1: that knee is on the floor, and carries the hips
--     reach                                 one of `places`, for the hand; false: nothing
--   over     how long it takes to get there (s)
--   rest     how long it stays (s)
--   quick    how readily the muscles answer meanwhile (rigs.lua's `quick`): the lower, the more they give

local falls = {}

-- Which joints share the bend of the back: between the hips (0), the chest (1) and the head (2)
falls.trunk = {
  { joint = "spine", place = 0.34 }, { joint = "chest", place = 0.67 }, { joint = "upper_chest", place = 1 },
  { joint = "shoulder.L", place = 1 }, { joint = "shoulder.R", place = 1 },
  { joint = "neck", place = 1.6 }, { joint = "head", place = 2 },
}

-- What a hand goes to: to its own side, up, and ahead of where the body stands, or of the knee on its side
falls.places = {
  { name = "push", on = "floor", side = 0.115, ahead = 0.27 },
  { name = "behind", on = "floor", side = 0.13, ahead = -0.2 },
  { name = "knee", on = "knee", side = 0.012, up = 0.05, ahead = -0.012 },
}

falls.shuts, falls.opens = 0.15, 0.8   -- its eyes: how long they take to shut, falling, and to open, getting up (s)
falls.lands = 0.14               -- its hips or chest this near the ground, and it has landed (how tall it is)
falls.lost = 4                   -- falling this long with no ground under it, it is put back where it began (s)
falls.grip = 0.6                 -- how well a body grips what it falls on
falls.still, falls.waits = 0.35, 0.5   -- it lies there once nothing of it moves faster (m/s), for this long (s)
falls.least, falls.most = 0.9, 4       -- ...after this long at least and at most, since it landed (s)
falls.joins = 0.7                -- from standing up to its own movement again (s)
falls.turns = 60                 -- the furthest it turns in one step, to face the way its movement does

-- ON ITS FACE, or its side
falls.front = {
  brace = { over = 0.3, quick = 4, chest = -4, head = -30,
    left = { arm_ahead = 96, arm_out = 12, arm_turn = 35, elbow = 28, leg_ahead = 8, leg_out = 4, knee = 34, toes = 35 },
    right = { arm_ahead = 88, arm_out = 16, arm_turn = 35, elbow = 34, leg_ahead = 26, leg_out = 4, knee = 58, toes = 35 } },
  land = { over = 0.35, quick = 2.2, chest = -10, head = -34,
    left = { arm_ahead = 80, arm_out = 38, arm_turn = 60, elbow = 72, leg_ahead = 2, leg_out = 6, knee = 22, toes = 50 },
    right = { arm_ahead = 76, arm_out = 44, arm_turn = 60, elbow = 82, leg_ahead = 6, leg_out = 6, knee = 30, toes = 50 } },
  lie = { over = 0.6, quick = 1, chest = -4, head = -24,
    left = { arm_ahead = 30, arm_out = 72, arm_turn = -78, elbow = 100, leg_ahead = 2, leg_out = 6, knee = 2, toes = 68 },
    right = { arm_ahead = 40, arm_out = 80, arm_turn = -84, elbow = 88, leg_ahead = 12, leg_out = 12, knee = 10, toes = 68 } },
  place = 0,
  rise = {
    -- hands under the shoulders, and the chest up off the floor
    { over = 0.5, rest = 0.1, quick = 3, up = -0.47, pelvis = 86, chest = 84, head = 62,
      both = { foot_ahead = -0.47, foot_tip = 72, knee_out = 4, reach = "push" } },
    { over = 0.45, rest = 0.1, quick = 5, up = -0.462, pelvis = 80, chest = 50, head = 18 },
    -- onto hands and knees
    { over = 0.6, rest = 0.15, up = -0.27, ahead = -0.2, pelvis = 76, chest = 90, head = 52, both = { foot_tip = 80, kneels = 1 } },
    -- one foot in under it, a hand on that knee, and up
    { over = 0.45, rest = 0.05, pelvis = 66, chest = 86, head = 44, left = { foot_ahead = 0, foot_tip = 0, knee_out = 12, kneels = 0 } },
    { over = 0.5, rest = 0.15, ahead = -0.17, pelvis = 20, chest = 30, head = 16, left = { reach = "knee" }, right = { reach = false } },
    { over = 0.3, ahead = -0.12, pelvis = 36, chest = 52, head = 14, right = { foot_tip = 74 } },
    { over = 0.55, up = -0.04, ahead = -0.02, pelvis = 20, chest = 28, head = 8,
      left = { knee_out = 2 }, right = { foot_ahead = -0.02, foot_tip = 0, knee_out = 0, kneels = 0 } },
    { over = 0.4, up = 0, ahead = 0, pelvis = 6, chest = 4, head = 0, both = { foot_ahead = 0, knee_out = 0, reach = false } },
  },
}

-- ON ITS BACK
falls.back = {
  brace = { over = 0.3, quick = 4, chest = 24, head = 50,
    left = { arm_ahead = -34, arm_out = 30, elbow = 18, leg_ahead = 42, leg_out = 6, knee = 52 },
    right = { arm_ahead = -28, arm_out = 36, elbow = 24, leg_ahead = 34, leg_out = 6, knee = 44 } },
  land = { over = 0.35, quick = 2.2, chest = 16, head = 38,
    left = { arm_ahead = -12, arm_out = 46, arm_turn = -20, elbow = 36, leg_ahead = 34, leg_out = 8, knee = 48, toes = 5 },
    right = { arm_ahead = -8, arm_out = 52, arm_turn = -20, elbow = 42, leg_ahead = 26, leg_out = 8, knee = 40, toes = 5 } },
  lie = { over = 0.7, quick = 1, chest = 2, head = 6,
    left = { arm_out = 46, arm_turn = -88, elbow = 30, leg_ahead = 26, leg_out = 8, knee = 52, toes = 20 },
    right = { arm_out = 56, arm_turn = -92, elbow = 48, leg_ahead = 4, leg_out = 7, knee = 8, toes = 25 } },
  place = 0.16,
  rise = {
    { over = 0.5, rest = 0.1, quick = 3, up = -0.47, ahead = -0.16, pelvis = -84, chest = -84, head = -58,
      both = { foot_ahead = 0.3, foot_tip = -8, knee_out = 4 } },
    -- onto the elbows, then the hands behind it, and sitting
    { over = 0.6, rest = 0.05, quick = 5, pelvis = -48, chest = -34, head = 4, both = { reach = "behind" } },
    { over = 0.5, rest = 0.2, pelvis = -18, chest = -8, head = 6 },
    -- the feet in, one after the other
    { over = 0.4, up = -0.455, pelvis = -12, chest = -4, left = { foot_ahead = 0, foot_tip = 0, knee_out = 10 } },
    { over = 0.4, chest = -6, right = { foot_ahead = 0, foot_tip = 0, knee_out = 10 } },
    -- forward over them, hands on the knees, and up
    { over = 0.4, pelvis = 26, chest = 50, head = 22,
      left = { arm_ahead = 34, elbow = 24, reach = false }, right = { arm_ahead = 30, elbow = 30, reach = false } },
    { over = 0.5, rest = 0.1, up = -0.3, ahead = -0.06, pelvis = 34, chest = 62, head = 30, both = { arm_ahead = 0, reach = "knee" } },
    { over = 0.55, up = -0.04, ahead = -0.02, pelvis = 20, chest = 28, head = 8, both = { knee_out = 3 } },
    { over = 0.4, up = 0, ahead = 0, pelvis = 6, chest = 4, head = 0, both = { knee_out = 0, reach = false } },
  },
}

return falls
