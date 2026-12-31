-- FALLING, AND GETTING UP AGAIN (src/engine/anim/posture.h, ADR-0831). Somebody knocked off their feet is not a sack: their
-- muscles hold them braced as they go over, give way as they land, and are at ease once they lie. Then they get up.
-- It is written by role (rigs.lua), so it fits everyone on the shared bones. The falls are the phone app's (its moves.json),
-- tuned there on Catherine; the times are this engine's. Getting up began as the phone app's too, and was written again so that
-- no joint is asked for more than it does (ADR-0834; a test holds it to that).
--
-- A POSTURE is in degrees from standing straight with the arms down; lengths are in how long the legs are, hip to ground.
--   pelvis, chest, head   tipped forward, each from upright
--   up, ahead             the hips, from where they are standing
--   hop                   1: where the hips go higher than the legs reach, the feet leave the floor with them; 0: the hips stay down
--   both, left, right     each side's:
--     arm_ahead, arm_out, arm_turn, elbow   the upper arm forward and out to its side, turned about itself, and the elbow
--     leg_ahead, leg_out, knee, toes        (falling) the thigh forward and out, the knee, and the toes pointed
--     foot_ahead, foot_tip, knee_out        (getting up) where the foot is put, tipped up onto its toes; the knee turned out
--     kneels                                1: that knee is on the floor, and carries the hips
--     reach                                 one of `places`, for the hand; false: nothing
--   over     how long it takes to get there (s)
--   rest     how long it stays (s)
--   quick    how readily the muscles answer meanwhile (rigs.lua's `quick`): the lower, the more they give
--
-- Getting up goes through a posture without stopping, except where it rests, or turns back. So what is done with force is written as
-- a wind-up the other way, a short `over`, and a posture a little past where it settles.
--
-- A hip folds no further than 125 degrees. So while the hips are low, the feet stay away from them or the back leans away from
-- the thighs: whoever leans forward over their feet while they still sit on the floor has their thighs go through them.

local falls = {}

-- Which joints share the bend of the back: between the hips (0), the chest (1) and the head (2)
falls.trunk = {
  { joint = "spine", place = 0.34 }, { joint = "chest", place = 0.67 }, { joint = "upper_chest", place = 1 },
  { joint = "shoulder.L", place = 1 }, { joint = "shoulder.R", place = 1 },
  { joint = "neck", place = 1.6 }, { joint = "head", place = 2 },
}

-- What a hand goes to on the floor: to its own side of where the body stands, and ahead of that (in how tall it is)
falls.places = {
  { name = "prop", side = 0.17, ahead = 0.25 },
  { name = "push", side = 0.115, ahead = 0.13 },
  { name = "behind", side = 0.13, ahead = -0.34 },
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
    left = { arm_ahead = 96, arm_out = 12, arm_turn = 35, elbow = 28, leg_ahead = 8, leg_out = 4, knee = 34, toes = 5 },
    right = { arm_ahead = 88, arm_out = 16, arm_turn = 35, elbow = 34, leg_ahead = 26, leg_out = 4, knee = 58, toes = 5 } },
  land = { over = 0.35, quick = 2.2, chest = -10, head = -34,
    left = { arm_ahead = 80, arm_out = 38, arm_turn = 60, elbow = 72, leg_ahead = 2, leg_out = 6, knee = 22, toes = 20 },
    right = { arm_ahead = 76, arm_out = 44, arm_turn = 60, elbow = 82, leg_ahead = 6, leg_out = 6, knee = 30, toes = 20 } },
  lie = { over = 0.6, quick = 1, chest = -4, head = -24,
    left = { arm_ahead = 30, arm_out = 72, arm_turn = -78, elbow = 100, leg_ahead = 2, leg_out = 6, knee = 2, toes = 36 },
    right = { arm_ahead = 40, arm_out = 80, arm_turn = -84, elbow = 88, leg_ahead = 12, leg_out = 12, knee = 10, toes = 36 } },
  place = 0.21,
  rise = {
    -- hands ahead of the shoulders, and the chest up off the floor
    { over = 0.45, rest = 0.05, quick = 3, up = -0.84, ahead = -0.21, pelvis = 86, chest = 84, head = 62,
      both = { foot_ahead = -1.42, foot_tip = 108, knee_out = 4, arm_ahead = 100, arm_out = 30, elbow = 60, reach = "prop" } },
    { over = 0.32, quick = 5, pelvis = 80, chest = 48, head = 16 },   -- (any quicker is too much for a wrist on the floor)
    -- the weight onto the knees, and up over them onto all fours
    { over = 0.3, ahead = -0.3, pelvis = 78, chest = 62, both = { foot_ahead = -1.29, foot_tip = 98, kneels = 1 } },
    { over = 0.32, rest = 0.08, up = -0.47, ahead = -0.46, pelvis = 70, chest = 84, head = 46,
      both = { foot_ahead = -1.0, foot_tip = 80, kneels = 1, arm_out = 10, reach = "push" } },
    -- pushed off the hands, up on the knees and a little past upright
    { over = 0.4, ahead = -0.42, pelvis = 0, chest = -3, head = 2, both = { arm_ahead = 22, elbow = 35, reach = false } },
    -- one foot swung in front, the weight brought down over it with the arms back
    { over = 0.32, pelvis = 6, chest = 10, head = 8, both = { arm_ahead = 5 }, left = { foot_ahead = 0, foot_tip = 0, knee_out = 6, kneels = 0 } },
    { over = 0.3, ahead = -0.3, pelvis = 18, chest = 36, head = 12, both = { arm_ahead = -28, elbow = 25 }, right = { foot_tip = 74 } },
    -- driven up over it with the arms, onto the toes, and settled
    { over = 0.28, quick = 8, up = -0.25, ahead = -0.12, pelvis = 22, chest = 30, head = 6, both = { arm_ahead = 10, elbow = 35 }, left = { knee_out = 4 },
      right = { foot_ahead = -0.5, foot_tip = 60, kneels = 0 } },
    { over = 0.3, up = 0.03, ahead = 0, pelvis = 4, chest = 0, head = -3, both = { foot_ahead = 0, foot_tip = 16, knee_out = 1, arm_ahead = 26, elbow = 30 } },
    { over = 0.22, quick = 6, up = -0.08, ahead = -0.03, pelvis = 12, chest = 14, head = 4, both = { foot_tip = 0, arm_ahead = 12, elbow = 22 } },
    { over = 0.38, up = 0, ahead = 0, pelvis = 6, chest = 4, head = 0, both = { knee_out = 0, arm_ahead = 0, elbow = 10 } },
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
  place = 0.5,
  rise = {
    -- the knees drawn in, the chin down
    { over = 0.45, rest = 0.05, quick = 3, up = -0.82, ahead = -0.5, pelvis = -84, chest = -80, head = -46,
      both = { foot_ahead = 0.16, foot_tip = -20, knee_out = 4, arm_ahead = 20, arm_out = 14, elbow = 50 } },
    -- the legs thrown out and the arms forward, and that carries it up into a sit and a little past; then back onto the hands
    { over = 0.4, quick = 8, pelvis = -14, chest = 6, head = 12, both = { foot_ahead = 0.5, foot_tip = -66, arm_ahead = 58, elbow = 30 } },
    { over = 0.36, rest = 0.06, quick = 6, pelvis = -25, chest = -12, head = 5, both = { arm_ahead = -30, elbow = 12, reach = "behind" } },
    -- the feet in, one after the other, leaning back on the hands
    { over = 0.28, pelvis = -26, chest = -10, left = { foot_ahead = 0, foot_tip = -10, knee_out = 6 } },
    { over = 0.28, right = { foot_ahead = 0, foot_tip = -10, knee_out = 6 } },
    -- pushed off them and forward over the feet, and down over those with the arms back
    { over = 0.34, quick = 8, up = -0.5, ahead = -0.32, pelvis = -2, chest = 12, head = 10, both = { foot_tip = 0 } },
    { over = 0.26, up = -0.52, ahead = -0.12, pelvis = 14, chest = 40, head = 12, both = { foot_tip = 10, arm_ahead = -34, elbow = 18, reach = false } },
    -- sprung up off the toes: a hop as high as that speed carries it, a tenth of a second up and as long down
    { over = 0.35, quick = 9, up = 0.085, ahead = 0, pelvis = 5, chest = 2, head = -4, hop = 1, both = { foot_tip = 28, knee_out = 2, arm_ahead = 34, elbow = 40 } },
    { over = 0.1, up = 0.125, both = { foot_tip = 34, arm_ahead = 42 } },
    { over = 0.1, up = 0.065, both = { foot_tip = 18, arm_ahead = 34 } },
    -- and caught in the knees
    { over = 0.17, up = -0.15, ahead = -0.05, pelvis = 16, chest = 22, head = 6, both = { foot_tip = 0, knee_out = 4, arm_ahead = 16, elbow = 30 } },
    { over = 0.42, quick = 6, up = 0, ahead = 0, pelvis = 6, chest = 4, head = 0, hop = 0, both = { knee_out = 0, arm_ahead = 0, elbow = 10 } },
  },
}

return falls
