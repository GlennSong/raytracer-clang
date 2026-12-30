-- WHERE PEOPLE LOOK, AND HOW THEY BLINK (src/engine/anim/gaze.h, ADR-0823). By role (rigs.lua), so it fits everyone on the
-- shared bones; a role a character lacks is passed over, so someone without eyes turns the head only.
--
-- Degrees, seconds and shares of a whole. The eyes' limits and the timing are the phone app's (its Gaze.swift and
-- Walker.swift), tuned there on Catherine.

local gaze = {}

gaze.look = {
  -- THE HEAD goes most of the way. `joints`: who turns, from the chest up, and how much of the turn is theirs.
  head = {
    joints = { { role = "neck", share = 0.4 }, { role = "head", share = 0.6 } },
    side = 60, up = 29, down = 49,   -- as far as a neck goes from the chest, the recorded turn included
    leave = 8,                       -- a turn this small is left to the eyes
    speed = 6.5,                     -- how briskly it gets there: about 3 / speed seconds
  },
  -- THE EYES do the rest, each by itself
  eyes = {
    roles = { "eye.L", "eye.R" },
    side = 32, up = 18, down = 24,   -- as far as an eye turns in the head
    nearest = 5,                     -- nearer than this many times the gap between them, they would cross
    jump = 0.05,                     -- to a new thing
  },
  -- LETTING GO: further than this past the edge and she looks as the clip has her. Easier to keep than to catch.
  keep = 14, catch = 8.4,
  attention = 0.16,                  -- how quickly it comes and goes
  -- THE LIDS go up and down with the eye, by this share of it (an eye that is shutting stays shut)
  lids = {},
}

gaze.blink = {
  every = 3.6, sway = 0.7,           -- a blink about this often; sway 0: like a clock, 1: all over the place
  twice = 0.14, again = 0.32,        -- how many come double, and how soon the second is
  shutting = 0.07, stays = 0.03, opening = 0.14,
  -- THE TURN OF EACH LID BONE, from rest, that shuts the eye: about its own axes, in degrees, the angle being the length.
  -- Measured in Catherine's dance (gabriela-1, 52.2 s in, the most shut her eyes are). The shared bones only turn at the
  -- lids and rest the same way in everyone, so it is the same turn for all.
  shut = {},
}

local left = {
  lid_up_1 = { -35.5, -23.4, 0.8 }, lid_up_2 = { -41.4, 9.5, -2.6 }, lid_up_3 = { -27.0, 32.6, -4.2 },
  lid_low_1 = { 6.3, 6.1, 2.4 }, lid_low_2 = { 8.2, 3.3, 2.1 }, lid_low_3 = { 6.4, -6.2, -2.1 },
}
for role, t in pairs(left) do
  gaze.blink.shut[role .. ".L"] = t
  gaze.blink.shut[role .. ".R"] = { t[1], -t[2], -t[3] }   -- (the right side is the left in a mirror)
end
for _, side in ipairs { "L", "R" } do
  for k = 1, 3 do
    table.insert(gaze.look.lids, { role = "lid_up_" .. k .. "." .. side, share = 0.5 })
    table.insert(gaze.look.lids, { role = "lid_low_" .. k .. "." .. side, share = 0.12 })
  end
end

return gaze
