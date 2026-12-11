-- A PERSON'S NEEDS AND TRAITS (citysim; ADR-0679; the fluid-days plan, ~/.claude/plans/fluid-goals.md)
--
-- Glenn, 2026-12-11: "we should have meters like the ones in the sims... energy (tiredness), social (meeting up with
-- people), hunger (go out to cafes), fun (shopping, sunbathing, etc)." And instead of money: "a discipline for doing
-- the necessary things in life which would mostly drive the agents to go to work or school. A low discipline means an
-- adult might skip work or a child plays hooky and plays outside really late."
--
-- The meters live in C++ (src/apps/citysim/needs.h: every person's values, kept lazily, so they cost nothing a tick);
-- this file only names them and tunes them. A new meter is a new entry here. With no file the citysim uses the same
-- catalog built into C++ (defaultNeedsCatalog -- a test keeps the two describing identically).
--
-- needs = {
--   order = { names },              the meters, in this order
--   <name> = {
--     low      = x,                 below this (0..1) the need presses
--     start    = { lo, hi },        a person's first value, drawn between these
--     per_hour = { <activity> = r, default = r },   the change an hour while doing each (negative drains). The
--                                   activities are the day's: at_home, commuting, at_work, returning, shopping,
--                                   outing, lunch; `default` for any not named.
--   },
-- }
-- traits = {
--   order = { names },
--   <name> = { range = { lo, hi }, mostly = m },   each person's value, drawn once in lo..hi, most near m
-- }
--
-- FOR NOW the rates hang off the day's seven activities. The plan's next step moves the refilling onto activities.lua's
-- rows (`refills`: a cafe refills hunger, a bar social), and these rates keep only the steady drain.
-- [~ estimate: a waking day takes energy from full to about a quarter; hunger empties in about six hours without a meal;
-- social and fun fade over a day or two.]

needs = {
  order = { "energy", "hunger", "social", "fun" },

  energy = { low = 0.25, start = { 0.6, 1.0 },
             per_hour = { default = -0.05, at_work = -0.06, at_home = 0.06 } },
  hunger = { low = 0.3, start = { 0.4, 0.9 },
             per_hour = { default = -0.15, lunch = 0.9, at_home = 0.05 } },
  social = { low = 0.3, start = { 0.4, 1.0 },
             per_hour = { default = -0.03, at_work = 0.01, lunch = 0.15, outing = 0.1, at_home = 0.0 } },
  fun    = { low = 0.3, start = { 0.3, 1.0 },
             per_hour = { default = -0.04, at_work = -0.05, outing = 0.15, shopping = 0.08 } },
}

traits = {
  order = { "discipline" },
  -- steadiness about the necessary things (work, school, home, sleep): most people high, a few low
  discipline = { range = { 0.2, 1.0 }, mostly = 0.85 },
}
