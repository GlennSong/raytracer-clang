-- A PERSON'S NEEDS AND TRAITS (citysim; ADR-0679; the fluid-days plan, ~/.claude/plans/fluid-goals.md)
--
-- Glenn, 2026-12-11: "we should have meters like the ones in the sims... energy (tiredness), social (meeting up with
-- people), hunger (go out to cafes), fun (shopping, sunbathing, etc)." And instead of money: "a discipline for doing
-- the necessary things in life which would mostly drive the agents to go to work or school. A low discipline means an
-- adult might skip work or a child plays hooky and plays outside really late."
--
-- The meters live in C++ (src/apps/citysim/needs.h: every person's values, kept lazily, so they cost nothing a tick);
-- this file names them, tunes them, and weighs a person's choices by them (`score`). A new meter is a new entry here. There is no C++ copy (#192): the brain
-- does not start without this file.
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
-- The rates are the steady drain and what home and work do; going out refills through activities.lua's rows instead
-- (`refills`: a meal refills hunger, a bar social), added when they arrive (ADR-0680).
-- [~ estimate: a waking day takes energy from full to about a quarter; hunger empties in about six hours without a meal;
-- social and fun fade over a day or two.]

needs = {
  order = { "energy", "hunger", "social", "fun" },

  energy = { low = 0.25, start = { 0.6, 1.0 },
             per_hour = { default = -0.05, at_work = -0.06, at_home = 0.06 } },
  hunger = { low = 0.3, start = { 0.4, 0.9 },
             per_hour = { default = -0.15, at_home = 0.05 } },
  social = { low = 0.3, start = { 0.4, 1.0 },
             per_hour = { default = -0.03, at_work = 0.01, at_home = 0.0 } },
  fun    = { low = 0.3, start = { 0.3, 1.0 },
             per_hour = { default = -0.04, at_work = -0.05 } },
}

traits = {
  order = { "discipline" },
  -- steadiness about the necessary things (work, school, home, sleep): most people high, a few low
  discipline = { range = { 0.2, 1.0 }, mostly = 0.85 },
}

-- HOW A PERSON WEIGHS WHAT THEY COULD DO NEXT (ADR-0680; the one chooser, CitySim::chooseActivity). Called at a
-- decision moment only -- choosing their next stop -- once for each activities.lua row they could take now:
--   person = { want = "any" | <meter> | <activity>, role = "<roles.lua name>", hour = h,
--              meters = { <meter> = value }, low = { <meter> = mark }, traits = { <trait> = value } }
-- The weight it returns is the row's chance against the others' (once, however many sites it has); 0: not this.
-- Here: each meter the row refills (only the wanted one, unless the want is "any") counts its amount times how empty
-- the meter is, squared, and three times that below its low mark -- so a hungry person heads for food and a lonely one
-- for company, and the more so the lower they are; a little `floor` of the row's refills keeps a full person going
-- somewhere rather than nowhere. Asked for by name: that row.
choosing = { below_low = 3.0, floor = 0.05 }

function score(person, name)
  local row = activities[name]
  if not row then return 0 end
  if person.want == name then return 1 end
  local refills = row.refills or {}
  local s, total = 0, 0
  for _, need in ipairs(needs.order) do
    local amount, v = refills[need], person.meters[need]
    if amount and v and (person.want == "any" or person.want == need) then
      local empty = 1 - v
      if v < person.low[need] then empty = empty * choosing.below_low end
      s = s + amount * empty * empty
      total = total + amount
    end
  end
  return s + choosing.floor * total
end
