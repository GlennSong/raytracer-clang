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

  -- IN THE HEAT (ADR-0728; Glenn, 2026-12-17: "tire easier"): out and about, energy drains 5% faster a degree it feels
  -- over 27 C (heat index: the humidity in), at most twice as fast; not at home or at work (indoors) [~]
  energy = { low = 0.25, start = { 0.6, 1.0 },
             per_hour = { default = -0.05, at_work = -0.06, at_home = 0.06 },
             heat = { above_c = 27.0, per_degree = 0.05, most = 2.0, not_while = { "at_home", "at_work" } } },
  hunger = { low = 0.3, start = { 0.4, 0.9 },
             per_hour = { default = -0.15, at_home = 0.05 } },
  social = { low = 0.3, start = { 0.4, 1.0 },
             per_hour = { default = -0.03, at_work = 0.01, at_home = 0.0 } },
  fun    = { low = 0.3, start = { 0.3, 1.0 },
             per_hour = { default = -0.04, at_work = -0.05 } },
}

traits = {
  order = { "discipline", "minds_walking" },
  -- steadiness about the necessary things (work, school, home, sleep): most people high, a few low
  discipline = { range = { 0.2, 1.0 }, mostly = 0.85 },
  -- how much a minute on foot weighs against a plain minute (ADR-0727; travel.lua `paced`): most people 1, some enjoy
  -- it a little (0.8), some would much rather ride (Glenn, 2026-12-17: "Maybe some agents don't like walking") [~]
  minds_walking = { range = { 0.8, 2.5 }, mostly = 1.0 },
}

-- HOW A PERSON WEIGHS WHAT THEY COULD DO NEXT (ADR-0680; the one chooser, CitySim::chooseActivity). Called at a
-- decision moment only -- choosing their next stop -- once for each activities.lua row they could take now:
--   person = { want = "any" | <meter> | <activity>, role = "<roles.lua name>", hour = h,
--              meters = { <meter> = value }, low = { <meter> = mark }, traits = { <trait> = value },
--              recent = { <activity> = minutes since they left it } }
-- The weight it returns is the row's chance against the others' (once, however many sites it has); 0: not this.
-- Here: each meter the row refills (only the wanted one, unless the want is "any") counts its amount times how empty
-- the meter is, squared, and three times that below its low mark -- so a hungry person heads for food and a lonely one
-- for company, and the more so the lower they are; a little `floor` of the row's refills keeps a full person going
-- somewhere rather than nowhere. Asked for by name: that row.
-- NOT THE SAME AGAIN SO SOON (ADR-0725; the visit history): `person.recent` holds each row done lately, minutes since
-- they left it. A row done within `again_after` minutes weighs less, the more so the sooner (a coffee an hour ago:
-- half); a PLACE left within `place_again_after` minutes is not offered at all (the same park twice in a morning).
choosing = { below_low = 3.0, floor = 0.05, again_after = 120, place_again_after = 180 }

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
  local w = s + choosing.floor * total
  local since = person.recent and person.recent[name]
  if since and since < choosing.again_after then w = w * since / choosing.again_after end
  if row.perform and row.perform ~= "inside" then w = w * out_in(person.weather) end
  return w
end

-- STAYING IN (ADR-0728; Glenn, 2026-12-17: "stay inside more"): a row done OUT OF DOORS (perform outside, spot,
-- wander, roam) is weighed down as it feels hotter than 27 C (the sun adding up to 7 C in the open, as travel.lua's
-- heat), as it rains, and as it feels colder than 5 C -- never below `least`, so the keen still go. An indoor row
-- (a cafe, a shop, the library) is not, so it wins more of the choices. [~ estimates]
outdoors = { hot_above_c = 27.0, per_hot_degree = 0.07, sun_adds_c = 7.0, per_mm_h = 0.25,
             cold_below_c = 5.0, per_cold_degree = 0.05, least = 0.15 }

function out_in(w)
  if not w or not w.feels_like then return 1 end
  local o = outdoors
  local feels = w.feels_like + o.sun_adds_c * (w.sun or 0)
  local f = 1 - o.per_hot_degree * math.max(0, feels - o.hot_above_c)
              - o.per_mm_h * (w.rain or 0)
              - o.per_cold_degree * math.max(0, o.cold_below_c - w.feels_like)
  return math.max(o.least, f)
end

-- KEEPING A FIRM ENTRY (ADR-0688; roles.lua `firm`: going to work, to class): asked as its mark comes, and again an
-- hour later each time it is put off. `person` as above, its `want` the entry's place ("work"); returns the chance
-- they go now (0..1). Here: the steady keep it -- 0.94 at the usual discipline of 0.85, 0.68 at the lowest -- and
-- someone worn out (energy below its low mark) is half as likely, so they come in late or not at all.
keeping = { base = 0.6, by_discipline = 0.4, worn_out = 0.5 }

function keep(person, place)
  local chance = keeping.base + keeping.by_discipline * (person.traits.discipline or 1)
  local e = person.meters.energy
  if e and e < (person.low.energy or 0) then chance = chance * keeping.worn_out end
  return chance
end

-- A LOOSE END (ADR-0688): at home, with nothing in their day for `person.free` hours and a meter below its low mark,
-- do they go out for it? Return the meter's name (they go for whatever refills it, the one chooser picks where), or
-- nil to stay in. Here: awake hours only, an hour free at least, and the lowest meter that is low -- except energy,
-- which home itself refills.
gaps = { min_hours = 1.0, from = 7.0, to = 22.0 }

function gap(person)
  if person.free < gaps.min_hours or person.hour < gaps.from or person.hour >= gaps.to then return nil end
  local pick, lowest = nil, 2
  for _, need in ipairs(needs.order) do
    local v = person.meters[need]
    if need ~= "energy" and v and v < person.low[need] and v < lowest then pick, lowest = need, v end
  end
  return pick
end
