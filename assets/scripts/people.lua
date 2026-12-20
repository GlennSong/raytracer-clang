-- THE PEOPLE (citysim; src/apps/citysim/households.h, plan ~/.claude/plans/kinds-are-data-assign-places.md)
--
-- Who lives in the city: their ages, what their days are for, and the households they live in, one to a dwelling
-- (places.lua cuts the homes into dwellings). Time is frozen: nobody ages, nobody is born. With no file the citysim
-- uses the same catalog built into C++ (defaultPeopleCatalog -- a test keeps the two describing identically).
--
-- The numbers are round, not a census of anywhere; a real one can replace them here.
--
-- people.stages.<name> = what a person's days are for
--   job   = true    they look for work; their role is the job's (roles.lua `job`)
--   role  = "<role>"  (no job) the role they hold (roles.lua)
--   walks = true    they never drive: a child, a student in a hall
--   beds  = true    they live in a hall's beds (places tagged beds), not a dwelling
--
-- people.bands.<name> = { ages = { lo, hi }, stages = { <stage> = share, ... }, height = n | { lo, hi }, pace = n | { lo, hi } }
--   an age band, the life stages people of those ages lead, and how tall they are against a grown adult (1): at the
--   band's youngest age and its oldest, in a line between (a child grows; default 1); and how fast they walk against an
--   adult's 1.4 m/s (`pace`, ADR-0727), the same way. Comfortable gait speeds (Bohannon 1997; children from gait
--   studies, ~1.0-1.1 m/s at 5-6): a child of 5 0.75 growing to an adult's; an adult 1 easing to 0.92 by 64; 65 0.88
--   (~1.25 m/s) to 90 0.62 (~0.87 m/s). Each person's own gait (0.85-1.15) is times this. [measured means, rounded]
--
-- people.households.<name> = { share = n, beds = { lo, hi }, members = { group, ... } }
--   a kind of household: its share, the dwellings it fits (bedrooms lo..hi; 0 a studio) and who it is. A group is
--   `count` people of ONE band, drawn once for the group (a couple is two adults, not an adult and a senior):
--   count = n | { lo, hi };  per_bed = true: one per bedroom, within lo..hi (roommates);  bands = { <band> = share }
--   Every dwelling size up to the largest any type takes must fit some type.
--   ties = { { from, "<tie>", to }, ... }   group `from` (counting from 1) is the <tie> of group `to`'s members;
--   from == to ties every pair in one group (a couple: partners)
--
-- people.ties.<name> = { other = "<tie>", older = years }   how two housemates are tied, as each sees it: the tie
--   the other side holds (a parent's child), and how much older this side is at least (the planner keeps it)
--
-- people.halls = { band, stage, share_of_walkers }   who fills the halls' beds, first: at most this share of the
--   walkers (a student has no car)
--
-- people.lodgers = { <band> = share }   anyone past the housing (a level's own count of cars or walkers), on their
--   own: no band here may lead a walk-only stage

people = {
  stages = {
    order = { "child", "student", "working", "at_home", "retired" },
    child   = { walks = true, role = "child" },
    student = { walks = true, beds = true, role = "student" },
    working = { job = true },
    at_home = { role = "at_home" },
    retired = { role = "retired" },
  },

  bands = {
    order = { "child", "young", "adult", "senior" },
    -- (no babies or toddlers: nobody yet carries one, and a two-year-old does not walk to the park alone)
    child  = { ages = { 5, 17 },  stages = { child = 1 }, height = { 0.62, 0.97 }, pace = { 0.75, 0.97 } },
    young  = { ages = { 18, 24 }, stages = { working = 0.6, at_home = 0.4 } },
    adult  = { ages = { 25, 64 }, stages = { working = 0.8, at_home = 0.2 }, height = { 1, 0.99 }, pace = { 1, 0.92 } },
    senior = { ages = { 65, 90 }, stages = { working = 0.15, retired = 0.85 }, height = { 0.98, 0.94 }, pace = { 0.88, 0.62 } },
  },

  ties = {
    order = { "partner", "parent", "child", "sibling", "grandparent", "grandchild", "roommate" },
    partner     = { other = "partner" },
    parent      = { other = "child", older = 18 },
    child       = { other = "parent" },
    sibling     = { other = "sibling" },
    grandparent = { other = "grandchild", older = 36 },
    grandchild  = { other = "grandparent" },
    roommate    = { other = "roommate" },
  },

  households = {
    order = { "single", "couple", "roommates", "single_parent", "family", "three_generations", "seniors" },
    single            = { share = 28, beds = { 0, 2 }, members = { { count = 1, bands = { young = 0.25, adult = 0.75 } } } },
    couple            = { share = 22, beds = { 0, 2 }, members = { { count = 2, bands = { young = 0.1, adult = 0.9 } } },
                          ties = { { 1, "partner", 1 } } },
    roommates         = { share = 8,  beds = { 2, 4 },
                          members = { { count = { 2, 4 }, per_bed = true, bands = { young = 0.6, adult = 0.4 } } },
                          ties = { { 1, "roommate", 1 } } },
    single_parent     = { share = 7,  beds = { 1, 3 },
                          members = { { count = 1, bands = { adult = 1 } }, { count = { 1, 2 }, bands = { child = 1 } } },
                          ties = { { 1, "parent", 2 }, { 2, "sibling", 2 } } },
    family            = { share = 20, beds = { 2, 5 },
                          members = { { count = 2, bands = { adult = 1 } }, { count = { 1, 3 }, bands = { child = 1 } } },
                          ties = { { 1, "partner", 1 }, { 1, "parent", 2 }, { 2, "sibling", 2 } } },
    three_generations = { share = 3,  beds = { 3, 5 },
                          members = { { count = 2, bands = { adult = 1 } }, { count = { 1, 3 }, bands = { child = 1 } },
                                      { count = { 1, 2 }, bands = { senior = 1 } } },
                          ties = { { 1, "partner", 1 }, { 1, "parent", 2 }, { 2, "sibling", 2 },
                                   { 3, "partner", 3 }, { 3, "parent", 1 }, { 3, "grandparent", 2 } } },
    seniors           = { share = 12, beds = { 0, 3 }, members = { { count = { 1, 2 }, bands = { senior = 1 } } },
                          ties = { { 1, "partner", 1 } } },
  },

  halls = { band = "young", stage = "student", share_of_walkers = 0.25 },

  lodgers = { young = 0.2, adult = 0.7, senior = 0.1 },
}

-- GETTING OUT OF A CAR'S WAY (ADR-0355; Glenn: "they don't try to jump out of the way even ... some kind of new state
-- where they are self-aware ... and will try and move out of the way of danger"). engine/ai/danger_dodge.h's rules.
--   lookahead / clearance / min_speed   a car is coming when its front reaches them within `lookahead` s, they stand
--                       within its half width plus `clearance` m of its line, and it does `min_speed` m/s or more
--   reaction_lo/hi      s from it coming to moving, each person their own between these
--   freeze              the share who stand rooted instead
--   sprint_lo/hi, sprint_for   m/s out of the way, for this long
--   dive_below, dive_boost, dive_for   closer than this (s) it is a dive: x the sprint, this long
--   knock_speed         m/s: a car's box reaching someone this fast knocks them down
--   throw_cap           m/s: nobody is thrown faster
people.dodge = {
  lookahead = 1.8, clearance = 1.0, min_speed = 3.5,
  reaction_lo = 0.25, reaction_hi = 0.65, freeze = 1 / 7,
  sprint_lo = 4.5, sprint_hi = 6.5, sprint_for = 0.75,
  dive_below = 0.45, dive_boost = 1.3, dive_for = 0.45,
  knock_speed = 2.5, throw_cap = 30.0,
}

-- CROSSING THE ROAD AT A CROSSWALK (ADR-0452). Where no lights run a crosswalk, a person steps off when no car that is
-- not already slowing or stopped for them would reach it within the gap they accept: the time to walk across, plus a
-- start-up margin of their own; a car slowing or standing means go. Once started they cross. The gap is the Highway
-- Capacity Manual's pedestrian critical headway, t = L / Sp + ts: the crossing length L walked at Sp, plus a start-up
-- and end clearance time ts (Highway Capacity Manual 2010, the two-way stop-controlled intersection chapter's critical
-- headway for a single pedestrian, with Sp = 3.5 ft/s and ts = 3 s; from memory, the chapter and equation numbers not
-- checked against the text).
--   walk_speed            m/s: Sp, 3.5 ft/s
--   start_up_lo / hi      s: each person's own ts, between these (the HCM's 3 s near the middle) [~ the spread]
--   bolder_per_second     s of margin given up for each second waited at the kerb [~]
--   bolder_floor          s: the least margin anyone keeps [~]
--   jaywalk_gap           a gap this many times bigger for someone crossing against the lights, with no right of way [~]
--   jaywalk_share         the share of people who ever cross against the lights (Glenn, 2026-11-17: a rare personal
--                         trait) [~ a judgement to put to him, not a measured rate]
people.crossing = {
  walk_speed = 1.07, start_up_lo = 2.0, start_up_hi = 5.0,
  bolder_per_second = 0.1, bolder_floor = 0.5,
  jaywalk_gap = 1.5, jaywalk_share = 0.03,
}

-- WHAT THE AGENT BRAIN'S PEOPLE OWN (ADR-0490: the brain runs people of the city's own households -- the
-- households above, in the city's real dwellings -- on a level that names `citysim.brainPeople`).
--   cars    { cars, share }: how many cars a household owns, never more than its members who may drive (a stage
--           without `walks`). The design of 2026-11-11 asks for car ownership of 60% or more [~ estimate]
--   traits  { <travel.lua trait> = share }: the share of people who have each (a board, a scooter) [~ estimate]
--   intent  what they want at each place: a row of brain.lua's `intents`
-- Their day is their role's (roles.lua), run by the brain on the sim's clock (ADR-0491).
people.brain = {
  -- THE CARS A HOUSEHOLD OWNS, BY ITS KIND OF HOME (ADR-0573): the first row whose `most_dwellings` the home's dwellings do
  -- not exceed (a row with none takes any), its shares drawn once per household. People in a block of flats own fewer
  -- cars than people in a house. [~ estimate: shares in the spirit of the UK census's cars per household by
  -- accommodation type -- detached and semi houses mostly one or two cars, purpose-built flats mostly none or one]
  cars = {
    { home = "house", most_dwellings = 1,
      shares = { { cars = 0, share = 0.15 }, { cars = 1, share = 0.45 }, { cars = 2, share = 0.33 }, { cars = 3, share = 0.07 } } },
    { home = "small block", most_dwellings = 8,
      shares = { { cars = 0, share = 0.33 }, { cars = 1, share = 0.55 }, { cars = 2, share = 0.12 } } },
    -- (flats: Glenn, 2026-12-19, wanting more cars on the road -- the UK census's 52% carless left half ci_town's
    -- households without one; a quarter carless is nearer a car-going town's flats)
    { home = "flats",
      shares = { { cars = 0, share = 0.25 }, { cars = 1, share = 0.60 }, { cars = 2, share = 0.15 } } },
  },
  -- CARS THAT DRIVE ROUND FOR EVER where people live (ADR-0739; Glenn, 2026-12-19: "a small percentage of roamers"):
  -- this many per home, nobody in them -- the traffic that is not the residents' own trips: deliveries, visitors,
  -- someone passing through. They drive everywhere, near or far from the player. [~ estimate: one car in twenty-five
  -- homes; ci_town's 1024 homes, about 40]
  roaming = { per_home = 0.04 },
  -- WHERE A CAR MAY STAND (ADR-0573): a household's car holds a free kerb space within `reach` metres' walk of home, the
  -- nearest first of the `looked_at` nearest; a car going anywhere parks by the same rule. [~ estimate: 600 m, about seven
  -- minutes' walk; 64 spaces were taken up by a block of flats' near kerbs]
  -- `residents_share`: of each kerb of each street, at most this share of its spaces is held by the households' cars,
  -- the rest left for cars arriving (a car going to work or the shops parks near the door it goes to; with every
  -- space held, there was nowhere to park and nobody drove). [~ estimate: a quarter of the kerb for visitors]
  -- `further` (Glenn, 2026-12-15: "you can't really weigh parking. You wouldn't know till you get there"): a driver
  -- with no free space within `reach` of the door -- nearing it, or beside a space just taken -- looks further out,
  -- ring by ring (metres on foot from the door), at every space in each, drives to the nearest free one and walks
  -- the rest. Never given up while a space is free anywhere in the last ring: a car left in a lane blocks the street.
  -- [~ estimates: 15 and 30 minutes' walk, then the whole of any town we have]
  -- `stall_walk_detour`: a car park's stall is reckoned this many times its straight distance from the door on foot.
  -- `manoeuvre` (ADR-0752): how a car turns into and backs out of a driveway or a car park's stall, off the lanes --
  -- speeds (m/s), the clear round its leading end kept for walkers and the gap kept behind another car on the same way
  -- (m), how far out of a garage door that is down it stops, how near the mouth a car of its own raises the door, how
  -- much of the way is left where it gives way to the street, and the clear lane it needs behind and ahead to join it.
  parking = { reach = 600, looked_at = 512, residents_share = 0.75, further = { 1200, 2400, 20000 },
              stall_walk_detour = 1.3,
              manoeuvre = { turn_in_speed = 2.5, back_out_speed = 1.6, deck_above_ground = 1.0, walker_clear = 1.4,
                            car_gap = 1.0, doorway_nose = 2.6, door_reach = 30, give_way_at = 5.0,
                            room_behind = 30, room_ahead = 3 } },
  -- THE OUTING (Glenn, 2026-12-15: "if they did drive to work, they have to drive home, so they can't just leave their
  -- car parked somewhere and take a bus home"): from leaving home to getting back is one outing. Left home in the car,
  -- every trip until the one home is made in it, but for a hop on foot: a trip ending within `hop_on_foot_m` of where
  -- the car stands (lunch near work) leaves it there. Left without it, no car is theirs to take until they are home
  -- (their day brought them there, or they stand within `at_home_m` of its door). The outing ends when the car is
  -- parked on the trip home -- by where the trip was going, not by how near home the space is (a block of flats' cars
  -- stand as much as the parking reach away). [~ estimates: ten minutes' walk; a street's length]
  outing = { hop_on_foot_m = 800, at_home_m = 150 },
  traits = { has_board = 0.08, has_scooter = 0.05 },
  intent = "be_at",
}
