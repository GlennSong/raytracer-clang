-- THE ROLES (citysim; ~/.claude/plans/citysim-roles.md, src/apps/citysim/city_roles.h)
--
-- Glenn, 2026-10-06: "Students and normal people should all have the same interface in the end. Just that students
-- should do student things and therefore we have a singular system that can describe all of the npc roles."
--
-- Every resident's day is its ROLE's agenda, compiled by one compiler (buildDayTable) -- never a table written by
-- hand for one kind of person. This file is the only copy (#192): without it, everyone stays home (logged).
--
-- WHO HOLDS A ROLE (#172; Glenn, 2026-11-01: roles are what a person is, commuting and strolling are parts of a day):
--   * a LIFE STAGE's people (people.lua: each stage without a job names its role -- child, student, at_home, retired);
--   * someone of a working stage, by the job they found: the FIRST role in `order` whose `job` takes that place;
--   * a STAFF role's, hired by the places it staffs, from the holders of a catch-all job role (`job = {}`).
--   (A LEVEL's, given to its old-driving drivers by citysim.driverRole -- the traffic lab's lab_driver -- went with the
--   old driving, ADR-0461.)
--
-- THE DAY IS AN AGENDA (ADR-0688; Glenn, 2026-12-11: "start commute 8:00 to work, work until 5 pm, eat out, go home"):
-- a list of loose entries, done in order. The person starts at home.
--   { go = "home"|"work"|"shop"|"lunch"|"campus"|"activity"|"outing",   somewhere, or something wanted --
--     want = "<want>",          what the stop is for: "any" (whatever the meters say), a meter's name, an activity's
--     as = "<label>",           what they are doing on the way (Commuting, Returning, Shopping, Lunch, Outing...)
--     at = "<mark>",            leaves HOME when the mark comes (the entry after home must have one)
--     firm = true,              kept or put off by the person's discipline and meters (needs.lua `keep`)
--     fail = "stay"|"next"|"home"|"leave"|"<name>" }   no way there: back to the stay they left (default), on past
--                               this go's stay, home, out of the loop, or to the entry named
--   { stay = hours | "<mark>",  a while, or until a mark --
--     till = "<mark>", skip_to = "<name>" }   ...ended early by a mark, going on to the entry named (default: the next)
--   { loop = { entries }, till = "<mark>" }   over and over until the mark (every stay in it ends on it)
--   Any entry may have `name` (fail and skip_to name it; it is also its state's name in the goal table). A day ends
--   going home. MARKS are each person's own times: shift_start (leave so as to arrive for it) and shift_end -- a
--   job's or a class's, or a day out's window -- and evening / evening_end, tonight's night out, on nights they go.
-- Between entries, at home with a meter low, a person goes out for it (needs.lua `gap`) -- every agenda has that.
--
-- roles.<name> = {
--   agenda = { entries }
--   roam = true                          ALWAYS DRIVING: a trip and straight on to the next, for ever (the traffic
--                                        lab's driver); no agenda
--   night_out = share                    of this role, the share out on any one night
--   job = { places = { kinds },          a job the job search finds: at these kinds of place (none: any -- the
--           hours = "authored" }         catch-all); "authored": only a place whose hours the level wrote, on them
--   staff = {                            a STAFF role: each place of these kinds pulls per_place of the catch-all job
--     places = { kinds }, per_place = n, holders living nearest it; their hours are the place's ("place": from half
--     hours = "place" | { start = { lo, hi }, finish = { lo, hi } },   an hour before it opens to a quarter after it
--     split_over = h                     closes, two shifts when that is longer than split_over hours) or fixed
--   },
--   side_job = {                         A SECOND WORK SLOT (an evening job): `share` of the role's holders work at
--     share = s, places = { kinds },     one place of these kinds near home (one of the four nearest within `reach`
--     start = { lo, hi }, finish = { lo, hi },   m, open through the shift), start to finish, on `nights` of the
--     nights = n, reach = m              nights -- a shift night is their evening, spent there
--   }
-- }

-- THE DAYS THE ROLES SHARE
-- to work, lunch about four hours in (or brought, and stays in), the afternoon, the errand home
local working_day = {
  { at = "shift_start", go = "work", firm = true, name = "ToWork" },
  { stay = 4.0, till = "shift_end", skip_to = "GoShopping", name = "AtWork" },
  { go = "lunch", fail = "AtWorkPM", name = "GoBreak" },
  { stay = 0.6, name = "OnBreak" },          -- (the stop sets its own length when it has one)
  { go = "work", fail = "AtWorkPM", name = "BackToWork" },
  { stay = "shift_end", as = "AtWork", name = "AtWorkPM" },
  { go = "shop", fail = "next", name = "GoShopping" },
  { stay = 0.5, name = "AtShop" },
  { go = "home", name = "ReturnHome" },
}
-- on the place's hours, no break out (they eat at work), straight home
local shift = {
  { at = "shift_start", go = "work", firm = true, name = "ToWork" },
  { stay = "shift_end", name = "AtWork" },
  { go = "home", name = "ReturnHome" },
}
-- to class in the teaching hall, a break between classes (the quad, the library, a run), back to class
local classes = {
  { at = "shift_start", go = "work", firm = true, name = "ToWork" },
  { loop = {
      { stay = 0.9, as = "AtWork", name = "AtWork" },
      { go = "campus", fail = "AtWork", name = "GoBreak" },
      { stay = 0.25, name = "OnBreak" },
      { go = "work", fail = "AtWork", name = "BackToWork" },
    }, till = "shift_end" },
  { go = "home", fail = "OnBreak", name = "ReturnHome" },
}
-- no job: a day out instead (the park, a cafe, the shops, round the block), stop to stop, on the day out's window
local day_out = {
  { loop = {
      { at = "shift_start", go = "outing", want = "any", fail = "leave", name = "Outing" },
      { stay = 0.05, name = "OutAndAbout" },   -- (the stop sets its own length when it has one)
    }, till = "shift_end" },
  { go = "home", fail = "OutAndAbout", name = "ReturnHome" },
}
-- the night out (on the nights they go: `night_out`): stop to stop until the evening ends. The first stop leaves FROM
-- HOME: nowhere to go is simply a night in.
local night_out = {
  { at = "evening", go = "activity", want = "any", fail = "home", name = "GoOut" },
  { loop = {
      { stay = 0.05, name = "OutTonight" },
      { go = "activity", want = "any", fail = "leave", name = "NextStop" },
    }, till = "evening_end" },
  { go = "home", fail = "home", name = "HomeTonight" },
}
-- one day after another
local function day(...)
  local out = {}
  for _, part in ipairs({ ... }) do
    for _, e in ipairs(part) do out[#out + 1] = e end
  end
  return out
end

roles = {
  order = { "shopkeeper", "worker", "student", "child", "at_home", "retired",
            "teacher", "librarian", "manager", "waiter", "cook", "clerk", "bartender" },

  -- keeps a shop whose hours the level wrote: a working day, on the shop's hours
  shopkeeper = {
    agenda = day(working_day, night_out),
    night_out = 0.15,
    job = { places = { "shop", "cafe", "restaurant", "supermarket", "bar", "club" }, hours = "authored" },
  },
  -- any other job: a working day
  worker = {
    agenda = day(working_day, night_out),
    night_out = 0.22,
    job = {},
    -- HOW FAR THEIR JOB IS (ADR-0573; Glenn, 2026-12-01: "an office worker would have to go downtown ... other people
    -- may work in other towns completely"): a share works at the nearest place that takes them; the rest weigh each
    -- place by its floor area and by distance (exp(-d / falloff_m)), so the big offices downtown draw the most; a share
    -- is willing to work in another town (by train, or by car where their household has one standing).
    -- [~ estimate: about one in ten works locally; a mean commute of a few km; about one in eight crosses to another
    -- town, in the spirit of the UK census's travel-to-work distances]
    commute = { nearby = 0.10, other_town = 0.12, falloff_m = 4000, most_m = 20000 },
  },
  -- classes, and a night out
  student = {
    agenda = day(classes, night_out),
    night_out = 0.40,
    -- three in ten work evenings near the hall, on three nights in five
    side_job = { share = 0.3, places = { "cafe", "restaurant", "bar", "shop", "supermarket" },
                 start = { 17.5, 18.5 }, finish = { 21.5, 23.0 }, nights = 0.6, reach = 1500 },
  },
  -- no job: a day out instead (the park, a cafe, the shops, round the block). A child is never out at night alone.
  -- ...the playground, a game of tag, a skateboard round the block (activities.lua kid_outing)
  child = {
    agenda = day(day_out),
    night_out = 0,
  },
  at_home = {
    agenda = day(day_out, night_out),
    night_out = 0.30,
  },
  retired = {
    agenda = day(day_out, night_out),
    night_out = 0.15,
  },

  -- THE STAFF (Glenn: "you'd need teachers for the students, managers for shops, waiters for restaurants")
  -- a teacher's and a librarian's day is a worker's, on the campus's hours
  teacher = {
    agenda = day(working_day, night_out),
    night_out = 0.15,
    staff = { places = { "teaching" }, per_place = 4, hours = { start = { 7.5, 8.5 }, finish = { 16.0, 17.5 } } },
    -- (a staff role's commute: how far on foot it hires from, most_m [~ estimate]; was 1.5 km for every role)
    commute = { most_m = 3000 },
  },
  librarian = {
    agenda = day(working_day, night_out),
    night_out = 0.15,
    staff = { places = { "library" }, per_place = 2, hours = { start = { 8.5, 9.0 }, finish = { 17.0, 18.5 } } },
    commute = { most_m = 2500 },
  },
  -- a manager runs the place: its hours, lunch out, the errand home
  manager = {
    agenda = day(working_day, night_out),
    night_out = 0.12,
    staff = { places = { "shop", "supermarket", "cafe", "restaurant", "bar", "club" }, per_place = 1, hours = "place" },
    commute = { most_m = 2500 },
  },
  -- the floor: on the place's hours, no break out (they eat at work), straight home
  waiter = {
    agenda = day(shift, night_out),
    night_out = 0.10,
    staff = { places = { "restaurant", "cafe" }, per_place = 3, hours = "place" },
    commute = { most_m = 1500 },
  },
  cook = {
    agenda = day(shift, night_out),
    night_out = 0.08,
    staff = { places = { "restaurant" }, per_place = 2, hours = "place" },
    commute = { most_m = 2000 },
  },
  clerk = {
    agenda = day(shift, night_out),
    night_out = 0.15,
    staff = { places = { "supermarket", "shop" }, per_place = 2, hours = "place" },
    commute = { most_m = 1500 },
  },
  bartender = {
    agenda = day(shift, night_out),
    night_out = 0.05,
    staff = { places = { "bar", "club" }, per_place = 2, hours = "place" },
    commute = { most_m = 2000 },
  },
}
