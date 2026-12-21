-- THE ACTIVITY CATALOG (citysim; ~/.claude/plans/activities-framework.md, src/apps/citysim/activities.h)
--
-- WHAT a body can go and do, who may, and which meters (needs.lua) it refills. The citysim reads this at load; there is
-- no C++ copy (#192). WHO goes where is the one chooser (CitySim::chooseActivity, ADR-0680): a person wanting
-- something (a meter's name, an activity's, or "any") is offered the rows that serve it and that have a site for them
-- now, and needs.lua's `score` weighs each by how low the meters it refills are. (The hand-weighted menus per role and
-- hour it replaced are gone: the hours are each row's own, and the meters do the rest.)
--
-- activities.<name> = {
--   refills    = { <meter> = amount (0..1), ... }   what going does them good; a row that refills nothing is offered
--                             only when asked for by name (or `first`)
--   only_for   = { roles }    only these roles (roles.lua names); default anyone
--   not_for    = { roles }    never these (a bar: not a child's)
--   first      = true          taken before any weighing whenever it has a site for them (an evening shift)
--   sites      = { kinds } -- places: cafe restaurant bar club shop supermarket civic park library teaching quad field office;
--                             spots: seat bed stand loop pitch watch; areas: lawn pitch plaza (a paseo) beach shore playground;
--                             or street;
--                             or side_job (the agent's own evening job, on a shift night)
--   tags       = { campus | park | sports | beach | transit }   -- a spot site must carry them all
--   exclude    = { ... }       -- ...and none of these (the same names)
--   hours      = { lo, hi }    when it is offered (default all day; may wrap midnight)
--   minutes    = { lo, hi }    how long (default: what that kind of site keeps a visitor)
--   distance   = { lo, hi }    straight line from where the agent stands (default 0-650 m)
--   nearest    = k             one of the k nearest candidates (default: any in the band)
--   walkers_only, in_shift, bring_own_eighths = n
--   any_hour_by_name           its hours bind a free choice only; a stop asking for it by name takes it at any hour
--   from       = "home"      the distance band is measured from home (an errand near home), not from here
--   carries    = n           LOADS it sends them away carrying (1: a bag or two of shopping; ADR-0733): the trip to it
--                             is priced carrying them (they go meaning to bring them back) and so is every trip after
--                             it until home, by travel.lua `carrying` -- a heavy shop tips the trip to the car or the bus
--   perform    = inside | outside | spot | wander | roam
--   a GROUP (perform = roam, sites = { "pitch" }): roles = { { name, n, speed = { lo, hi }, zone = -1 | 0 | 1 } },
--     min_players (it starts with them), gather_minutes (given up after), swap_at (0..1: the zones swap)
--     formation = roam | circle | pair | spread, radius (a ring's least radius, a pair's distance, a spread's
--     spacing), spacing (a ring's rim per member, 0.75 m); a role's pose = stand | sit_ground | lie, and idle = the
--     kit loops played on the spot while held standing, a name or a list ({ "talk", "listen", "laugh" }): one after
--     another, picked by who and when, a name twice as often when listed twice (character.lua lists the loops)
--   during     = "activity"   only offered while that activity is running within reach (watching it)
-- }
-- [~ estimate: the refill amounts are first guesses, to be tuned by watching day_lab.]

activities = {
  order = { "bench", "across_town", "park_visit", "coffee", "browse", "groceries", "meal", "civic_visit",
            "walk_round_block", "lunch", "breakfast", "campus_bench", "jog", "study", "quad_time", "kickabout", "watch_game",
            "chat", "picnic", "sunbathe", "catch", "beach_day", "lounger", "beach_stroll", "errand", "dinner", "drinks", "clubbing", "college_club", "side_job",
            "play", "tag", "skate", "scoot" },

  -- A DAY OFF'S STOPS
  -- (not a bus shelter's bench: nobody walks 500 m to sit in one; it is for the people waiting there, ADR-0575)
  bench            = { refills = { energy = 0.3, fun = 0.1 },
                       sites = { "seat" }, exclude = { "transit" }, distance = { 30, 500 }, nearest = 4, perform = "spot" },
  across_town      = { refills = { fun = 0.5, social = 0.2 }, not_for = { "child", "student" },
                       sites = { "park", "quad", "field", "civic", "library", "teaching", "restaurant", "cafe" },
                       distance = { 1200, 3000 } },
  park_visit       = { refills = { fun = 0.4, energy = 0.1 },
                       sites = { "park", "quad", "field" }, distance = { 60, 650 }, perform = "outside" },
  coffee           = { refills = { hunger = 0.3, social = 0.3, energy = 0.2 },
                       sites = { "cafe" }, distance = { 60, 650 } },
  -- (CARRYING, Glenn 2026-12-18: "An errand to buy something would require a car potentially. A multi-errand run
  -- might require a car or public transit": a browse brings home a bag now and then, a supermarket shop the week's
  -- [~ estimates: half a load, two loads])
  browse           = { refills = { fun = 0.4 }, carries = 0.5,
                       sites = { "shop" }, distance = { 60, 650 } },
  groceries        = { refills = { hunger = 0.2, fun = 0.1 }, not_for = { "child" }, carries = 2,
                       sites = { "supermarket" }, distance = { 60, 650 } },
  meal             = { refills = { hunger = 0.9, social = 0.4 },
                       sites = { "restaurant" }, hours = { 11.5, 21.5 }, distance = { 60, 650 } },
  civic_visit      = { refills = { fun = 0.2 },
                       sites = { "civic", "library", "teaching" }, distance = { 60, 650 } },
  walk_round_block = { refills = { fun = 0.2, energy = 0.05 },
                       sites = { "street" }, distance = { 150, 450 }, perform = "wander", walkers_only = true },

  -- LUNCH OUT: walkers in their shift; three in eight brought theirs
  -- LUNCH at midday, when they are done with the morning (Glenn, 2026-12-17: "at noon or 1 ... ideally, but it depends
  -- when the npc is done their previous thing"); a worker's meal break asks for it by name, at whatever hour their
  -- shift puts it (a night shift's at 3 am), so its hours bind a free choice only
  lunch            = { refills = { hunger = 0.9, social = 0.3 },
                       sites = { "cafe", "restaurant" }, hours = { 11.5, 14.5 }, any_hour_by_name = true,
                       distance = { 0, 600 }, nearest = 4, walkers_only = true, in_shift = true, bring_own_eighths = 3 },
  -- BREAKFAST out, in the morning: a cafe near where they are
  breakfast        = { refills = { hunger = 0.7, social = 0.2, energy = 0.2 },
                       sites = { "cafe" }, hours = { 6.5, 10.5 }, distance = { 0, 600 }, nearest = 4, walkers_only = true },

  -- THE ERRAND on the way home: a supermarket or a store near HOME, one of the three nearest open
  errand           = { refills = { hunger = 0.2 }, not_for = { "child" }, carries = 1,
                       sites = { "supermarket", "shop" }, from = "home", distance = { 0, 700 }, nearest = 3 },

  -- THE NIGHT (Glenn: "we would want restaurants and clubs and such for a night life ... College clubs"): dinner out,
  -- drinks at a bar, a club late, a college club's meeting on campus. Farther than a day's stops: a night out is worth
  -- the walk (or the bus).
  dinner           = { refills = { hunger = 0.9, social = 0.5 }, not_for = { "child" },
                       sites = { "restaurant" }, hours = { 17.5, 22.5 }, minutes = { 50, 100 }, distance = { 60, 1200 } },
  drinks           = { refills = { social = 0.8, fun = 0.5 }, not_for = { "child" },
                       sites = { "bar" }, hours = { 16.5, 1.5 }, distance = { 60, 1200 } },
  clubbing         = { refills = { fun = 0.9, social = 0.6 }, not_for = { "child" },
                       sites = { "club" }, hours = { 21.5, 2.5 }, distance = { 100, 2500 }, nearest = 3 },
  college_club     = { refills = { social = 0.6, fun = 0.4 }, only_for = { "student" },
                       sites = { "teaching", "library" }, hours = { 18, 22 }, minutes = { 50, 90 }, distance = { 0, 1e9 },
                       nearest = 2 },
  -- AN EVENING SHIFT (roles.lua side_job): on a shift night, to the agent's own evening job, there until the evening
  -- (the shift) is over -- its length is the shift's, so the stop outlasts it
  side_job         = { first = true,
                       sites = { "side_job" }, minutes = { 600, 600 }, distance = { 0, 1e9 }, nearest = 1 },

  -- A CHILD'S DAY OUT (Glenn, 2026-11-02: "The kids should at least go and play. Roam around the neighborhood on
  -- skateboards or play at parks and playgrounds"): the playground, a game of tag on a park's lawn, a ride round the
  -- block on a skateboard or a scooter (ride = { kind, pace = { lo, hi } times walking speed })
  play             = { refills = { fun = 0.9, social = 0.3 }, only_for = { "child" },
                       sites = { "playground" }, hours = { 8, 20 }, distance = { 0, 900 }, nearest = 3, perform = "roam",
                       formation = "roam", minutes = { 30, 75 }, min_players = 1, gather_minutes = 15,
                       roles = { { name = "kid", n = 8, speed = { 0.8, 2.6 } } } },
  tag              = { refills = { fun = 0.8, social = 0.4 }, only_for = { "child" },
                       sites = { "lawn" }, hours = { 9, 20 }, distance = { 0, 700 }, nearest = 4, perform = "roam",
                       formation = "roam", minutes = { 15, 30 }, min_players = 2, gather_minutes = 10,
                       roles = { { name = "runner", n = 6, speed = { 1.2, 3.2 } } } },
  skate            = { refills = { fun = 0.7 }, only_for = { "child" },
                       sites = { "street" }, hours = { 8, 20 }, distance = { 150, 600 }, perform = "wander",
                       walkers_only = true, ride = { kind = "skateboard", pace = { 2.0, 2.6 } } },
  scoot            = { refills = { fun = 0.6 }, only_for = { "child" },
                       sites = { "street" }, hours = { 8, 20 }, distance = { 150, 500 }, perform = "wander",
                       walkers_only = true, ride = { kind = "scooter", pace = { 1.5, 2.0 } } },

  -- A STUDENT'S BREAK
  campus_bench     = { refills = { energy = 0.3, fun = 0.1 }, only_for = { "student" },
                       sites = { "seat" }, tags = { "campus" }, distance = { 0, 600 }, nearest = 6, perform = "spot" },
  jog              = { refills = { fun = 0.4 }, only_for = { "student" },
                       sites = { "loop" }, tags = { "campus" }, distance = { 0, 900 }, nearest = 6, perform = "spot" },
  study            = { refills = { fun = 0.1, social = 0.1 }, only_for = { "student" },
                       sites = { "library" }, distance = { 0, 1e9 }, nearest = 1 },
  quad_time        = { refills = { fun = 0.3, social = 0.2 }, only_for = { "student" },
                       sites = { "quad" }, distance = { 0, 1e9 }, nearest = 1, perform = "outside" },

  -- A KICKABOUT on the campus pitch: two sides of five, each in its half, swapping ends at half time; it starts with
  -- six there, and is given up if it has not after twenty minutes
  kickabout        = { refills = { fun = 0.9, social = 0.5 }, only_for = { "student" },
                       sites = { "pitch" }, tags = { "campus" }, distance = { 0, 900 }, nearest = 3, perform = "roam",
                       minutes = { 30, 45 }, min_players = 6, gather_minutes = 20, swap_at = 0.5,
                       roles = { { name = "home", n = 5, speed = { 1.5, 4.0 }, zone = 0 },
                                 { name = "away", n = 5, speed = { 1.5, 4.0 }, zone = 1 } } },
  -- ...and watching it from the stand (only while one is on)
  watch_game       = { refills = { fun = 0.5, social = 0.3 }, only_for = { "student" },
                       sites = { "seat" }, tags = { "sports" }, distance = { 0, 900 }, nearest = 6, perform = "spot",
                       minutes = { 15, 40 }, during = "kickabout" },

  -- ON THE LAWNS (a park's, the quad's): groups that settle rather than run about. A CHAT -- a ring standing, facing
  -- in, that anyone passing may join (up to six); a PICNIC -- a ring sitting on the grass; SUNBATHING -- lying side
  -- by side; CATCH -- two, ten metres apart, stepping about
  chat             = { refills = { social = 0.8 },
                       sites = { "lawn", "plaza", "beach" }, hours = { 7, 22 }, distance = { 0, 650 }, nearest = 4, perform = "roam",
                       -- (a ring as people stand to talk: a pair 1.4 m apart, a metre and more between neighbours)
                       formation = "circle", radius = 0.7, spacing = 1.1, minutes = { 10, 25 }, min_players = 2, gather_minutes = 12,
                       roles = { { name = "talker", n = 6, speed = { 1.1, 1.6 }, pose = "stand", idle = { "talk", "talk", "listen", "listen", "listen", "laugh" } } } },
  picnic           = { refills = { hunger = 0.5, social = 0.6, fun = 0.3 },
                       sites = { "lawn", "beach" }, hours = { 11, 15.5 }, distance = { 0, 650 }, nearest = 4, perform = "roam",
                       formation = "circle", radius = 0.85, minutes = { 30, 60 }, min_players = 1, gather_minutes = 15,
                       roles = { { name = "picnicker", n = 4, speed = { 1.1, 1.6 }, pose = "sit_ground" } } },
  sunbathe         = { refills = { energy = 0.4, fun = 0.4 },
                       sites = { "lawn", "beach" }, hours = { 10, 17 }, distance = { 0, 650 }, nearest = 4, perform = "roam",
                       formation = "spread", radius = 1.6, minutes = { 20, 45 }, min_players = 1, gather_minutes = 10,
                       roles = { { name = "sunbather", n = 2, speed = { 1.1, 1.6 }, pose = "lie" } } },
  catch            = { refills = { fun = 0.6, social = 0.4 },
                       sites = { "lawn", "beach" }, hours = { 9, 20 }, distance = { 0, 650 }, nearest = 4, perform = "roam",
                       formation = "pair", radius = 9, minutes = { 10, 25 }, min_players = 2, gather_minutes = 10,
                       roles = { { name = "catcher", n = 2, speed = { 1.1, 1.6 }, pose = "stand" } } },
  -- A DAY AT THE BEACH (Glenn: "people actually hanging out on the beach lounging and sunbathing"): an hour or two on
  -- the sand, lying out in fours, worth a longer walk than a lawn
  beach_day        = { refills = { fun = 0.8, energy = 0.3 },
                       sites = { "beach" }, hours = { 10, 18 }, distance = { 0, 2000 }, nearest = 4, perform = "roam",
                       formation = "spread", radius = 2.0, minutes = { 60, 150 }, min_players = 1, gather_minutes = 10,
                       roles = { { name = "sunbather", n = 4, speed = { 1.1, 1.6 }, pose = "lie" } } },
  -- ...or on a LOUNGER under an umbrella (Glenn, 2026-11-02: "lounge chairs -- a new type of chair that the agents and
  -- player can use"): the beach's row for hire, one of the six nearest free
  lounger          = { refills = { energy = 0.5, fun = 0.4 },
                       sites = { "bed" }, tags = { "beach" }, hours = { 9, 18 }, distance = { 0, 2000 }, nearest = 6,
                       perform = "spot", minutes = { 60, 150 } },
  -- ...and A STROLL on the sand (Glenn: "people walking around the beach too -- on the sand"): up to three, ambling
  -- from point to point along the shore's wet sand
  beach_stroll     = { refills = { fun = 0.5, social = 0.1 },
                       sites = { "shore" }, hours = { 8, 20 }, distance = { 0, 2000 }, nearest = 4, perform = "roam",
                       formation = "roam", minutes = { 15, 40 }, min_players = 1, gather_minutes = 15,
                       roles = { { name = "stroller", n = 3, speed = { 0.8, 1.2 }, pose = "stand" } } },
}

