-- HOW PEOPLE GET ABOUT (the trip planner: src/apps/citysim/trip_plan.h; ADR-0415, ADR-0440)
--
-- One row per way of travelling. A person going somewhere prices every row they can use as a whole trip, BY ESTIMATE
-- (straight lines and detours: nothing is routed until a leg begins, ADR-0689), and takes the fewest weighted minutes (a minute of a way counts `weight` minutes). Ties go to the earlier row. A way that needs a
-- vehicle they own starts with getting to it and ends with getting from where they leave it to the door, each by the
-- cheapest way on foot the person has (walking, or a board for someone who has one). Adding a way is a row here, plus
-- its execution where it moves a person differently.
--
--   name           what it is called (the plan and the trip? line say it)
--   network        "footpaths" (where walkers go), "roads" (where cars go), "bus" (the road file's bus lines: on foot
--                  to a stop, the wait, the ride round the line, on foot from a stop; ADR-0484) or "rail" (the trains:
--                  on foot to a station, its way in, the wait on the platform, the ride, the way out, on foot on)
--   stop_reach_m   BUS AND RAIL ONLY: a stop is considered only this far (straight line) from where a trip begins or
--                  ends. Left out: 800
--   detour         FOOTPATHS AND ROADS: how much longer the route is than the straight line (ADR-0689). A way is CHOSEN
--                  by estimate -- each leg's straight line times its detour, at its speed -- and each leg is routed only
--                  when it begins. MEASURED, not guessed: the medians of level_trip_estimates_fit_the_routes over 400 pairs
--                  of ci_town's markers, 2026-12-12 (on foot 1.39; by car 1.70)
--   estimate_kmh   ROADS ONLY: the speed along the route the estimate drives at -- the lane router's own time over the
--                  route's metres, measured as above (54.4 km/h: the posted limits, freeways included)
--   speed_kmh      FOOTPATHS ONLY: average door-to-door speed, crossings included. A way on the roads has none:
--                  its minutes are the driving's lane router's own time for the route it takes -- each lane at its
--                  posted limit (rules/control_policy.lua, capped by the vehicle's top speed) -- the time the route
--                  was chosen by (ADR-0416)
--   start_minutes  fixed minutes at the start of a leg of it (unlocking, pulling out)
--   end_minutes    fixed minutes at its end (finding a space, parking, locking up)
--   set_off_wait_minutes  OPTIONAL: the longest a leg of it waits to set off. A car ready to leave its kerb space
--                  waits for the lane beside it to be clear (and the lanes leading into that one, for 30 m back);
--                  after this long the person gives the car up as blocked and plans again without it (the agent
--                  brain's `blocked` event, ADR-0442). Left out or 0: it waits for as long as it takes
--   own_vehicle   needs a vehicle the person owns, where it stands; not priced while someone else has it
--   access         OPTIONAL: fixes the way used to reach that vehicle and to leave it (a row's name). Left out, the
--                  usual: the cheapest way on foot the person has
--   requires       OPTIONAL: a trait from `traits` below. The row is priced only for people who have it
--   longest_leg_minutes  OPTIONAL: the longest leg it suits. A leg that would take longer is not made this way
--   begins_in      what a person is doing when a leg of it begins: a state of brain.lua (the agent brain, ADR-0440)
--   weight         how much the person minds a minute of it (1 = a plain minute)
--   rain           OPTIONAL: { per_mm_h = x, most = y }: the weight times (1 + x per mm an hour of rain falling where
--                  the trip sets out), no further from 1 than y (a negative x and a y under 1: minded LESS in the rain)
--   cold           OPTIONAL: { below_c = t, per_degree = x, most = y }: the weight times (1 + x per degree it FEELS
--                  below t there -- the air's temperature, the wind chilling cold air), no further from 1 than y.
--                  Both read the weather simulation where and when the trip sets out (ADR-0611). Left out: 1 always
--   carrying       OPTIONAL: { per_load = x, most = y }: the weight times (1 + x per load of shopping carried on the trip --
--                  activities.lua `carries`, ADR-0733), no further from 1 than y. Left out: 1 however much is carried
--   colour         the plan's line for it, drawn in the world (r, g, b in 0..1)

travel = {
  -- WHAT A PERSON CAN HAVE that a way requires (at most 8). Who has which is dealt with the population.
  traits = { "has_board", "has_scooter" },
  modes = {
    -- IN THE RAIN AND THE COLD (Glenn, 2026-12-02: "If it's cold or raining, a bus is more pleasant than walking"): a
    -- minute on foot is minded more as the rain falls harder (light rain, 1 mm/h, 1.15; moderate, 4 mm/h, 1.6; heavy,
    -- 10 mm/h and over, 2.5) and as it feels colder under 12 C (3% a degree: at 2 C, 1.3); a minute on small wheels more
    -- again (wet decks, spray, cold hands); a minute in a car, on a bus or a train, dry and warm, a little less. Every
    -- walk to a stop or from a car is walking's, so the rain prices those too. [~ ESTIMATES, to tune by watching: none
    -- measured]
    -- IN THE HEAT AND THE SUN (Glenn, 2026-12-17: "Hot and sunny is also a weather factor and not just rain"): a minute
    -- on foot is minded more as it feels hotter than 26 C, 4% a degree, at most 1.8; full sun on a clear day adds 7 C
    -- to how hot it feels (the sun's share of a "feels like" in the open: UTCI in full sun runs some 5-10 C over the
    -- shade's, ESTIMATE). A minute on a bus or in a car, out of the sun, a little less.
    -- A PERSON'S OWN PACE (ADR-0727): `paced` -- walking's 5 km/h is an adult's; a person walks it times their pace
    -- (people.lua `pace` by age, times their gait), and minds a minute of it as much as they mind walking (needs.lua
    -- trait `minds_walking`).
    -- CARRYING (ADR-0733; Glenn, 2026-12-18: "An errand to buy something would require a car potentially. A
    -- multi-errand run might require a car or public transit"): a minute on foot with a load of shopping (a bag or
    -- two) is minded 40% more, two loads 80%, at most 2.2 times; on small wheels more again (a bag on the bars); on a
    -- bus or a train a little (the bags at your feet); in a car's boot not at all. Every walk to and from the car
    -- carries it too, so a car left far from home is a long walk with the bags. [~ ESTIMATES, to tune by watching how
    -- many shops are driven to]
    { name = "walk", network = "footpaths", speed_kmh = 5.0, detour = 1.4, start_minutes = 0.0, end_minutes = 0.0,
      own_vehicle = false, weight = 1.0, paced = true, rain = { per_mm_h = 0.15, most = 2.5 },
      carrying = { per_load = 0.4, most = 2.2 },
      cold = { below_c = 12.0, per_degree = 0.03, most = 1.6 },
      heat = { above_c = 26.0, per_degree = 0.04, most = 1.8, sun_adds_c = 7.0 },
      -- SLOWER IN THE HEAT (ADR-0728): 1.5% a degree it feels over 24 C (heat index: the humidity in), no slower than
      -- 0.8 -- people stroll in a heat wave [~ estimate: field counts find walking speed falls some 5-15% in hot weather]
      heat_pace = { above_c = 24.0, per_degree = 0.015, least = 0.8 },
      begins_in = "walking", colour = { 0.25, 0.95, 0.35 } },
    -- (set_off_wait_minutes is an ESTIMATE, not measured: about one cycle of a traffic light, after which a queue
    -- standing beside the space has had its chance to move on)
    -- (start and end minutes: how long getting in and pulling out, and parking and getting out, take where they can
    -- be seen -- 7.5 s and 15 s, ESTIMATES (Glenn, 2026-12-13: changing from one way of travelling to another should
    -- not take minutes; "we should see the car moving in 5-10 s"). They were 2 minutes each, set as a price so a short drive lost to a walk, and the person
    -- sat in the car for both.)
    { name = "car", network = "roads", detour = 1.7, estimate_kmh = 54, start_minutes = 0.125, end_minutes = 0.25, set_off_wait_minutes = 1.5,
      own_vehicle = true, weight = 1.0, rain = { per_mm_h = -0.01, most = 0.95 },
      cold = { below_c = 12.0, per_degree = -0.005, most = 0.95 },
      heat = { above_c = 26.0, per_degree = -0.005, most = 0.95, sun_adds_c = 7.0 }, begins_in = "pulling_out", colour = { 0.25, 0.55, 1.0 } },
    -- SMALL WHEELS: a faster way of doing a leg on foot, not a vehicle to be parked (agent-brain-design.md section
    -- 12). The numbers are ESTIMATES, not measured: a skateboard cruises at 10 to 14 km/h and a kick scooter a
    -- little faster, less the crossings; a minute of either is minded a little more than a minute of walking (the
    -- effort, the pavement); and neither is taken for a long leg.
    { name = "skateboard", network = "footpaths", speed_kmh = 10.0, detour = 1.4, start_minutes = 0.0, end_minutes = 0.0,
      own_vehicle = false, requires = "has_board", longest_leg_minutes = 15.0, weight = 1.2,
      rain = { per_mm_h = 0.25, most = 3.0 }, cold = { below_c = 12.0, per_degree = 0.04, most = 1.8 },
      heat = { above_c = 26.0, per_degree = 0.03, most = 1.6, sun_adds_c = 7.0 },
      carrying = { per_load = 0.7, most = 3.0 }, begins_in = "on_small_wheels", colour = { 0.95, 0.45, 0.85 } },
    { name = "scooter", network = "footpaths", speed_kmh = 12.0, detour = 1.4, start_minutes = 0.0, end_minutes = 0.0,
      own_vehicle = false, requires = "has_scooter", longest_leg_minutes = 20.0, weight = 1.2,
      rain = { per_mm_h = 0.25, most = 3.0 }, cold = { below_c = 12.0, per_degree = 0.04, most = 1.8 },
      heat = { above_c = 26.0, per_degree = 0.03, most = 1.6, sun_adds_c = 7.0 },
      carrying = { per_load = 0.7, most = 3.0 }, begins_in = "on_small_wheels", colour = { 0.60, 0.90, 0.95 } },
    -- BY BUS (ADR-0484) AND BY TRAIN (step 4f): a ride's minutes are its line's timetable -- the mean wait at the stop,
    -- HALF THE LINE'S HEADWAY (bus_service.json `headway_minutes`; a rail line's lap over its trains), the way in and
    -- out of a station, each stretch's running time and each stop's dwell -- so the row has no start minutes of its own.
    -- A minute aboard is minded as a plain minute. (ESTIMATES: the wait is the textbook half headway when people do not
    -- time their arrival; TCRP Report 165, chapter 4.) A station is worth a longer walk than a bus stop: 2 km.
    { name = "bus", network = "bus", start_minutes = 0.0, end_minutes = 0.0, own_vehicle = false, weight = 1.0,
      rain = { per_mm_h = -0.01, most = 0.95 }, cold = { below_c = 12.0, per_degree = -0.005, most = 0.95 },
      heat = { above_c = 26.0, per_degree = -0.005, most = 0.95, sun_adds_c = 7.0 }, stop_reach_m = 800, carrying = { per_load = 0.1, most = 1.3 }, begins_in = "waiting", colour = { 0.95, 0.75, 0.15 } },
    { name = "train", network = "rail", start_minutes = 0.0, end_minutes = 0.0, own_vehicle = false, weight = 1.0,
      rain = { per_mm_h = -0.01, most = 0.95 }, cold = { below_c = 12.0, per_degree = -0.005, most = 0.95 },
      heat = { above_c = 26.0, per_degree = -0.005, most = 0.95, sun_adds_c = 7.0 }, stop_reach_m = 2000, carrying = { per_load = 0.1, most = 1.3 }, begins_in = "waiting", colour = { 0.55, 0.60, 0.95 } },
  },
  -- THE KINDS OF ROAD a drive is told apart by: the plan says each leg's metres on each kind ("420 m streets,
  -- 1,350 m freeway, 2 ramps") and draws each kind's part of the line in its colour (none: the way's own).
  --   name     what the plan calls it          classes  the router's road classes it covers
  --   one      one of a counted kind           count    say how many separate stretches, not metres
  road_kinds = {
    { name = "streets", classes = { "arterial", "collector", "local", "alley" } },
    { name = "freeway", classes = { "freeway" }, colour = { 1.0, 0.45, 0.10 } },
    { name = "ramps", one = "ramp", classes = { "ramp" }, count = true, colour = { 1.0, 0.80, 0.20 } },
  },
  -- Where a person picks a destination when told "somewhere near" or "somewhere far": straight-line metres from
  -- where they stand.
  -- river_town is about 1.2 km across. The lab's person lives in the houses at the end of the south-west freeway
  -- stub (agent_lab citysim.homeNear, ADR-0416), whose nearest other buildings in town are about 500 m off, so
  -- "near" reaches 700 m. (A share of the reachable buildings, nearest third and farthest third, would fit any town
  -- and any home; these are plain metres for now.)
  near = { 100, 700 },
  far = { 700, 4000 },
}
