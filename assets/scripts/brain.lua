-- THE AGENT BRAIN'S STATES (docs/agent-brain-design.md section 5; ADR-0440; src/apps/citysim/brain/)
--
-- What a person can be doing at one moment, the events each state accepts, and what each event leads to. Read once at
-- load into flat tables; the machine in C++ runs them and names no state itself. What a state DOES (ask a skill to walk
-- this person, take the car, start the clock) is a small set of C++ functions registered under the state's name
-- (brain_states.cpp). Loading refuses a state here with no functions there, and functions there with no state here.
--
-- Words: an EVENT is a report delivered to one person ("arrived", "your car is gone"). A SKILL is a system that moves a
-- body (walking, driving); a state asks one and waits for its report. A LEG is one part of a trip made one way. NEAR
-- people have skills running; FAR people (most of the island) have none, and the clock stands in for the skill.
--
-- intents: what a person can want.
--   name      what it is called
--   arrive    the state they are in once the intent's place is reached
--
-- events: every report and interruption.
--   name       what it is called
--   otherwise  what it does in a state whose row does not list it: a state's name, or a verb (below). A state that
--              HOLDS answers only what its own row lists; `otherwise` never moves a held person.
--
-- states:
--   name    what it is called
--   label   what a person in it is said to be doing, on screen ("getting into the car"); left out: the name
--   group   for the reader: travelling, transit, at_place, resting, body, held
--   skill   the skill it asks: "walk", "drive", "ride", or "none"
--   ends    "never": only an event ends it.
--           "skill": for a near person the skill's report ends it; for a far person the clock does.
--           "clock": the clock ends it for everyone.
--   clock   the event raised when the state's planned time is up (needed unless ends = "never")
--   where   where the person is while in it: "place" (where they last arrived or set out from), "leg_start",
--           "along_leg" (between the leg's ends, by how much of the planned time has gone), "leg_end"
--   holds   true: entering it interrupts what the person was doing. The interrupted state and how much of its time was
--           left are kept, for `resume`.
--   seen    false: the person is out of sight while in it (inside a building), and not drawn. Left out: seen
--   seconds how long it lasts, for a state the clock ends whose time is its own and not a leg's (`no_way`)
--   on      event = what it leads to: a state's name, or a verb
--
-- THE VERBS (the machine's own mechanisms):
--   next_leg        this leg is done: begin the plan's next leg, or, after the last, arrive
--   replan          drop the plan and plan again from where the person stands
--   replan_without  the same, first ruling out the way of the leg that failed, for as long as this intent lasts
--   replan_afresh   the same, first allowing again every way that was ruled out (ADR-0443): how a person with no way
--                   there tries again
--   resume         leave a state that holds and carry on with what was interrupted, from where it had got to
--   redirect        stay in this state and in the vehicle of the leg under way, and go somewhere else in it: the plan
--                   is made again as "in this vehicle from here to the space nearest the place now wanted, then on
--                   foot", the old space is let go and the new one held, and the skill is told the new end (ADR-0442).
--                   Only for a state C++ can send elsewhere (driving). When no such plan can be made, nothing changes
--   ignore          nothing happens
--   refuse          nothing happens, and it is counted as an event that should not have come
--
-- A NEW INTENT THAT A STATE IGNORES IS NOT LOST: it is delivered again on entering each later state of the same trip.
-- So a driver told to be somewhere else while pulling out is redirected as the drive begins, and one told while parking
-- finishes parking and plans again as they step out of the car (the walking row's `new_intent = "replan"`).
--
-- THE RULE FOR A LEG THAT FAILS is the events' `otherwise`: plan again from here, ruling out what failed.
--
-- Which state a leg of each way of travelling begins in is the way's own row (travel.lua `begins_in`).
-- States marked NOT BUILT are registered in C++ as such: nobody can enter one yet, and trying says so.

brain = {
  -- a new person is where they want to be, in their intent's `arrive` state; this one only when that is not built
  start = "indoors",
  no_plan = "no_way",           -- wants to be somewhere and has no way there
  intent_event = "new_intent",  -- how a new intent arrives
  -- sent to a person when something they plan with has changed: their household's car became free or was moved, they
  -- were given or lost a board (ADR-0443)
  changed_event = "things_changed",
  -- CHECK-INS (ADR-0690; Glenn, 2026-12-10: "head in their direction. Then if something happens they switch gears"):
  -- a near person in a state with a `late` row, still in it at its planned time times `factor` plus `slack_seconds`,
  -- is sent this event, and again every `again_seconds` while they stay in it. Each state's `on` says what they do:
  -- the change of gear. (A far person is never late: the clock stands for their trip.)
  late_event = "running_late",
  -- NEARING (fluid days step 4): a near person in a state with a `near` row comes within its `metres` of the leg's end
  -- and is sent this event, once per leg end. A driver answers it by choosing the space now (`choose_space`): the free
  -- space nearest the door, held from then on. The plan's space is only an estimate and is never held. On foot, the
  -- trip's last leg, it is the place their day chose of a kind (a cafe, a shop) that is looked at again
  -- (`choose_place`): closed since they set out, they choose another of the same kind from where they are.
  near_event = "nearing",
  -- THE PLANNING BUDGET (ADR-0529; Glenn: "queue up agents wanting to plan and then only do a max set of plans per
  -- tick ... It's fine if an agent is a bit late"): milliseconds of planning a tick, after which everyone else wanting
  -- to plan (a day setting out, a try again) waits their turn -- near people first, then far in the order they asked.
  -- Each turn is counted at plan_estimate_ms (the island's measured average for a set-out with its plan), not timed on
  -- the wall clock, so a run plans the same on any machine. Re-measured when ways came to be chosen by estimate
  -- (ADR-0689; island_8_nature, 2026-12-12): a plan 0.20 ms (0.115 the world's look-ups -- where the car stands, a kerb
  -- space near the door -- and 0.083 the pricing), the place's choice weighed in Lua 0.02: 2.4 / 0.22 = about 11 turns
  -- a tick (8 before, at 0.3). 0 or left out: no budget.
  plan_budget_ms = 2.4,
  plan_estimate_ms = 0.22,
  -- A DAY ALREADY UNDER WAY WHEN THE LEVEL STARTS (ADR-0693, after ADR-0678; Glenn, 2026-12-10: "all of the npcs in
  -- saltwood seem to start together on one block"): each role day is played forward from this hour to the start hour,
  -- and begins where it left them -- at work, back home, at lunch, on the park bench; on a trip, at its end (the rest of
  -- the trip added to their stay); only those it sent out in the start's last minute set out live. 4:00: before
  -- anyone's day has begun (the earliest departures are 6:30). -1 or left out: everyone starts at home.
  replay_from_hour = 4,
  -- AFTER A CRASH (Glenn, 2026-12-14: "The car should reset and the agent should either restart at home or the
  -- hospital"): as the wreck is cleared, the car stands again near its household's home, and its driver begins again
  -- indoors -- at the nearest place tagged `begin_again_at` (places.lua tags) with chance `share` (a seeded roll), else,
  -- or with no such place in town, at home. `state`: the state a driver in a crash is in (below). share 0.5 [~] a
  -- judgement.
  after_crash = { state = "crashed", begin_again_at = "hospital", share = 0.5 },

  intents = {
    { name = "be_at", arrive = "indoors" },
    -- at a place with no building to go into (a marker beside a street, ADR-0441): there, they stand outside
    { name = "be_outside_at", arrive = "standing" },
    { name = "use_spot", arrive = "using_spot" },        -- a seat, a lawn, a track their day picked (ADR-0512)
    { name = "join_group", arrive = "group_activity" },  -- a group their day picked: a kickabout, a lawn group
  },

  events = {
    -- the layers above and below
    -- acted on where a row says; else delivered again to the trip's next state, and at the latest on arriving
    { name = "new_intent", otherwise = "ignore" },
    { name = "resume_intent", otherwise = "refuse" },   -- raised by `released`: the intent takes over again
    { name = "done", otherwise = "refuse" },            -- a state the clock ends has run its time
    -- ADR-0443: a person with no way there has waited their `seconds` (`try_again`); something a person plans with
    -- has changed (`things_changed`: only a person with no way there acts on it; a trip under way carries on)
    { name = "try_again", otherwise = "refuse" },
    { name = "things_changed", otherwise = "ignore" },
    { name = "running_late", otherwise = "ignore" },    -- a check-in found them well behind their plan
    { name = "nearing", otherwise = "ignore" },         -- within the state's `near` metres of the leg's end
    -- what the skills report
    { name = "arrived", otherwise = "refuse" },         -- walking: at the leg's end
    { name = "parked", otherwise = "refuse" },          -- driving: stopped at the destination, beside the space
    { name = "boarded", otherwise = "refuse" },         -- the bus they waited for stands at their stop: they are on it
    { name = "alighted", otherwise = "refuse" },        -- the bus stands at the leg's last stop: they are off it
    { name = "no_route", otherwise = "replan_without" },
    { name = "cannot_park", otherwise = "replan_without" },
    -- raised by `parking`: the space is taken and the world named another near the door (ADR-0441)
    { name = "space_taken", otherwise = "refuse" },
    { name = "missed_turn", otherwise = "ignore" },     -- the driving routes again by itself
    { name = "crashed", otherwise = "refuse" },
    { name = "ended_early", otherwise = "replan" },     -- something else ended the drive
    -- interruptions
    { name = "vehicle_gone", otherwise = "replan" },    -- the planner is told the car is not free, so prices without it
    { name = "missed_ride", otherwise = "replan_without" },
    { name = "blocked", otherwise = "replan_without" },
    { name = "knocked_down", otherwise = "ignore" },
    { name = "got_up", otherwise = "refuse" },
    { name = "stuck", otherwise = "ignore" },
    { name = "freed", otherwise = "refuse" },
    { name = "possessed", otherwise = "possessed" },    -- anyone can be taken over, whatever they are doing
    { name = "released", otherwise = "refuse" },
  },

  states = {
    -- TRAVELLING
    -- LATE ON FOOT (a check-in): they think again from where they stand -- another way may be quicker from here (a bus
    -- now near, the car), and the walk is routed again from here. Half again the plan's time and a minute: an
    -- ESTIMATE (the plan's time is itself an estimate within a median 8%, ADR-0689)
    -- NEARING ON FOOT: 100 m from the leg's end (an ESTIMATE: in sight of the door, its sign readable), the place is
    -- looked at again when it is the trip's last leg
    { name = "walking", label = "walking", group = "travelling", skill = "walk", ends = "skill", clock = "arrived",
      where = "along_leg", late = { factor = 1.5, slack_seconds = 60, again_seconds = 120 }, near = { metres = 100 },
      on = { arrived = "next_leg", new_intent = "replan", knocked_down = "knocked_down", stuck = "stuck",
             running_late = "replan", nearing = "choose_place" } },
    { name = "on_small_wheels", label = "riding small wheels", group = "travelling", skill = "walk", ends = "skill",
      clock = "arrived", where = "along_leg", late = { factor = 1.5, slack_seconds = 60, again_seconds = 120 },
      near = { metres = 100 },
      on = { arrived = "next_leg", new_intent = "replan", knocked_down = "knocked_down", stuck = "stuck",
             running_late = "replan", nearing = "choose_place" } },
    -- at the car: take it if it is still there, then the way's start minutes. (A new intent waits for the drive to
    -- begin: it is delivered again there.)
    { name = "pulling_out", label = "getting into the car", group = "travelling", skill = "drive", ends = "clock",
      clock = "done", where = "leg_start",
      on = { done = "driving" } },
    -- `parked` is the driving's word for "stopped at the destination": a trip to a kerb space pulls into it on its last
    -- metres (one begun too near its end for the curve stops in the lane beside it). A new intent at
    -- the wheel redirects the drive. `blocked` (raised here when the car has waited its way's set_off_wait_minutes
    -- for a clear lane to leave its space into) is answered by the failed-leg rule: plan again without the car
    -- LATE AT THE WHEEL (a check-in; the ci_town car that drove 15 min on a 5.4 min plan): the trip is planned again
    -- from where the car is, the car kept, and the driving routes again to wherever it now ends. Half again the plan's
    -- time and two minutes: an ESTIMATE
    { name = "driving", label = "driving", group = "travelling", skill = "drive", ends = "skill", clock = "parked",
      where = "along_leg", late = { factor = 1.5, slack_seconds = 120, again_seconds = 180 },
      -- NEARING THE END: the space is chosen 150 m out (an ESTIMATE: about a block, near enough that what is free now
      -- is what will be free on arrival, far enough to turn for another)
      near = { metres = 150 },
      on = { parked = "parking", crashed = "crashed", new_intent = "redirect", running_late = "redirect",
             nearing = "choose_space" } },
    -- beside the space: take it if it is still free, then the way's end minutes. Taken, and another space near the
    -- door is free: drive on to that one (the leg now ends there). Taken, and none: `cannot_park`, the failed-leg rule.
    -- (A new intent waits until they are out of the car: it is delivered again to the walk that follows.)
    { name = "parking", label = "parking and getting out", group = "travelling", skill = "drive", ends = "clock",
      clock = "done", where = "leg_end",
      on = { done = "next_leg", space_taken = "driving" } },

    -- USING TRANSIT (ADR-0484): a bus leg begins waiting at the stop the walk before it ended at (travel.lua `bus`:
    -- its start minutes are the mean wait), boards when a bus of the line stands there, and rides to the leg's last
    -- stop. A new intent while waiting plans again from the stop; one while riding waits until they are off (it is
    -- delivered again to the walk that follows). Getting on and off are the skill's, inside these two states, so
    -- `boarding` and `alighting` stay NOT BUILT.
    -- THE BUS IS LATE (a check-in): twice the mean wait and two minutes, and they go another way from the stop (the
    -- failed-leg rule: plan again without the bus). An ESTIMATE
    { name = "waiting", label = "waiting at a stop or a station", group = "transit", skill = "ride", ends = "skill", clock = "boarded",
      where = "leg_start", late = { factor = 2.0, slack_seconds = 120, again_seconds = 300 },
      on = { boarded = "riding", new_intent = "replan", running_late = "replan_without" } },
    { name = "riding", label = "riding a bus or a train", group = "transit", skill = "ride", ends = "skill", clock = "alighted",
      where = "along_leg",
      on = { alighted = "next_leg" } },
    { name = "boarding", label = "boarding", group = "transit" },     -- NOT BUILT (inside `waiting`)
    { name = "alighting", label = "getting off", group = "transit" },   -- NOT BUILT (inside `riding`)
    { name = "hailing", label = "hailing a cab", group = "transit" },   -- NOT BUILT

    -- AT A PLACE
    { name = "indoors", label = "indoors", group = "at_place", seen = false, on = { new_intent = "replan" } },
    { name = "standing", label = "standing outside", group = "at_place", on = { new_intent = "replan" } },
    -- WANTS TO BE SOMEWHERE AND HAS NO WAY THERE (ADR-0443; before, they stood for ever). They stand where they are
    -- and try again every `seconds` (an ESTIMATE: a minute, long enough for a car to come back or a lane to clear),
    -- and at once when something they plan with changes. Trying again allows every way that had been ruled out: what
    -- failed a minute ago may work now. Why there was no way is kept and shown (`brain?`: "no way there (...)")
    { name = "no_way", label = "no way there, waiting to try again", group = "at_place", ends = "clock",
      clock = "try_again", seconds = 60,
      on = { try_again = "replan_afresh", things_changed = "replan_afresh", new_intent = "replan" } },
    -- ON A SPOT OR IN A GROUP (ADR-0512): seen; the body walks onto the seat, the track or the group's area and is held
    -- there (CitySim::stepSpots); the day says how long, a group's end ends it
    { name = "using_spot", label = "using a spot", group = "at_place", on = { new_intent = "replan" } },
    { name = "group_activity", label = "in a group activity", group = "at_place", on = { new_intent = "replan" } },
    { name = "working_post", label = "working a post", group = "at_place" },     -- NOT BUILT

    -- RESTING (NOT BUILT)
    { name = "asleep", label = "asleep", group = "resting" },

    -- BODY TROUBLE: each holds what the person was doing
    { name = "knocked_down", label = "knocked down", group = "body", holds = true,
      on = { got_up = "resume", possessed = "possessed" } },
    { name = "stuck", label = "stuck", group = "body", holds = true, on = { freed = "resume", possessed = "possessed" } },
    -- after a crash: the person stands by the wreck until it is cleared, then begins again at a hospital or at home
    -- (after_crash; CityBrain, before `got_up` reaches them). `got_up` only for someone the city could not
    -- place: they go on from where they stand, without the car.
    { name = "crashed", label = "in a crash", group = "body", holds = true,
      on = { got_up = "replan_without", possessed = "possessed" } },

    -- HELD: the player or a director decides. The intent is kept and nothing moves the person on until released.
    { name = "possessed", label = "held by the player", group = "held", holds = true, on = { released = "released" } },
    -- let go: the intent takes over again at once, planning from where the person now stands. (It holds too, so what
    -- was interrupted is still known for the moment it lasts: that is how a far person's place is worked out.)
    { name = "released", label = "let go", group = "held", holds = true, on = { resume_intent = "replan" } },
  },
}
