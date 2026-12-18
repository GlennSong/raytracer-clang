-- THE TRAFFIC LAB'S RULE SET: the first rules of the road the new driving model drives by (driving-model-design.md 6;
-- issues #255 and #258). Read once when a level names it (citysim.drivingRules = "rules/lab.lua"), checked, and turned
-- into flat tables; no Lua runs while cars drive.
--
-- The smallest set that makes cars drive sensibly: keep to the road's limit (and the car's own top speed, which the
-- model applies by itself), slow for bends, slow before a lower limit, stop where the lane ends, stop at the
-- destination, and GIVE WAY at junctions (issue #262): a driver that must give way stops at the junction's line until
-- the gap is big enough. Who gives way to whom is the right-of-way table below (D1); the gaps are the numbers below.
-- Every junction has a control the city planner chose by the shared PLACEMENT POLICY (rules/control_policy.lua, #240):
-- traffic lights, an all-way stop, stop or give-way signs on the minor road, or none. The lights run a programme timed
-- from the numbers below (issue #261): stop at a red, stop at a yellow if you comfortably can, turn on red after a full
-- stop where `turn_on_red` allows; a far turn on a plain green may wait inside the junction for a gap. Nobody enters a
-- junction it cannot leave (issue #264): room beyond is asked for and granted one car at a time, and a car refused it
-- waits at the line (the "no room beyond" rule). A car whose route needs another lane moves over into a safe gap (the
-- "change lanes for my route" rule, sitting 5).
--
-- Every number says where it came from. "[~]" marks a guess to tune against the lab's measurements, not a figure
-- from a source. The California Vehicle Code (CVC) is read with near turn / far turn and kerb side in place of its
-- left and right, so each rule holds on either side of the road.

rule_set = {
  name = "lab",
  -- Traffic keeps to the left, as the engine's roads are built (the one place the word is allowed).
  drives_on = "left",
  -- WHICH SIGN GOES FIRST where two approaches carry different ones: an approach with no sign shares the first rank
  -- ("priority", the through road), then the give-way sign, then the stop sign (CVC 21802 (a), 21803 (a): the driver at
  -- a stop or a yield sign gives way to traffic on the other road).
  ranks = { "priority", "give_way", "stop" },
  -- WHAT STANDS ON THE ROAD and what it means. The names are the control plan's regulation kinds, the same words as the
  -- sign kit's `means.regulation` (assets/scripts/signs_us.lua), so the planting (#241) finds the sign for each. WHICH
  -- SIGN STANDS for a device, and WHAT IS PAINTED ON THE ROAD for it, are not said here: they are the `sign` and
  -- `marking` rows of assets/data/road_attachments.json (each names the device it `means`), the one table the sign
  -- planting and the road paint read. A `sign` code or a `paint` list here is refused.
  devices = {
    stop = { means = { stop_line = true, rank = "stop" } },
    give_way = { means = { rank = "give_way" } },
  },

  -- WHO GIVES WAY TO WHOM at each kind of junction control (issue #260): the questions asked, in order, until one tells
  -- two turns apart. The model works out a table from these when the level loads; the "give way" rule below acts on it.
  -- The control names are the control plan's (the shared placement policy chooses them), the same words as the sign
  -- kit's `means.control` (stop, all_way_stop, give_way); `signal` and `unmarked` have no sign of their own.
  control = {
    -- TRAFFIC LIGHTS: a green goes before a red; on a green, a far turn gives way to the oncoming traffic it crosses.
    -- Source: CVC 21451 (a) (on a green, go, giving way to traffic lawfully in the junction), 21801 (a) (a left turn --
    -- the far turn here -- yields to oncoming traffic) and 21453 (a) (stop at a red). TURN ON RED: after a full stop at
    -- the red, the near turn may be made, giving way to everyone (CVC 21453 (b), the right turn on red where traffic
    -- keeps right; section unverified). WHILE DARK (a host that runs no light clock): lights stuck on one phase would hold
    -- half their approaches at a red for ever, so a junction with lights is treated as an all-way stop, as the law treats
    -- a signal that is out (CVC 21800 (d)(1): at inoperative signals, stop, then go on when it is safe) or flashing red
    -- (CVC 21457 (a)).
    -- PROTECTED FAR TURNS (issue #284): a far turn goes on the plain green, giving way, except where a warrant below holds
    -- for it; there it is PROTECTED: it goes only on its own green arrow, in a phase where nothing it would give way to is
    -- green (traffic engineers' "protected-only" phasing). Traffic engineers choose this per approach from traffic counts,
    -- the oncoming lanes and speed, sight lines and crashes (FHWA Traffic Signal Timing Manual 2008, section 4.3.6); the
    -- lab has the road alone, so only the road's facts are asked: the oncoming lanes the turn crosses, their limit, and
    -- how many approaches the junction has. (`arrow = { "far_turn" }` would instead give every far turn a leading arrow
    -- and let it go on the plain green after it.) Left out on purpose: the published "three or more oncoming lanes"
    -- (Arizona DOT; Eugene, Oregon; Wisconsin DOT asks it only above 45 mph; Broward County only above four lanes). The
    -- sources disagree, and in the lab it would protect almost every far turn on an arterial (their oncoming
    -- arterials carry three lanes), adding a phase to nearly every light, where the measured fault was at one junction.
    signal = { settle = { "light", "movement" }, gives_way_on_green = { "far_turn" },
               protected_when = {
                 -- Fast oncoming traffic: a gap judged against it is a long one, and a misjudged one a hard crash.
                 { name = "oncoming traffic faster than 45 mph", opposing_limit_above = { 45, unit = "mph" },
                   source = "Arizona DOT Traffic Guidelines and Processes 612 (2015), Eugene OR and Wisconsin DOT guidance: protected-only left turns where the opposing speed is above 45 mph (read in search summaries; the documents themselves unread)" },
                 -- Many approaches: each approach's green is short (each of five or six phases takes its turn), so a far
                 -- turn that must find a gap in the oncoming stream finds none for several cycles. The manual lists the
                 -- cycle and the green among the factors (section 4.3.6) and says multi-leg geometry may need its own
                 -- phasing (4.3.4, split phasing); the number five is a [~] judgement for the lab, the junction count
                 -- standing in for the green the turn would get.
                 -- PROTECTED ONLY on a boulevard's approaches (ADR-0452): the widest roads the planner builds, where an
                 -- oncoming stream is several lanes of the city's fastest traffic.
                 { name = "arriving by a boulevard", road_class = { "boulevard" },
                   source = "[~] Glenn's default (2026-11-17): protected-only on the big roads, after FHWA Traffic Signal Timing Manual 2008 section 4.3.6 (opposing lanes and speed among the factors)" },
                 { name = "five or more approaches", approaches = 5,
                   source = "[~] after FHWA Traffic Signal Timing Manual 2008 (FHWA-HOP-08-024), sections 4.3.4 and 4.3.6; measured in the lab: a far turn at six-approach junction 21 gave way through two and three 7 s greens and stood 176-200 s (issue #284)" },
               },
               -- PROTECTED THEN PERMISSIVE (ADR-0452, Glenn 2026-11-17: "what about protected turns"): a far turn crossing
               -- oncoming traffic gets a leading green arrow, going alone, then may go on the plain green giving way.
               -- WHERE (`arrow_when`): where it crosses at least one oncoming lane -- every far turn that has anything to
               -- give way to. Traffic engineers choose this per approach from counts, speeds and sight lines (FHWA
               -- Traffic Signal Timing Manual 2008, section 4.3.6, as above); the lab has no counts, so the road's facts
               -- alone, and a narrower warrant here is a data change.
               arrow = { "far_turn" },
               arrow_when = {
                 { name = "an oncoming lane to cross", opposing_lanes = 1,
                   source = "[~] Glenn's default (2026-11-17): protected then permissive wherever a far turn gives way, after FHWA Traffic Signal Timing Manual 2008 (FHWA-HOP-08-024) section 4.3.6, which lists the factors without a single rule" },
               },
               turn_on_red = { movement = "near_turn", after = "full_stop" }, when_dark = "all_way_stop",
               -- LIGHTS THAT ANSWER THE TRAFFIC (ADR-0729; Glenn, 2026-12-18: "start the signal system"): each junction's
               -- controller serves the phases its cars and walkers call -- a phase nobody waits for is passed over, a
               -- green with cars still coming is held (green_passage), to green_most -- instead of the clock's equal
               -- shares, which gave each of five phases 7 s a minute however long its queue (a 70-car queue in ci_town).
               -- "fixed" keeps the clock's programme and its green wave.
               timing = "actuated" },
    -- AN ALL-WAY STOP: everyone stops at the line; then whoever got there first goes; of two arriving together, the one
    -- coming from the other's kerb side; then by movement. Source: CVC 22450 (a) (stop at the limit line of a stop
    -- sign), 21800 (a), (c) (the first to arrive; at an all-way stop, of two arriving together, yield to the vehicle on
    -- the right, the kerb side where traffic keeps right), 21801 (a) (the far turn yields to oncoming traffic).
    all_way_stop = { settle = { "arrived_first", "kerb_side", "movement" }, everyone_stops = true },
    -- STOP SIGNS ON THE MINOR ROAD (a two-way stop): the major road goes first; among turns of one rank, by movement,
    -- then who arrived first. Source: CVC 21802 (a) (stop, then give way to traffic on the other road close enough to be
    -- a hazard), 21801 (a).
    stop = { settle = { "sign_rank", "movement", "arrived_first" } },
    -- GIVE-WAY SIGNS ON THE MINOR ROAD: as the stop, without the full stop. Source: CVC 21803 (a) (at a yield sign, give
    -- way to traffic on the other road close enough to be a hazard), 21801 (a).
    give_way = { settle = { "sign_rank", "movement", "arrived_first" } },
    -- NO CONTROL: who got there first; at the same moment, the one from the other's kerb side; then by movement.
    -- Source: CVC 21800 (a), (b) and 21801 (a), as above.
    unmarked = { settle = { "arrived_first", "kerb_side", "movement" } },
  },
  -- The kinds of turn, the one that goes first first. Straight on goes before the far turn (CVC 21801 (a)); the near
  -- turn between them and the U-turn last are [~] judgements: the near turn crosses no oncoming stream, the U-turn
  -- crosses every one.
  movement_rank = { "straight", "near_turn", "far_turn", "u_turn" },
  -- BETWEEN JUNCTIONS (issue #284): where two paths touch outside any one junction -- a lane passing close by another
  -- junction's connector, or two junctions' connectors crowded together -- there is no control to ask. They go by the
  -- sign each path comes from (a lane carries none: it is the road), then the kind of turn (a lane runs straight on), then
  -- who got there first. As at a stop or give-way sign on the minor road: CVC 21802 (a), 21803 (a) (give way to traffic
  -- on the other road) and 21801 (a) (the far turn gives way). [~] a judgement: the law has no rule for two paths that
  -- touch between junctions; this treats the one coming from the busier road as the road.
  -- A MERGE BETWEEN JUNCTIONS: NOT ASKED YET. The question exists (`stated_merge`, listed first, as in the commented
  -- line below): where the roads state that one lane runs into the lane beside it -- a ramp's lane joining the road, a
  -- lane that ends -- the car on the lane that joined gives way to the car already in the lane it is joining. Only the
  -- roads' own statement counts (which lane merges into which); nothing is judged from the shape, and a meeting with no
  -- stated merge goes on to the questions after it. It is switched off here because, with it on, a joining body and a
  -- through body can both be on the 43 m stretch where their lanes join with nobody owning the pair, and they drive
  -- through each other (the lab's car 170 and bus 239; the recorded scenes merge_known_fault_a and _b in
  -- tests/test_driving_give_way.cpp). It is switched on when joining is reworked (a joining car slows and zips in).
  -- Until then two lanes that merge fall to the questions below, and so to the lower path id. Source: CVC 21658 (a)
  -- (a vehicle is not moved out of its lane until that can be done with reasonable safety) and the UK Highway Code
  -- rules 133 (changing lane: do not force another driver to change course or speed) and 259 (joining a motorway from a
  -- slip road: give priority to traffic already on it); CVC 21804 (a) (a vehicle entering a highway yields to the
  -- traffic on it) is the same idea, though its text is about entering from property or an alley. Section and rule
  -- numbers from memory, unverified against the texts. [~] a judgement: both codes speak of the driver changing lane or
  -- joining; this reads the lane that ends as the one changing, and where traffic is heavy the Highway Code also asks
  -- for merging in turn (rule 134), which this does not do.
  -- between_junctions = { settle = { "stated_merge", "sign_rank", "movement", "arrived_first" } },
  between_junctions = { settle = { "sign_rank", "movement", "arrived_first" } },

  numbers = {
    -- The gap kept to the car ahead when both stand still: the Intelligent Driver Model's s0.
    standstill_gap = { 2.0, unit = "m",
      source = "Treiber, Hennecke & Helbing 2000, Congested traffic states in empirical observations and microscopic simulations, table 1 (s0 = 2 m)" },
    -- How far ahead in time a driver reckons the gap to a car PULLING AWAY from it: easing reads the gap as it will be
    -- that much later, the car ahead keeping its lead in speed. Without it a car at rest behind one moving off sees
    -- only the standstill gap, so it starts late and slowly, car after car, and a queue at a green empties at 2.6 s a
    -- car where drivers manage about 1.9 s (issue #284, ADR-0414). Closing in is not anticipated: the following formula's
    -- own braking term reads the closing speed already. Never read by the hard limit, which keeps every car able to stop.
    anticipation = { 2.0, unit = "s",
      source = "Treiber, Kesting & Helbing 2006, Delays, inaccuracies and anticipation in microscopic traffic models (Physica A 360), section 2.3, temporal anticipation s' = s - T' dv by the constant-velocity heuristic, reaction times T' 0-2 s (table 1); here the opening side only; 2 s, the top of that range, a [~] judgement tuned with gap_kept against the saturation headway (driving test queue_35: 1.96 s a car)" },
    -- How hard a driver lets the car be pushed sideways round a bend before slowing for it (speed squared over the
    -- bend's radius). About a fifth of g: a 10 m corner at 10 mph, a 100 m curve at 30 mph.
    comfortable_side_accel = { 2.0, unit = "m/s2",
      source = "[~] a guess to tune: about 0.2 g, a comfortable sideways pull for an ordinary driver" },

    -- GIVING WAY AT JUNCTIONS (issue #262). A GAP is the time between one car's tail leaving the stretch where two paths
    -- touch and the other's front reaching it (traffic engineers' "post-encroachment time").
    -- How far ahead in time a driver says when it will be at a junction: who announces. A far-off slow car says nothing,
    -- so it holds nobody up. It must be longer than the slowest crossing plus the comfortable gap below (a far turn from
    -- rest takes about 5.5 s to clear, and 2.5 s more is 8): at the brief's 8 s a driver decided to go and then saw a car
    -- come into view already inside its gap, and changed its mind.
    junction_look_ahead = { 10.0, unit = "s",
      source = "[~] the driving-model brief D3's 'about 8 s' (to see the second and third car coming), raised to cover the slowest crossing and its gap" },
    -- The gap a driver waits for before it decides to go. A car from rest needs about 4 s to cross and clear a lane;
    -- with this gap after it, the oncoming car is about 6.5 s off when it starts, the critical headway the HCM gives for
    -- minor-street movements.
    gap_comfortable = { 2.5, unit = "s",
      source = "[~] derived from Highway Capacity Manual 6th ed., exhibit 20-11 (base critical headways 6.2-7.1 s for minor-street movements, less ~4 s to clear)" },
    -- Having decided to go, a driver stops again only when the gap falls below this.
    gap_hard = { 1.0, unit = "s",
      source = "[~] a post-encroachment time under about 1 s is the usual mark of a serious conflict (after Allen, Shin & Cooper 1978)" },
    -- Patience: the comfortable gap shrinks, the longer a driver has stood at the line, down to this (never below gap_hard).
    gap_floor = { 1.5, unit = "s", source = "[~] a guess to tune: between the hard gap and the comfortable one" },
    -- ... at this many seconds of gap per second waited (a usual driver reaches the floor after 20 s at the line).
    gap_shrink = { 0.05, unit = "ratio", source = "[~] a guess to tune" },
    -- A car at rest this near its line has reached it ("I came to rest at this line").
    at_line_within = { 1.0, unit = "m", source = "[~] a guess to tune: about a fifth of a car's length" },

    -- ROOM BEYOND A JUNCTION (issue #264). A car may enter a junction only when it has been granted room to come to rest
    -- beyond it, clear of the box: its own length and the standstill gap above. "Don't block the box" is the law's own:
    -- a driver may not enter an intersection without room on the other side for the vehicle (CVC 22526 (a); section
    -- number from memory, unverified).
    -- When the stretch beyond is shorter than the car (two junctions a few metres apart), the claim passes through the
    -- next junction too, and on, up to this many junctions in all; past that the road has a stretch no vehicle of that
    -- length can ever stop in, reported as a road-data problem.
    room_through_junctions = { 3, unit = "ratio",
      source = "the driving-model brief D5 (docs/driving-briefs/D5-room-beyond.md): up to three junctions" },
    -- The crosswalk on the far side lies inside the box: room begins this far past it, so nobody rests on it.
    room_clear_of_crosswalk = { 0.5, unit = "m", source = "[~] a guess to tune: a little clearance past the far crosswalk" },
    -- Waiting inside for a far turn needs room granted too, held while the car waits (1: yes; 0: no). Cautious: it can
    -- hold a space for most of a green. A setting to relax after measuring (the brief).
    room_to_wait_inside = { 1, unit = "ratio", source = "the driving-model brief D5: waiting inside needs a grant too" },
    -- Passing through a junction with lights without stopping (its body would not fit before the next line): its light
    -- for the turn must let the car in -- green, or yellow, which a car that cannot stop between the two goes on at --
    -- from when the car reckons to get there until this much later, so a car a little slower than it reckoned is not
    -- caught by the red with its tail in the box behind.
    room_arrival_slack = { 2.0, unit = "s", source = "[~] a guess to tune: a car held up a little on its way between the two" },
    -- Two lights so close that a car cannot stop between them, whose programmes let a car through both (as above, from
    -- rest at the first line on its green) less often than once in this many of the longer of their cycles: the two are
    -- not coordinated for that turn, so it is closed to the vehicles the stretch between is too short for, as a turn too
    -- tight for them is, and routes go round; where only some ways on from a turn are like that, those chains of turns
    -- are closed, not the turn (issue #284). A road-data problem the lab reports at load: such lights want one
    -- programme between them (the light clock's owed work, ADR-0406).
    room_cycles_through = { 1.5, unit = "ratio",
      source = "[~] a guess to tune: once a cycle is coordinated; twice as long apart is a wait of two cycles at the first line" },
    -- THE MEASUREMENTS' NO-PROGRESS ROW (issue #284; the lab's judge, not a driving rule): a car on a trip that advanced
    -- less than progress_least over the last progress_window, and is not moving off, makes no progress; it is excused
    -- while what holds it still applies (a car ahead, a red, a car it gives way to). A car creeping a few centimetres
    -- every few seconds is never "standing", so only this row sees it.
    progress_window = { 60, unit = "s", source = "[~] a guess to tune: about a light cycle" },
    progress_least = { 2.0, unit = "m", source = "[~] a guess to tune: less than half a car's length" },

    -- THE TRAFFIC LIGHTS' TIMING (issue #261), worked out for every junction with lights when the level loads.
    -- YELLOW (the warning that red is coming) = reaction time + approach speed / (2 x deceleration + 2 x gravity x grade):
    -- the ITE kinematic formula, long enough that a driver who sees the yellow just too late to stop at this deceleration
    -- reaches the line before red. The approach speed is the arriving lane's limit: 25 mph gives 2.8 s (held to the 3 s
    -- shortest), 35 mph 3.6 s. The same deceleration decides who stops at a yellow (the dilemma rule below).
    signal_reaction_time = { 1.0, unit = "s",
      source = "ITE, Guidelines for Determining Traffic Signal Change and Clearance Intervals (the kinematic formula's perception-reaction time, 1.0 s); checked against secondary summaries, the ITE text itself unread" },
    signal_deceleration = { 10, unit = "ft/s2",
      source = "ITE, Guidelines for Determining Traffic Signal Change and Clearance Intervals (the kinematic formula's deceleration, 10 ft/s2); checked against secondary summaries, the ITE text itself unread" },
    gravity = { 9.81, unit = "m/s2", source = "standard gravity (the yellow formula's grade term)" },
    yellow_shortest = { 3.0, unit = "s", source = "MUTCD 2009 section 4D.26: a yellow change interval should last at least 3 s and at most 6 s" },
    yellow_longest = { 6.0, unit = "s", source = "MUTCD 2009 section 4D.26 (as above)" },
    -- ALL-RED (every movement losing its green shows red while the last car to go clears) = (distance to clear + a design
    -- vehicle's length) / approach speed: the ITE clearance formula. The distance is how far along the turn it has
    -- crossed every path it crosses (the far side of the farthest conflicting lane); the speed the arriving lane's limit.
    all_red_vehicle_length = { 20, unit = "ft",
      source = "ITE, Guidelines for Determining Traffic Signal Change and Clearance Intervals (the clearance formula's vehicle length, 20 ft); checked against secondary summaries, the ITE text itself unread" },
    all_red_shortest = { 1.0, unit = "s", source = "[~] a guess to tune: a short all-red where little is left to clear" },
    all_red_longest = { 6.0, unit = "s", source = "MUTCD 2009 section 4D.26: a red clearance interval should not exceed 6 s" },
    -- GREEN: the cycle below, less the yellows and all-reds, shared equally between a junction's phases (the lab has no
    -- traffic counts to share it by), held between these.
    green_shortest = { 7.0, unit = "s", source = "[~] a guess to tune: a short minimum green that still lets a few queued cars away" },
    green_longest = { 30.0, unit = "s", source = "[~] a guess to tune" },
    -- LIGHTS THAT ANSWER THE TRAFFIC (ADR-0729; a control's `timing = "actuated"`): a car within the detection distance of
    -- its line calls its phase; one still coming on a green holds it the passage time more, to the longest. Fully
    -- actuated control (FHWA Traffic Signal Timing Manual 2008, chapter 5: passage time ~2-4 s with stop-line and
    -- advance detection; maximum green ~30-60 s on arterials). [~ the values are the manual's ranges' middles]
    green_passage = { 3.0, unit = "s", source = "FHWA Traffic Signal Timing Manual 2008 section 5.3: passage time ~2-4 s (cited from memory)" },
    green_most = { 40.0, unit = "s", source = "FHWA Traffic Signal Timing Manual 2008 section 5.3: maximum green ~30-60 s on arterials (cited from memory)" },
    signal_detect_distance = { 40, unit = "m", source = "[~] a guess to tune: about where an advance loop sits on a 30 mph street (some 3 s out)" },
    signal_cycle = { 40.0, unit = "s",
      source = "[~] (once in the deleted signals.lua, ADR-0456): keep a two-phase cycle short, so one red's queue fits a small city block" },
    -- THE GREEN WAVE: each junction's cycle starts as much later as a car at this speed takes to drive to it from the
    -- plan's origin in this direction (east, north: a direction on the plan), so lights along it turn green in turn.
    signal_wave_speed = { 30, unit = "mph", source = "[~] a guess to tune: a little under the arterials' limit" },
    signal_wave_east = { 1.0, unit = "ratio", source = "[~] a guess to tune: the wave runs east" },
    signal_wave_north = { 0.0, unit = "ratio", source = "[~] a guess to tune" },
    -- WALK SIGNALS (ADR-0452). The WALK interval: MUTCD 2009 section 4E.06 (paragraph 11): the walk interval should be at
    -- least 7 seconds long, so that pedestrians have time to leave the kerb before the clearance begins (it may be 4 s
    -- where few people walk; the lab takes the usual 7). The CLEARANCE (flashing don't walk) is the distance from the kerb
    -- to the far side of the travelled way, walked at 3.5 ft/s (section 4E.06, paragraph 7); it ends as the parallel green
    -- ends, so the yellow and all-red after it are the buffer before conflicting traffic moves (paragraph 15: a buffer of
    -- at least 3 s).
    walk_interval = { 7.0, unit = "s",
      source = "MUTCD 2009 (FHWA) section 4E.06, paragraph 11: a walk interval of at least 7 s (read from memory and secondary summaries; the text itself unread)" },
    walk_clearance_speed = { 3.5, unit = "ft/s",
      source = "MUTCD 2009 (FHWA) section 4E.06, paragraph 7: the pedestrian clearance time is the distance kerb to far side of the travelled way at 3.5 ft/s (read from memory and secondary summaries; the text itself unread)" },

    -- WHAT IS IN A DRIVER'S WAY (ADR-0451; design section 6): anything ahead along the way it means to go -- a person,
    -- the player, a crate, a car nobody here drives. A driver stops this far short of it, measured to its near side.
    thing_stand_off = { 3.0, unit = "m",
      source = "[~] a judgement: a little more than the standstill gap kept to a car, room to see round and to pull out" },
    -- Going round it: the gap left between the car's side and the thing, and the thing and the lane's edge.
    pass_clearance = { 0.5, unit = "m",
      source = "[~] a judgement: half a metre past a person or a box at a crawl; UK Highway Code rule 163 asks for at least 1.5 m past a cyclist at speed (from memory, unverified), which a crawl round a standing thing does not need" },
    -- The horn: sounded at a thing standing this near in front of a stopped car.
    horn_within = { 10.0, unit = "m", source = "[~] a judgement: about two car lengths, close enough to be meant" },
    -- PEOPLE ON CROSSWALKS (ADR-0452): a driver giving way to people on a crosswalk stops this far short of where its way
    -- reaches the crosswalk ...
    crosswalk_stand_off = { 1.0, unit = "m",
      source = "[~] a judgement: stopped close behind the band, as drivers do at a zebra; nothing published sets it" },
    -- ... and stops for someone only WAITING at the kerb only if it can, braking no harder than this (someone already on
    -- the crossing is stopped for however hard that takes). The same comfortable braking the yellow is timed with.
    crosswalk_deceleration = { 10.0, unit = "ft/s2",
      source = "ITE kinematic change interval's deceleration (10 ft/s2), as signal_deceleration above: a comfortable stop; [~] its use here a judgement" },
    -- LANE CHANGES (sitting 5; src/apps/driving/lane_change.h). A change is safe when, after it, the car behind in the new
    -- lane need brake no harder than this to keep behind me by its own following, and nor need I behind the car ahead:
    -- MOBIL's safety criterion.
    lane_change_safe_brake = { 4.0, unit = "m/s2",
      source = "Kesting, Treiber & Helbing 2007, General lane-changing model MOBIL for car-following models (TRR 1999), eq. 2 (the new follower's acceleration >= -b_safe) and table 1 (b_safe = 4 m/s2, well below the 9 m/s2 a car can brake on a dry road)" },
    -- The move across, from one lane's line to the next.
    lane_change_seconds = { 4.0, unit = "s",
      source = "[~] driving-model-design.md section 10's 3-4 s; field studies of lane-change duration report means of 4-5 s (from memory, unverified): to tune against what the lab shows" },
    -- PASSING (ADR-0715; Glenn, 2026-12-15: "I'd like to have the agents be able to drive more robustly"): a driver whose
    -- route is content with its lane moves into the lane beside when it would go quicker there -- MOBIL's incentive.
    -- The gain must beat this threshold, counting the car it would cut in front of by this politeness, and leaning
    -- toward the kerb lane by this bias (keep to the kerb lane unless passing: UK Highway Code rule 264, Japan's Road
    -- Traffic Act article 20; drives on the left here, so the kerb lane is the left one).
    lane_pass_politeness = { 0.2, unit = "ratio",
      source = "Kesting, Treiber & Helbing 2007 (TRR 1999), section on the politeness factor: p between 0 (selfish) and 1; 0.2 to 0.5 typical; [~] 0.2, from memory" },
    lane_pass_threshold = { 0.2, unit = "m/s2",
      source = "Kesting, Treiber & Helbing 2007, table 1: a_th = 0.1 m/s2 (from memory); [~] 0.2 here, a little calmer, to tune against the lab" },
    keep_kerb_bias = { 0.3, unit = "m/s2",
      source = "Kesting, Treiber & Helbing 2007, eq. 5 (asymmetric 'keep right' rule): a_bias = 0.3 m/s2 (from memory); toward the kerb lane here" },
    -- Within this of my last chance with no gap, I come level with one by dropping back behind the car closing it
    -- (design section 6: a joining car slows or speeds up along a ramp instead of stopping at its end).
    -- A LANE BY CHOICE (ADR-0720): a car that passed into a lane its route must leave further on (a lane that ends, or
    -- turns off) stays in it until this far before its last chance, then moves back -- as drivers fill an open lane and
    -- merge where it ends. A pass into such a lane needs more room than this before that last chance.
    come_back_within = { 200, unit = "m",
      source = "[~] a judgement: UK lane-drop signs give ~800 yd, 400 yd and 200 yd notice, and drivers merge in the last few hundred metres (from memory); to tune against ci_town's northern narrowing" },
    drop_back_within = { 150, unit = "m",
      source = "[~] a judgement: about a ramp's acceleration lane (UK motorway slip roads run ~200 m, from memory); to tune against the lab" },
    -- CONTACT AND CRASHES (sitting 7; src/apps/driving/contact.h, driving.h CrashCounts). A contact between two cars'
    -- bodies is a crash with this chance (a seeded roll); otherwise they go on. A crash leaves the cars as wrecks where
    -- they stand, for this long, then they are cleared.
    crash_chance = { 0.02, unit = "ratio",
      source = "Glenn, 2026-11-16 (two-drivers-meeting-design.md section 12, sitting 7): a 1-in-50 roll" },
    wreck_seconds = { 30, unit = "s",
      source = "Glenn, 2026-12-14: \"It should not be 10 min. Maybe 30s? A lot of this has to move faster.\" (was 600 s, his "
               .. "10 game minutes of 2026-11-16; a blocking wreck was cleared at 90 s, ADR-0704, gone with this)" },
    -- STRUCK BY THE PLAYER (ADR-0716): the player's car hitting a driven car closing this fast or faster leaves it a
    -- wreck where it stands (as a crash above, cleared after wreck_seconds); slower, a bump, and it drives on.
    struck_at = { 4.5, unit = "m/s",
      source = "[~] a judgement, about 10 mph: bumpers are made to take 2.5 mph unharmed (US 49 CFR 581, from memory); to tune by driving into cars" },
  },

  -- THE LIMIT ON A ROAD WITH NONE POSTED, by the road's class (the lane graph's road classes). The control plan posts
  -- limits on most roads (the shared policy's speed_limits, rules/control_policy.lua); these hold where it posts none (the lab's ramps).
  default_limits = {
    ["local"]  = { 25, unit = "mph", source = "California Vehicle Code 22352(a)(2)(B): 25 mph in a business or residence district" },
    collector  = { 30, unit = "mph", source = "[~] a guess to tune: a typical posted limit on an urban collector street" },
    arterial   = { 35, unit = "mph", source = "[~] a guess to tune: a typical posted limit on an urban arterial" },
    boulevard  = { 35, unit = "mph", source = "[~] a guess to tune: as the arterials it is built like" },
    freeway    = { 65, unit = "mph", source = "California Vehicle Code 22349(a): 65 mph on a highway" },
    ramp       = { 35, unit = "mph", source = "[~] a guess to tune: a typical advisory speed on a freeway ramp; the bends slow cars further" },
    rural      = { 55, unit = "mph", source = "California Vehicle Code 22349(b): 55 mph on a two-lane undivided highway" },
    -- (a mountain road between towns, island_8_nature's pass and coast roads: ADR-0533)
    mountain   = { 55, unit = "mph", source = "California Vehicle Code 22349(b): 55 mph on a two-lane undivided highway; the bends slow cars further" },
  },

  -- EACH DRIVER'S OWN HABITS: a person's value is worked out from who they are (a hash of their id), the same every
  -- time, bunched round the usual value.
  personality = {
    -- How far above or below the limit this person drives.
    speed_habit = { usual = 1.0, low = 0.92, high = 1.08, unit = "ratio",
      source = "[~] a guess to tune: drivers spread a few miles an hour either side of the limit" },
    -- The seconds of travel this person keeps behind the car ahead: the Intelligent Driver Model's T. City drivers: the
    -- freeway calibration's 1.5-1.6 s left queues at lights emptying at 2.6 s a car (issue #284, ADR-0414).
    gap_kept = { usual = 1.1, low = 0.8, high = 1.5, unit = "s",
      source = "Kesting & Treiber 2008, Calibrating car-following models using trajectory data: methodological study (TRR 2088), table 1: the IDM fitted to city traffic with lights in Stuttgart, T = 1.03-1.51 s; Treiber, Kesting & Helbing 2006 simulate with T = 1.1 s (table 1); the spread a guess to tune" },
    -- How slowly this person's comfortable gap shrinks while waiting at a line (gap_shrink is divided by it): a patient
    -- driver (2) waits twice as long before taking a smaller gap.
    patience = { usual = 1.0, low = 0.5, high = 2.0, unit = "ratio", source = "[~] a guess to tune" },
  },

  -- WHAT A DRIVER DOES with what it notices. Answers combine by fixed arithmetic (the nearest place to stop by, the
  -- lowest top speed), so the order of the rules changes nothing.
  rules = {
    { name = "speed limit",       give = { top_speed = "my_limit" } },
    { name = "lower limit ahead", give = { top_speed = "slower_ahead" } },
    { name = "bend ahead",        give = { top_speed = "corner_speed" } },
    { name = "lane ends",         when = "lane_ends_ahead", give = { stop_at = "lane_end" } },
    { name = "arrive",            give = { stop_at = "destination" } },
    -- Stop at the junction's line while the gap is too small (or until come to rest, where everyone stops first).
    { name = "give way",          when = "must_give_way", give = { stop_at = "give_way_line" } },
    -- Don't block the box (issue #264; CVC 22526 (a), unverified): refused room beyond a junction, wait at its line.
    { name = "no room beyond",    when = "no_room_beyond", give = { stop_at = "room_line" } },
    -- A full stop at the line where the control makes everyone stop (an all-way stop), and where the approach carries a
    -- stop sign (CVC 22450 (a)); then the give-way rule decides when to go.
    { name = "all-way stop",      when = { all = { "everyone_stops", { "not", "stopped_at_line" } } },
      give = { stop_at = "next_line" } },
    { name = "stop sign",         when = { all = { { "sign_rank", "is", "stop" }, { "not", "stopped_at_line" } } },
      give = { stop_at = "next_line" } },
    -- TRAFFIC LIGHTS (issue #261). A red: stop at the line (CVC 21453 (a)) -- unless the driver can no longer stop there,
    -- which the yellow below rules out for anyone driving at the limit (it then clears in the all-red).
    { name = "red light",         when = { all = { { "light", "is", "red" }, "can_stop_for_light" } },
      give = { stop_at = "light_line" } },
    -- A yellow: stop if you can stop comfortably before the line; if you cannot, go on (the yellow is timed for you to
    -- reach the line before the red). CVC 21452 (a): a yellow warns that the red is coming.
    { name = "yellow light",      when = { all = { { "light", "is", "yellow" }, "can_stop_for_light" } },
      give = { stop_at = "light_line" } },
    -- Red, may turn (turn_on_red above): a full stop at the line first; then the "give way" rule waits for a gap in
    -- everyone (CVC 21453 (b), section unverified).
    { name = "turn on red",       when = { all = { { "light", "is", "red_may_turn" }, { "not", "stopped_at_line" } } },
      give = { stop_at = "next_line" } },
    -- PEOPLE ON CROSSWALKS (ADR-0452): give way to anyone on a crosswalk my way crosses, and to anyone at its kerb plainly
    -- about to cross where no lights run it (and I can still stop comfortably), stopping before it. At lights the people
    -- cross on their WALK and a turning car on its green meets them here; at a stop sign the car stops at its line first
    -- (the rule above), then this holds it while someone is on or stepping onto the crosswalk. Sources: the UK's Zebra,
    -- Pelican and Puffin Pedestrian Crossings Regulations 1997, regulation 25 (a pedestrian on the carriageway within a
    -- zebra crossing has precedence over any vehicle) and Highway Code rules 195 (be ready to stop for people waiting at
    -- a zebra; you MUST give way once one has moved onto it) and H2 (2022: at a junction, give way to people crossing or
    -- waiting to cross the road you turn into or out of); Japan's Road Traffic Act (Act No. 105 of 1960), article 38
    -- paragraph 1 (approaching a crosswalk, a driver keeps to a speed at which it can stop before it, and stops before it
    -- for a pedestrian crossing or about to cross, so as not to obstruct them). Numbers and wording from memory,
    -- unverified against the texts.
    { name = "give way to people crossing", when = "person_at_crosswalk", give = { stop_at = "crosswalk_stop" } },
    -- WHAT IS IN MY WAY (ADR-0451; design section 6), whatever it is. Follow it like a car ahead and stop short of it ...
    { name = "something in the way", when = "thing_ahead", give = { stop_at = "thing_stop" } },
    -- ... sound the horn at it, once, standing close behind it (Glenn: "it would be funny to also get a horn sound") ...
    { name = "horn at what stands in the way",
      when = { all = { "thing_ahead", "standing", { "thing_gap", "<", "horn_within" } } }, give = { action = "horn" } },
    -- ... and when it stands and will not move by itself -- something, not someone (a crate, a road block, a wreck, a car
    -- left in the lane), or someone who did not move for my horn -- at once (Glenn, 2026-12-14: "I don't think we should
    -- artificially wait for things ... especially while driving"; ADR-0708, ADR-0710): go round it where there is room ...
    { name = "go round it", when = { all = { "thing_ahead", "thing_stays", "room_to_pass" } }, give = { pass = "swerve" } },
    -- ... and where there is none, look for another way from where I am. (Someone walking moves on: the driver waits for
    -- them, as the road makes one wait.)
    { name = "another way round it", when = { all = { "thing_ahead", "thing_stays", { "not", "room_to_pass" } } },
      give = { way = "another" } },
    -- CHANGE LANES FOR MY ROUTE (sitting 5): my route needs the lane beside, and there is a safe gap in it. With no gap,
    -- I keep to my lane; past my last chance I am routed again from it (the move step's, not a rule: I do not stop in a
    -- through lane to wait for one while another way on exists).
    { name = "change lanes for my route", when = { all = { "wrong_lane", "gap_beside", { "not", "lane_by_choice" } } },
      give = { lane = "change" } },
    -- BACK FOR MY ROUTE (ADR-0720): in a lane by choice, my last chance nears: I move back while a gap allows.
    { name = "back for my route",
      when = { all = { "wrong_lane", "gap_beside", { "last_chance", "<", "come_back_within" } } },
      give = { lane = "change" } },
    -- PASSING (ADR-0715): my route is content with my lane, the lane beside is better (MOBIL's incentive, keeping to the
    -- kerb lane unless passing) and the gap there is safe: I move over, and my route is planned again from there.
    { name = "change lanes for a better lane", when = { all = { "better_lane", "gap_beside" } }, give = { lane = "change" } },
    -- ...save where nothing leads on from my lane at all: then I stop where a move across still fits and wait there for
    -- a gap, as a driver boxed into a lane that ends must.
    { name = "wait to change lanes", when = "must_wait_to_change", give = { stop_at = "change_wait_line" } },
    -- LETTING IN (design section 6): a car just ahead in the lane beside indicates into mine -- it must get over, and
    -- has no gap -- so I ease off and keep behind where it would be, one car at a time (zipper: having let one in, not
    -- the next until that one is across). UK Highway Code rule 134 (in queues, let a merging car in; take turns where
    -- lanes merge), from memory. [~] every driver lets in; by personality is owed.
    { name = "let in", when = "car_wanting_in", give = { let_in = "yes" } },
    -- DROPPING BACK FOR A GAP: my route needs the lane beside, my last chance nears, and a car there closes the gap; I
    -- ease back behind it rather than drive on to my lane's end (zipper: the car behind it lets me in, "let in" above).
    { name = "drop back for a gap",
      when = { all = { "wrong_lane", "car_blocking_my_gap", { "last_chance", "<", "drop_back_within" } } },
      give = { gap = "drop_back" } },
  },

  -- THE PLACEMENT POLICY (issue #240; ADR-0422): how the city planner chooses each junction's control and each road's
  -- posted limit is SHARED by every city, in rules/control_policy.lua; the lab uses it as it is, overriding nothing
  -- (`city_plan controls GRAPH.json rules/lab.lua --write` plans the lab's road graph with it). Its controls and signs
  -- are checked against this rule set's.
  placement = { policy = "rules/control_policy.lua" },
}
