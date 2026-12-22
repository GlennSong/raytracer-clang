-- furniture_rooms.lua -- ROOM PROGRAMS (the furniture library, M3b; Glenn, 2026-10-03: "go ahead with the furniture
-- tags"). What a room of each kind holds, as steps run in order. Loaded with furniture_library.lua; the floor plans
-- (room_plan.cpp) name the kinds: office, bedroom, flat, living, kitchen, open_plan, meeting, kitchenette, closet,
-- bath (restroom outside a home), desk_row, lounge, reception, gallery, ward, exam, nurses_station, waiting, nave,
-- foyer, auditorium, market, cell, courtroom, council_chamber, engine_bay, garage, shop_floor, warehouse, hotel_lobby,
-- copy_room, phone_booths, water_cooler, sales_floor (and its departments'), cash_desk, fitting_rooms, stockroom,
-- hotel_room, hotel_suite, linen_room. Shops
-- are still furnished in code, by their trade.
--
-- A PICK is a piece name ("monitor") or what the piece is -- { family = "...", tags = { ... } }: every piece in
-- furniture_library.lua of that family carrying ALL those tags and fitting the slot, the largest that fits.
-- Describe a new piece with the right family and tags and the rooms it suits start using it.
--
-- STEPS
--   wall = { w, d }   a w x d footprint against a wall (w along it, d out into the room). With `pick`, that one piece
--                     centred; with `set`, several pieces, each { pick, x, z [, y] [, faces = "wall"] [, fit = {w, d}] }:
--                     x along the wall from the footprint's left end, z out from it, `faces = "wall"` turned back
--                     toward the wall (a chair at its desk), `fit` the slot a pick must fit (default: the footprint).
--   sides             the walls to try, in order: 0 the window wall, 2 the one opposite, 1 and 3 the ends; "long" =
--                     the room's long walls first; "opposite" = across from the previous step (only if it placed).
--   ring_sides        the walls to try in a ring floor's room (offices round a core), when different.
--   tall              it stands up the wall (no picture over it).   clear  floor kept free in front (metres; a
--                     described clearance wins).   count  a number, or { per = m, min, max }: one per m of width.
--   min_w             only in a room wider than this.
--   grid = { w, d }   cells in rows out from the window wall (the first `from` metres off it, default 0.6; the last
--                     `to` short of the far wall, default 0.8; at most `rows` rows):
--                     aisle = { x, z }; short = a shallower cell where a full one will not fit, built with
--                     short_style (the piece's style bits).
--   counter = "kitchen" | "kitchenette"   a run of 0.6 m modules: base, sink, hob, tall_unit, wall_unit picks.
--   hang = pick       on the first clear wall of `sides` (`any_wall`: an outside wall too, over its windows).
--   at = { across, deep }   the pick at a set spot, seen from the room's door: across from its left wall (0) to its
--                     right (1), deep from the door's wall (0) to the far wall (1), the piece's middle there, facing
--                     the door and turned `turn` degrees (counter-clockwise seen from above). The Cornell room's blocks.
--   one_of = { step, step }   one per building (its hash): offices are pods or cubicles, a building at a time -- the
--                     others in turn where the building's choice fits nothing; `fallback = step` beside it where
--                     none of them does.

local function office_kind(tags) return { family = "seating", tags = tags } end

furniture_rooms = {
  office = {
    -- the desk backs onto the window, its chair in front facing it, the monitor on top; two in a wide office
    { wall = { 1.6, 1.6 }, sides = "long", ring_sides = { 0, 1, 3 }, count = { per = 3.4, min = 1, max = 2 },
      set = {
        { pick = { family = "surface", tags = { "office" } }, x = 0.8 },
        { pick = "monitor", x = 0.8, z = 0.12, y = 0.75 },
        { pick = office_kind({ "office" }), x = 0.8, z = 1.55, faces = "wall", fit = { 0.7, 0.7 } },
      } },
    { wall = { 0.46, 0.6 }, sides = { 1, 3, 2 }, tall = true, clear = 0.6, pick = { family = "storage", tags = { "office" } } },
    { wall = { 0.9, 0.9 }, sides = { 2, 1, 3 }, min_w = 5.5, pick = { family = "decor", tags = { "plant" } } },
  },

  bedroom = {
    -- the bed, head to a wall, between two nightstands; a wardrobe on another wall
    { wall = { 2.6, 2.12 }, sides = "long", ring_sides = { 1, 3, 0 },
      set = {
        { pick = { family = "storage", tags = { "bedroom" } }, x = 0.25, fit = { 0.5, 0.5 } },
        { pick = { family = "sleeping", tags = { "bedroom" } }, x = 1.3 },
        { pick = { family = "storage", tags = { "bedroom" } }, x = 2.35, fit = { 0.5, 0.5 } },
      } },
    { wall = { 1.2, 0.6 }, sides = { 1, 3, 0, 2 }, tall = true, clear = 0.7, pick = { family = "storage", tags = { "bedroom" } } },
  },

  flat = {   -- a studio: the bed, the kitchenette along a wall, and a sofa in place of the wardrobe
    { wall = { 2.6, 2.12 }, sides = "long", ring_sides = { 1, 3, 0 },
      set = {
        { pick = { family = "storage", tags = { "bedroom" } }, x = 0.25, fit = { 0.5, 0.5 } },
        { pick = { family = "sleeping", tags = { "bedroom" } }, x = 1.3 },
        { pick = { family = "storage", tags = { "bedroom" } }, x = 2.35, fit = { 0.5, 0.5 } },
      } },
    { counter = "kitchenette", wall = { 0, 0.64 }, sides = { 2, 1, 3 }, tall = true,
      base = "kitchen_base", sink = "kitchen_sink", tall_unit = "kitchen_tall" },
    { wall = { 2.16, 1.75 }, sides = { 2, 0, 1, 3 },
      set = {
        { pick = { family = "seating", tags = { "living" } }, x = 1.08, fit = { 2.16, 1.0 } },
        { pick = { family = "surface", tags = { "living" } }, x = 1.08, z = 1.15, fit = { 1.2, 0.7 } },
      } },
  },

  living = {
    -- the sofa on a long wall with a rug and a coffee table before it, the TV across the room, an armchair
    { wall = { 2.16, 1.75 }, sides = "long",
      set = {
        { pick = { family = "seating", tags = { "living" } }, x = 1.08, fit = { 2.16, 1.0 } },
        { pick = { family = "decor", tags = { "living", "floor" } }, x = 1.08, z = 0.75 },
        { pick = { family = "surface", tags = { "living" } }, x = 1.08, z = 1.15, fit = { 1.2, 0.7 } },
      } },
    { wall = { 1.6, 0.42 }, sides = "opposite", tall = true, clear = 0.8, pick = { family = "storage", tags = { "living" } } },
    { wall = { 0.84, 0.84 }, sides = { 1, 3, 0, 2 }, pick = { family = "seating", tags = { "living" } } },
  },

  kitchen = {
    -- the counter run on the longest wall (fridge tower, sink, hob, a wall cupboard over each base), a table for two
    { counter = "kitchen", wall = { 0, 0.64 }, sides = "long", tall = true, clear = 0.9,
      base = "kitchen_base", sink = "kitchen_sink", hob = "kitchen_hob", tall_unit = "kitchen_tall", wall_unit = "kitchen_wall" },
    { wall = { 1.4, 1.85 }, sides = { 0, 1, 2, 3 },
      set = {
        { pick = { family = "surface", tags = { "dining" } }, x = 0.7, z = 0.5, fit = { 1.4, 0.9 } },
        { pick = { family = "seating", tags = { "dining" } }, x = 0.7, z = 0.0, fit = { 0.6, 0.6 } },
        { pick = { family = "seating", tags = { "dining" } }, x = 0.7, z = 1.85, faces = "wall", fit = { 0.6, 0.6 } },
      } },
  },

  open_plan = {
    -- benching pods of six (four where six will not go), or cubicles: one or the other, a building at a time
    { one_of = {
        { grid = { 3.1, 4.8 }, aisle = { 1.3, 1.6 }, short = 3.2, short_style = 4, pick = "desk_pod" },
        { grid = { 2.4, 2.4 }, aisle = { 0.2, 1.6 }, pick = "cubicle" },
      },
      -- a zone too shallow for either: rows of desks at the glass
      fallback = { grid = { 1.6, 1.6 }, from = 0.15, aisle = { 0.2, 1.2 },
        set = {
          { pick = "desk_screen", x = 0.03 },
          { pick = { family = "surface", tags = { "office" } }, x = 0.8 },
          { pick = "monitor", x = 0.8, z = 0.12, y = 0.75 },
          { pick = office_kind({ "office" }), x = 0.8, z = 1.55, faces = "wall", fit = { 0.7, 0.7 } },
        } } },
  },

  desk_row = {
    -- an office floor too shallow for rooms (a setback tier round its base's core): a desk at every window, the chair
    -- on the room side facing out, the walk to the core behind; a low screen between each desk and the next
    { grid = { 1.6, 1.6 }, from = 0.15, aisle = { 0.2, 9.0 },
      set = {
        { pick = "desk_screen", x = 0.03 },
        { pick = { family = "surface", tags = { "office" } }, x = 0.8 },
        { pick = "monitor", x = 0.8, z = 0.12, y = 0.75 },
        { pick = office_kind({ "office" }), x = 0.8, z = 1.55, faces = "wall", fit = { 0.7, 0.7 } },
      } },
  },

  lounge = {
    -- a residential tower's floor too shallow for flats: the residents' lounge, a sofa and its table at every few
    -- windows, facing in, the walk to the core behind
    { grid = { 2.4, 1.9 }, from = 0.15, aisle = { 1.4, 9.0 },
      set = {
        { pick = { family = "seating", tags = { "living" } }, x = 1.2, fit = { 2.16, 1.0 } },
        { pick = { family = "surface", tags = { "living" } }, x = 1.2, z = 1.15, fit = { 1.2, 0.7 } },
      } },
  },

  reception = {
    -- an office floor's front desk, its back to the screen, facing the lifts across the corridor: the receptionist's
    -- chair behind it; a chair for visitors at each end of the room, a plant
    { wall = { 2.4, 1.6 }, sides = { 0 },
      set = {
        { pick = "office_chair", x = 1.2, z = 0.05, fit = { 0.7, 0.7 } },
        { pick = "reception_desk", x = 1.2, z = 0.75 },
      } },
    { wall = { 0.84, 0.84 }, sides = { 1 }, pick = "lounge_chair" },
    { wall = { 0.84, 0.84 }, sides = { 3 }, pick = "lounge_chair" },
    { wall = { 0.9, 0.9 }, sides = { 3, 1 }, pick = { family = "decor", tags = { "plant" } } },
  },

  gallery = {
    -- a museum's room: pictures round the walls (never over a window), glass display cases down the middle, a bench
    { grid = { 1.6, 0.7 }, from = 2.2, aisle = { 1.8, 2.0 }, pick = "display_case" },
    { wall = { 1.8, 0.6 }, sides = { 2, 1, 3 }, clear = 1.0, pick = "bench" },
    { hang = "picture", sides = { 1, 3, 2, 0 } },
    { hang = "picture", sides = { 3, 1, 2, 0 } },
    { hang = "picture", sides = { 2, 1, 3, 0 } },
    { hang = "picture", sides = { 1, 3, 2, 0 } },
    { hang = "picture", sides = { 3, 1, 2, 0 } },
    { hang = "picture", sides = { 2, 0, 1, 3 } },
  },

  -- THE HOSPITAL (hospitalPlan, room_plan.cpp)
  ward = {
    -- a patients' room: a hospital bed head to a side wall with its bedside cabinet, a second across from it in a room
    -- wide enough; a chair for visitors by the window
    { wall = { 1.6, 2.3 }, sides = { 1, 3 }, clear = 0.8,
      set = {
        { pick = "hospital_bed", x = 0.55 },
        { pick = "nightstand", x = 1.33, fit = { 0.5, 0.5 } },
      } },
    { wall = { 1.6, 2.3 }, sides = "opposite", clear = 0.8, min_w = 4.4,
      set = {
        { pick = "hospital_bed", x = 0.55 },
        { pick = "nightstand", x = 1.33, fit = { 0.5, 0.5 } },
      } },
    { wall = { 0.84, 0.84 }, sides = { 0, 2 }, pick = "lounge_chair" },
  },

  exam = {
    -- an examination room: the couch along a side wall, the doctor's desk at the window, a basin by the door
    { wall = { 2.0, 0.8 }, sides = { 1, 3 }, clear = 0.7, pick = "exam_couch" },
    { wall = { 1.6, 1.6 }, sides = { 0, 2 },
      set = {
        { pick = { family = "surface", tags = { "office" } }, x = 0.8 },
        { pick = "monitor", x = 0.8, z = 0.12, y = 0.75 },
        { pick = office_kind({ "office" }), x = 0.8, z = 1.55, faces = "wall", fit = { 0.7, 0.7 } },
      } },
    { wall = { 0.8, 0.5 }, sides = { 2, 3, 1 }, clear = 0.6, pick = "vanity" },
  },

  nurses_station = {
    -- the counter facing the ward corridor, two nurses' chairs behind it, the records cabinets on the end walls
    { wall = { 2.4, 1.6 }, sides = { 2 },
      set = {
        { pick = "office_chair", x = 0.6, z = 0.05, fit = { 0.7, 0.7 } },
        { pick = "office_chair", x = 1.8, z = 0.05, fit = { 0.7, 0.7 } },
        { pick = "reception_desk", x = 1.2, z = 0.75 },
      } },
    { wall = { 0.46, 0.6 }, sides = { 1, 3 }, tall = true, clear = 0.6, pick = { family = "storage", tags = { "office" } } },
  },

  waiting = {
    -- the entrance lobby: the information desk facing the doors, rows of waiting seats between, plants
    { wall = { 2.4, 1.6 }, sides = { 2 },
      set = {
        { pick = "office_chair", x = 1.2, z = 0.05, fit = { 0.7, 0.7 } },
        { pick = "reception_desk", x = 1.2, z = 0.75 },
      } },
    { grid = { 2.4, 0.8 }, from = 3.0, aisle = { 1.4, 1.0 }, pick = "waiting_seats" },
    { wall = { 0.9, 0.9 }, sides = { 1, 3 }, pick = { family = "decor", tags = { "plant" } } },
    { wall = { 0.9, 0.9 }, sides = { 3, 1 }, pick = { family = "decor", tags = { "plant" } } },
  },

  -- THE CIVIC HALLS (hallPlan / campusPlan, room_plan.cpp): side 0 is the street side or the public end, side 2 the
  -- far wall -- the altar's, the screen's, the bench's
  nave = {
    -- a church: the altar and the lectern on the far wall, pews in blocks either side of the aisles facing them
    { wall = { 2.4, 1.4 }, sides = { 2 }, pick = "altar" },
    { wall = { 0.8, 0.7 }, sides = { 2 }, pick = "lectern" },
    { grid = { 3.0, 0.75 }, from = 2.2, to = 4.5, aisle = { 2.2, 0.3 }, pick = "pew" },
    { wall = { 0.9, 0.9 }, sides = { 2, 1, 3 }, pick = { family = "decor", tags = { "plant" } } },
  },

  foyer = {
    -- a cinema's: the ticket desk facing the doors, the concession (a counter and its fridges), seats to wait on
    { wall = { 2.4, 1.6 }, sides = { 2, 1 },
      set = {
        { pick = "office_chair", x = 1.2, z = 0.05, fit = { 0.7, 0.7 } },
        { pick = "reception_desk", x = 1.2, z = 0.75 },
      } },
    { wall = { 1.8, 0.7 }, sides = { 1, 3, 2 }, clear = 1.0, pick = "shop_counter" },
    { wall = { 0.9, 0.7 }, sides = "opposite", tall = true, clear = 0.8, pick = "drinks_fridge" },
    { grid = { 2.4, 0.8 }, from = 2.0, aisle = { 1.6, 1.4 }, rows = 2, pick = "waiting_seats" },
    { hang = "picture", sides = { 1, 3, 2 } },
    { hang = "picture", sides = { 3, 1, 2 } },
  },

  auditorium = {
    -- the screen high on the far wall; rows of six on their risers raking up toward the door (the back), an aisle
    -- stair beside every block of rows
    { hang = "cinema_screen", sides = { 2 }, any_wall = true },
    { grid = { 4.3, 1.0 }, from = 0.6, to = 4.0, aisle = { 0.0, 0.0 }, tiers = true,
      set = {
        { pick = "aisle_step", x = 0.45 },
        { pick = "cinema_row", x = 2.6 },
      } },
  },

  market = {
    -- a market hall: stalls in rows, aisles between to walk and shop
    { grid = { 2.4, 1.4 }, from = 2.0, aisle = { 1.2, 2.4 }, pick = "market_stall" },
  },

  cell = {
    -- a police cell: a bunk along a side wall, a steel toilet in the corner
    { wall = { 0.9, 2.0 }, sides = { 1, 3 }, pick = "single_bed" },
    { wall = { 0.5, 0.7 }, sides = { 0, 3, 1 }, pick = "toilet" },
  },

  courtroom = {
    -- the bench across the far end (the judge, the witness box, the clerk), the jury box on a side wall, counsel's
    -- tables facing the bench, the public's benches at the back by the door
    { wall = { 4.0, 2.2 }, sides = { 2 }, pick = "judge_bench" },
    { wall = { 3.6, 2.0 }, sides = { 3, 1 }, pick = "jury_box" },
    { grid = { 3.0, 0.75 }, from = 0.6, aisle = { 1.2, 0.3 }, rows = 4, pick = "pew" },
    { grid = { 2.4, 1.6 }, from = 5.2, aisle = { 1.6, 0.0 }, rows = 1,
      set = {
        { pick = { family = "surface", tags = { "office" } }, x = 1.2, z = 0.75, fit = { 1.6, 0.8 } },
        { pick = office_kind({ "office" }), x = 0.7, z = 0.05, fit = { 0.7, 0.7 } },
        { pick = office_kind({ "office" }), x = 1.7, z = 0.05, fit = { 0.7, 0.7 } },
      } },
  },

  council_chamber = {
    -- the dais across the far end, the councillors' desks in rows facing it, the public at the back
    { wall = { 4.0, 2.2 }, sides = { 2 }, pick = "judge_bench" },
    { grid = { 3.0, 0.75 }, from = 0.6, aisle = { 1.2, 0.3 }, rows = 3, pick = "pew" },
    { grid = { 1.6, 1.6 }, from = 4.6, aisle = { 0.4, 0.6 },
      set = {
        { pick = { family = "surface", tags = { "office" } }, x = 0.8, z = 0.75, fit = { 1.6, 0.8 } },
        { pick = office_kind({ "office" }), x = 0.8, z = 0.05, fit = { 0.7, 0.7 } },
      } },
  },

  engine_bay = {
    -- a fire station's: the crew's gear lockers along the side walls, a workbench and a locker at the back; the floor
    -- behind each open bay door is its engine's (the city sim parks it there) and stays clear
    { grid = { 0.9, 0.6 }, from = 11.0, aisle = { 0.05, 1.8 }, rows = 1, run = { 6, 2.0 }, pick = "gear_locker" },
    { wall = { 0.9, 0.6 }, sides = { 1, 3 }, tall = true, clear = 0.8, count = { per = 4.0, min = 1, max = 4 }, pick = "gear_locker" },
    { wall = { 2.4, 0.75 }, sides = { 2 }, clear = 0.8, pick = { family = "surface", tags = { "lab" } } },
    { wall = { 0.46, 0.6 }, sides = { 2 }, tall = true, clear = 0.6, pick = { family = "storage", tags = { "office" } } },
  },

  garage = {
    -- a house's (ADR-0731): shelving along the side walls and a workbench at the back; the floor behind the bay door
    -- is the household's car's (the city sim parks it there) and stays clear
    { wall = { 0.9, 0.45 }, sides = { 1, 3 }, tall = true, clear = 0.6, count = { per = 2.5, min = 1, max = 3 }, pick = { family = "storage", tags = { "office" } } },
    { wall = { 1.6, 0.7 }, sides = { 2 }, clear = 0.8, pick = { family = "surface", tags = { "lab" } } },
  },

  shop_floor = {
    -- a factory: workbenches along the walls, the machines in rows down the floor (aisles to walk and wheel between),
    -- pallets of stock and the forklift by the loading bays
    { wall = { 1.3, 3.0 }, sides = { 3, 1 }, clear = 1.5, pick = "forklift" },
    { wall = { 1.2, 1.0 }, sides = { 1, 3 }, clear = 1.2, count = { per = 6.0, min = 1, max = 3 }, pick = "pallet_stack" },
    { wall = { 2.0, 0.8 }, sides = { 1, 3, 2 }, clear = 1.0, count = { per = 3.0, min = 2, max = 6 }, pick = "workbench" },
    { grid = { 2.6, 1.6 }, from = 6.0, aisle = { 1.6, 2.6 }, run = { 3, 3.0 }, pick = "machine" },
  },

  warehouse = {
    -- a warehouse: double-sided pallet racking in runs down the floor, wide aisles for the forklift, pallets waiting
    -- by the loading bays
    { grid = { 2.8, 2.2 }, from = 6.0, aisle = { 0.0, 3.2 }, run = { 4, 3.2 }, pick = "pallet_rack" },
    { wall = { 1.2, 1.0 }, sides = { 1, 3 }, clear = 1.2, count = { per = 4.0, min = 2, max = 5 }, pick = "pallet_stack" },
    { wall = { 1.3, 3.0 }, sides = { 3, 1 }, clear = 1.5, pick = "forklift" },
    { wall = { 2.0, 0.8 }, sides = { 2, 1, 3 }, clear = 1.0, pick = "workbench" },
  },

  hotel_lobby = {
    -- a hotel's: the reception desk on the back wall facing the doors, two clerks behind it; a sofa and its table on
    -- each side wall, an armchair, plants, pictures; the middle kept for the walk from the doors to the lifts
    { wall = { 3.0, 1.6 }, sides = { 2 },
      set = {
        { pick = "office_chair", x = 0.9, z = 0.05, fit = { 0.7, 0.7 } },
        { pick = "office_chair", x = 2.1, z = 0.05, fit = { 0.7, 0.7 } },
        { pick = "reception_desk", x = 1.5, z = 0.75 },
      } },
    { wall = { 2.16, 1.75 }, sides = { 1 }, clear = 1.0,
      set = {
        { pick = { family = "seating", tags = { "living" } }, x = 1.08, fit = { 2.16, 1.0 } },
        { pick = { family = "surface", tags = { "living" } }, x = 1.08, z = 1.15, fit = { 1.2, 0.7 } },
      } },
    { wall = { 2.16, 1.75 }, sides = { 3 }, clear = 1.0,
      set = {
        { pick = { family = "seating", tags = { "living" } }, x = 1.08, fit = { 2.16, 1.0 } },
        { pick = { family = "surface", tags = { "living" } }, x = 1.08, z = 1.15, fit = { 1.2, 0.7 } },
      } },
    { wall = { 0.84, 0.84 }, sides = { 1, 3 }, pick = "lounge_chair" },
    { wall = { 0.9, 0.9 }, sides = { 2, 1, 3 }, pick = { family = "decor", tags = { "plant" } } },
    { wall = { 0.9, 0.9 }, sides = { 2, 3, 1 }, pick = { family = "decor", tags = { "plant" } } },
    { hang = "picture", sides = { 1, 3 } },
    { hang = "picture", sides = { 3, 1 } },
  },

  meeting = {
    { wall = { 3.0, 2.4 }, sides = { 0, 2 }, pick = { family = "surface", tags = { "meeting" } } },
    { hang = "whiteboard", sides = { 1, 3 } },
  },

  kitchenette = {
    { counter = "kitchenette", wall = { 0, 0.64 }, sides = { 2, 0 }, tall = true,
      base = "kitchen_base", sink = "kitchen_sink", tall_unit = "kitchen_tall" },
    { wall = { 1.4, 1.85 }, sides = { 0, 1, 3 },
      set = {
        { pick = { family = "surface", tags = { "dining" } }, x = 0.7, z = 0.5, fit = { 1.4, 0.9 } },
        { pick = { family = "seating", tags = { "dining" } }, x = 0.7, z = 0.0, fit = { 0.6, 0.6 } },
        { pick = { family = "seating", tags = { "dining" } }, x = 0.7, z = 1.85, faces = "wall", fit = { 0.6, 0.6 } },
      } },
    { wall = { 0.34, 0.36 }, sides = { 1, 3, 0 }, clear = 0.7, pick = "water_cooler" },
  },

  -- THE ZONED OFFICE FLOOR's points (floor_programs.lua): side 0 is the wall away from the door (an open zone's
  -- side 2 is the aisle it opens onto)
  copy_room = {
    -- the copier on the back wall, a second in a wide room; filing cabinets and a shelf of paper on the side walls
    { wall = { 0.62, 0.68 }, sides = { 0, 1, 3 }, clear = 0.9, pick = "copier" },
    { wall = { 0.62, 0.68 }, sides = { 0, 1, 3 }, clear = 0.9, min_w = 4.2, pick = "copier" },
    { wall = { 0.46, 0.6 }, sides = { 1, 3, 0 }, tall = true, clear = 0.6, count = { per = 1.4, min = 1, max = 3 },
      pick = { family = "storage", tags = { "office" } } },
    { wall = { 1.2, 0.5 }, sides = { 3, 1, 0 }, tall = true, clear = 0.6, pick = "shelving" },
  },

  phone_booths = {
    -- a row of booths along the long wall, doors to the aisle; a second row across where the zone is deep enough
    { wall = { 1.0, 1.0 }, sides = "long", clear = 0.9, count = { per = 1.1, min = 1, max = 6 }, pick = "phone_booth" },
    { wall = { 1.0, 1.0 }, sides = "opposite", clear = 0.9, count = { per = 1.1, min = 1, max = 6 }, pick = "phone_booth" },
    { wall = { 0.9, 0.9 }, sides = { 1, 3 }, pick = { family = "decor", tags = { "plant" } } },
  },

  water_cooler = {
    -- the cooler against a wall, a high table to stand at with a stool each side, a plant
    { wall = { 0.34, 0.36 }, sides = { 0, 1, 3 }, clear = 0.7, pick = "water_cooler" },
    { wall = { 1.9, 0.7 }, sides = { 1, 3, 0 },
      set = {
        { pick = "bar_stool", x = 0.21, fit = { 0.42, 0.42 } },
        { pick = "high_table", x = 0.95 },
        { pick = "bar_stool", x = 1.69, fit = { 0.42, 0.42 } },
      } },
    { wall = { 0.9, 0.9 }, sides = { 3, 1, 0 }, pick = { family = "decor", tags = { "plant" } } },
  },

  -- A DEPARTMENT STORE (floor_programs.lua department_store): a department a floor. A sales floor runs its
  -- department's program ("sales_floor:" .. the trade's name, trades.h) where there is one, else this one: shelves
  -- round its walls, runs of gondolas with cross aisles. Side 0 is the glass (a window lot) or any side (the interior).
  sales_floor = {
    { grid = { 2.4, 1.0 }, from = 1.4, to = 1.4, aisle = { 0.0, 1.8 }, run = { 4, 2.0 }, pick = "gondola" },
  },
  -- (an open sales floor's sides are lot lines, not walls: its fittings stand free, back to back where they have a
  -- back, never a wall piece showing its back to the aisle)
  ["sales_floor:boutique"] = {
    -- fashion: rails in short runs with room to browse between
    { grid = { 1.6, 0.6 }, from = 1.4, to = 1.4, aisle = { 0.0, 1.5 }, run = { 3, 1.8 }, pick = "clothes_rack" },
    { wall = { 0.9, 0.9 }, sides = { 0, 1, 3 }, pick = { family = "decor", tags = { "plant" } } },
  },
  ["sales_floor:electronics"] = {
    -- a row of TV walls back to back, display tables of laptops and phones in rows beyond
    { grid = { 1.6, 0.84 }, from = 1.4, aisle = { 0.0, 1.8 }, rows = 1, run = { 4, 1.6 },
      set = {
        { pick = "tv_unit", x = 0.8, z = 0.42, faces = "wall", fit = { 1.6, 0.42 } },
        { pick = "tv_unit", x = 0.8, z = 0.42, fit = { 1.6, 0.42 } },
      } },
    { grid = { 1.4, 0.85 }, from = 4.2, to = 1.4, aisle = { 1.4, 1.6 }, pick = "dining_table" },
  },
  ["sales_floor:bookshop"] = {
    -- books: rows of bookcases back to back, a cross aisle every four; a table to browse at
    { wall = { 1.4, 1.85 }, sides = { 0, 1, 3 }, pick = "reading_table" },
    { grid = { 1.2, 0.72 }, from = 1.4, to = 1.4, aisle = { 0.0, 1.5 }, run = { 4, 1.6 },
      set = {
        { pick = { family = "storage", tags = { "books" } }, x = 0.6, z = 0.36, faces = "wall", fit = { 1.2, 0.36 } },
        { pick = { family = "storage", tags = { "books" } }, x = 0.6, z = 0.36, fit = { 1.2, 0.36 } },
      } },
  },
  ["sales_floor:bakery"] = {
    -- THE FOOD HALL: a row of counters of cakes and deli down the floor, tables round them
    { grid = { 1.6, 0.7 }, from = 1.6, aisle = { 0.0, 2.4 }, rows = 1, run = { 3, 2.0 }, pick = "display_case" },
    { grid = { 1.5, 1.7 }, from = 0.6, aisle = { 0.6, 0.6 },
      set = {
        { pick = "bistro_chair", x = 0.75 },
        { pick = "bistro_table", x = 0.75, z = 0.5 },
        { pick = "bistro_chair", x = 0.75, z = 1.7, faces = "wall" },
      } },
  },
  cash_desk = {
    -- the floor's tills: a counter (two where there is room), someone behind each, a display case beside them
    { wall = { 1.8, 1.6 }, sides = { 2, 1, 3, 0 }, set = { { pick = "shop_counter", x = 0.9, z = 0.85 } } },
    { wall = { 1.8, 1.6 }, sides = { 2, 1, 3, 0 }, min_w = 4.5, set = { { pick = "shop_counter", x = 0.9, z = 0.85 } } },
    { wall = { 1.6, 0.7 }, sides = { 1, 3, 0 }, clear = 1.0, pick = "display_case" },
  },
  fitting_rooms = {
    -- a row of fitting rooms down the long wall, a second row across where the room is deep enough; a bench to wait
    -- on, a plant
    { wall = { 1.0, 1.3 }, sides = "long", clear = 1.0, count = { per = 1.05, min = 1, max = 8 }, pick = "fitting_room" },
    { wall = { 1.0, 1.3 }, sides = "opposite", clear = 1.0, count = { per = 1.05, min = 1, max = 8 }, pick = "fitting_room" },
    { wall = { 1.5, 0.5 }, sides = { 1, 3 }, pick = "bench" },
    { wall = { 0.9, 0.9 }, sides = { 3, 1 }, pick = { family = "decor", tags = { "plant" } } },
  },
  stockroom = {
    -- the store's stock: shelving round the walls, cartons on pallets, a bench to unpack at
    { wall = { 1.2, 0.5 }, sides = "long", tall = true, count = { per = 1.25, min = 1, max = 8 }, pick = "shelving" },
    { wall = { 1.2, 0.5 }, sides = "opposite", tall = true, count = { per = 1.25, min = 1, max = 8 }, pick = "shelving" },
    { wall = { 1.2, 1.0 }, sides = { 1, 3 }, clear = 1.0, count = { per = 3.0, min = 1, max = 3 }, pick = "pallet_stack" },
    { wall = { 2.0, 0.8 }, sides = { 3, 1 }, clear = 1.0, pick = "workbench" },
  },

  -- A HOTEL (floor_programs.lua hotel): side 0 is the glass, side 2 the wall the bathroom and the door are on
  hotel_room = {
    -- the bed, head to the party wall between its nightstands, the TV across from it; a desk and its chair at the
    -- window, an armchair, a wardrobe by the door
    { wall = { 2.6, 2.12 }, sides = { 1, 3, 2 },
      set = {
        { pick = { family = "storage", tags = { "bedroom" } }, x = 0.25, fit = { 0.5, 0.5 } },
        { pick = { family = "sleeping", tags = { "bedroom" } }, x = 1.3 },
        { pick = { family = "storage", tags = { "bedroom" } }, x = 2.35, fit = { 0.5, 0.5 } },
      } },
    { wall = { 1.6, 0.42 }, sides = "opposite", clear = 0.8, pick = "tv_unit" },
    { wall = { 1.6, 1.4 }, sides = { 0, 1, 3 },
      set = {
        { pick = "desk", x = 0.8 },
        { pick = office_kind({ "office" }), x = 0.8, z = 1.35, faces = "wall", fit = { 0.7, 0.7 } },
      } },
    { wall = { 0.84, 0.84 }, sides = { 0, 1, 3 }, pick = "lounge_chair" },
    { wall = { 1.2, 0.6 }, sides = { 2, 1, 3 }, tall = true, clear = 0.7, pick = { family = "storage", tags = { "bedroom" } } },
  },
  hotel_suite = {
    -- the bed and its nightstands, the sitting room's sofa, coffee table and TV, a table for two at the window
    { wall = { 2.6, 2.12 }, sides = { 1, 3, 2 },
      set = {
        { pick = { family = "storage", tags = { "bedroom" } }, x = 0.25, fit = { 0.5, 0.5 } },
        { pick = { family = "sleeping", tags = { "bedroom" } }, x = 1.3 },
        { pick = { family = "storage", tags = { "bedroom" } }, x = 2.35, fit = { 0.5, 0.5 } },
      } },
    { wall = { 2.16, 1.75 }, sides = "opposite",
      set = {
        { pick = { family = "seating", tags = { "living" } }, x = 1.08, fit = { 2.16, 1.0 } },
        { pick = { family = "surface", tags = { "living" } }, x = 1.08, z = 1.15, fit = { 1.2, 0.7 } },
      } },
    { wall = { 1.6, 0.42 }, sides = { 2, 1, 3 }, clear = 0.8, pick = "tv_unit" },
    { wall = { 1.4, 1.85 }, sides = { 0 },
      set = {
        { pick = { family = "surface", tags = { "dining" } }, x = 0.7, z = 0.5, fit = { 1.4, 0.9 } },
        { pick = { family = "seating", tags = { "dining" } }, x = 0.7, z = 0.0, fit = { 0.6, 0.6 } },
        { pick = { family = "seating", tags = { "dining" } }, x = 0.7, z = 1.85, faces = "wall", fit = { 0.6, 0.6 } },
      } },
    { wall = { 0.84, 0.84 }, sides = { 0, 1, 3 }, pick = "lounge_chair" },
    { wall = { 1.2, 0.6 }, sides = { 2, 1, 3 }, tall = true, clear = 0.7, pick = { family = "storage", tags = { "bedroom" } } },
    { wall = { 0.9, 0.9 }, sides = { 0, 1, 3 }, pick = { family = "decor", tags = { "plant" } } },
  },
  linen_room = {
    -- housekeeping's: shelves of linen round the walls, a table to fold at
    { wall = { 1.2, 0.5 }, sides = "long", tall = true, count = { per = 1.25, min = 1, max = 6 }, pick = "shelving" },
    { wall = { 1.2, 0.5 }, sides = "opposite", tall = true, count = { per = 1.25, min = 1, max = 6 }, pick = "shelving" },
    { wall = { 2.0, 0.8 }, sides = { 1, 3, 0 }, clear = 0.9, pick = "workbench" },
  },

  closet = {
    { wall = { 1.2, 0.5 }, sides = "long", tall = true, pick = { family = "storage", tags = { "closet" } } },
  },

  restroom = {
    -- a bath room in a school, a museum, an office: a row of toilets down a long wall, basins across from them
    { wall = { 0.9, 0.7 }, sides = "long", clear = 0.6, count = { per = 1.0, min = 2, max = 5 }, pick = "toilet" },
    { wall = { 0.9, 0.5 }, sides = "opposite", clear = 0.6, count = { per = 1.2, min = 1, max = 3 }, pick = "vanity" },
  },

  bath = {
    { wall = { 1.7, 0.75 }, sides = "long", clear = 0.6, pick = { family = "fixture", tags = { "bathroom" } } },
    { wall = { 0.4, 0.7 }, sides = { 1, 3, 0, 2 }, clear = 0.6, pick = "toilet" },
    { wall = { 0.8, 0.5 }, sides = { 0, 1, 2, 3 }, clear = 0.6, pick = "vanity" },
  },
}

-- THE UNIVERSITY (campusPlan, room_plan.cpp): the corridor wall (side 2) is each room's front -- the door, the
-- whiteboard, the lectern -- and the seats face it, rows out from the windows.
furniture_rooms.classroom = {
  { wall = { 1.6, 0.8 }, sides = { 2 }, pick = { family = "surface", tags = { "office" } } },   -- the teacher's desk
  { hang = "whiteboard", sides = { 2, 1, 3 } },
  -- a desk and its chair a cell: the pupil sits on the window side of the desk, facing the front
  { grid = { 0.9, 1.25 }, aisle = { 0.35, 0.25 },
    set = {
      { pick = { family = "seating", tags = { "classroom" } }, x = 0.45, z = 0.0 },
      { pick = { family = "surface", tags = { "classroom" } }, x = 0.45, z = 1.05, faces = "wall" },
    } },
}

furniture_rooms.lecture_hall = {
  -- THE STAGE (Glenn: "more space for the lecturn and maybe a table next to the lecturn"): a 6.4 x 3.2 m front kept
  -- clear of seats, the lectern off-centre, a table beside it; the big board behind (style 4: 4 m wide)
  { wall = { 6.4, 3.2 }, sides = { 2 },
    set = {
      { pick = "lectern", x = 2.0, z = 0.9 },
      { pick = { family = "surface", tags = { "office" } }, x = 4.3, z = 0.7, fit = { 1.6, 0.8 } },
    } },
  { hang = "whiteboard", style = 4, sides = { 2, 1, 3 } },
  -- rows of six on their risers, stepping up toward the windows (the back); beside every block of rows its aisle
  -- STAIR, two steps a tier, so each row is reached on foot
  { grid = { 4.3, 1.0 }, aisle = { 0.0, 0.0 }, tiers = true,
    set = {
      { pick = "aisle_step", x = 0.45 },
      { pick = { family = "seating", tags = { "lecture" } }, x = 2.6 },
    } },
}

furniture_rooms.lab = {
  { hang = "whiteboard", sides = { 2, 1, 3 } },
  { grid = { 2.4, 0.75 }, aisle = { 1.0, 1.5 }, pick = { family = "surface", tags = { "lab" } } },
}

furniture_rooms.reading_room = {
  { wall = { 1.2, 0.35 }, sides = { 1, 3 }, tall = true, count = 6, pick = { family = "storage", tags = { "books" } } },
  { grid = { 2.6, 2.0 }, aisle = { 1.4, 1.2 }, pick = { family = "surface", tags = { "library" } } },
}

furniture_rooms.stacks = {
  -- shelving round the walls, then long rows of bookcases BACK TO BACK (books out to both aisles), a cross aisle
  -- every five
  { wall = { 1.2, 0.35 }, sides = { 1, 3, 0 }, tall = true, count = 8, pick = { family = "storage", tags = { "books" } } },
  { grid = { 1.2, 0.72 }, aisle = { 0.0, 1.2 }, run = { 5, 1.4 },
    set = {
      { pick = { family = "storage", tags = { "books" } }, x = 0.6, z = 0.36, faces = "wall", fit = { 1.2, 0.36 } },
      { pick = { family = "storage", tags = { "books" } }, x = 0.6, z = 0.36, fit = { 1.2, 0.36 } },
    } },
}

furniture_rooms.dorm = {
  -- two singles, their heads to the window wall, a desk and chair on each side wall, wardrobes by the door
  { wall = { 3.2, 2.1 }, sides = { 0 },
    set = {
      { pick = { family = "sleeping", tags = { "dorm" } }, x = 0.5, fit = { 1.0, 2.1 } },
      { pick = { family = "sleeping", tags = { "dorm" } }, x = 2.7, fit = { 1.0, 2.1 } },
    } },
  { wall = { 0.9, 1.2 }, sides = { 1, 3 }, count = 2,
    set = {
      { pick = { family = "surface", tags = { "classroom" } }, x = 0.45, z = 0.0 },
      { pick = { family = "seating", tags = { "classroom" } }, x = 0.45, z = 1.15, faces = "wall" },
    } },
  { wall = { 1.2, 0.6 }, sides = { 1, 3 }, count = 2, tall = true, clear = 0.7, pick = { family = "storage", tags = { "dorm" } } },
}
-- (a DORM is its own room kind and program, apart from a home's bedroom: its pieces are picked by the "dorm" tag --
-- singles, not the double; a wardrobe each -- so the two can change independently)

-- A LOFT'S OPEN FLOOR (floor_programs.lua `lofts`): the furniture stands in groups out on the floor, not round walls.
furniture_rooms.loft_living = {
  -- a sofa under the windows, a rug, a low table, an armchair facing it from across the rug
  { wall = { 2.4, 2.9 }, sides = { 0, 1, 3, 2 },
    set = {
      { pick = "rug", x = 1.2, z = 0.7 },
      { pick = "sofa", x = 1.2, z = 0.0 },
      { pick = "coffee_table", x = 1.2, z = 1.25 },
      { pick = "lounge_chair", x = 1.2, z = 2.9, faces = "wall" },
    } },
  { wall = { 0.9, 0.9 }, sides = { 1, 3, 0 }, pick = "planter" },
  { wall = { 1.6, 0.42 }, sides = { 2, 1, 3 }, clear = 0.8, pick = "tv_unit" },
}
furniture_rooms.loft_dining = {
  -- a long table: two put end to end, six chairs
  { grid = { 2.9, 2.0 }, from = 1.6, to = 0.4, rows = 1, aisle = { 3.0, 9.0 },
    set = {
      { pick = "dining_table", x = 0.75, z = 0.55 },
      { pick = "dining_table", x = 2.15, z = 0.55 },
      { pick = "dining_chair", x = 0.45, z = 0.0 },
      { pick = "dining_chair", x = 1.45, z = 0.0 },
      { pick = "dining_chair", x = 2.45, z = 0.0 },
      { pick = "dining_chair", x = 0.45, z = 1.95, faces = "wall" },
      { pick = "dining_chair", x = 1.45, z = 1.95, faces = "wall" },
      { pick = "dining_chair", x = 2.45, z = 1.95, faces = "wall" },
    } },
  { wall = { 0.9, 0.9 }, sides = { 0 }, pick = "planter" },
}
furniture_rooms.loft_kitchen = {
  -- an island with stools at it, the run of units on the wall behind
  { counter = "kitchen", wall = { 0, 0.64 }, sides = { 2, 1, 3 }, tall = true, clear = 1.0,
    base = "kitchen_base", sink = "kitchen_sink", hob = "kitchen_hob", tall_unit = "kitchen_tall" },
  { grid = { 2.4, 1.3 }, from = 1.6, to = 1.6, rows = 1, aisle = { 9.0, 9.0 },
    set = {
      { pick = "kitchen_base", x = 0.3, z = 1.25, faces = "wall" },
      { pick = "kitchen_base", x = 0.9, z = 1.25, faces = "wall" },
      { pick = "kitchen_base", x = 1.5, z = 1.25, faces = "wall" },
      { pick = "kitchen_base", x = 2.1, z = 1.25, faces = "wall" },
      { pick = "bar_stool", x = 0.5, z = 0.1 },
      { pick = "bar_stool", x = 1.2, z = 0.1 },
      { pick = "bar_stool", x = 1.9, z = 0.1 },
    } },
}
furniture_rooms.loft_floor = {   -- the open floor between them: a chair by a window, a plant
  { wall = { 0.9, 0.9 }, sides = { 0, 1, 3 }, pick = "planter" },
  { wall = { 0.84, 0.84 }, sides = { 0, 1, 3 }, pick = "lounge_chair" },
}
furniture_rooms.loft_studio = {
  -- somebody's work corner: a desk at the glass, an armchair and its books, a piano
  { wall = { 1.6, 1.6 }, sides = { 0, 1, 3 },
    set = {
      { pick = "desk", x = 0.8 },
      { pick = "monitor", x = 0.8, z = 0.12, y = 0.75 },
      { pick = "office_chair", x = 0.8, z = 1.55, faces = "wall" },
    } },
  { wall = { 1.5, 0.61 }, sides = { 2, 1, 3 }, clear = 0.9, pick = "upright_piano" },
  { grid = { 2.4, 1.6 }, from = 2.2, to = 0.6, rows = 1, aisle = { 9.0, 9.0 },
    set = {
      { pick = "bookcase", x = 0.6, z = 0.0 },
      { pick = "bookcase", x = 1.8, z = 0.0 },
      { pick = "lounge_chair", x = 1.2, z = 0.75 },
    } },
}

-- PREFAB PIECES IN ROOMS (#191, "One catalog"; Glenn, 2026-11-22: "I want to see new prefabs used and integrated").
-- Steps added to the programs above, each naming a prefab piece (furniture_library.lua, "PREFAB PIECES"): a thing
-- with moving parts that a person can use, stood as a prefab where the planner places it. They are added at the
-- END of each program, so everything a room held before is placed first and stands where it stood; a prefab piece
-- takes a wall that is still clear, or is left out of a room with none.
local function also(room, steps)
  for _, step in ipairs(steps) do table.insert(furniture_rooms[room], step) end
end
local ANY = { 1, 3, 2, 0 }
also("kitchen", {
  { wall = { 0.60, 0.66 }, sides = "long", clear = 0.9, pick = "dishwasher" },
  { wall = { 0.34, 0.40 }, sides = ANY, pick = "pedal_bin" },
})
also("flat", {
  { wall = { 0.60, 0.68 }, sides = ANY, clear = 0.8, pick = "washing_machine" },
})
also("bath", {
  { wall = { 0.60, 0.68 }, sides = ANY, clear = 0.6, pick = "washing_machine" },
  { wall = { 0.34, 0.40 }, sides = ANY, pick = "pedal_bin" },
})
also("restroom", {
  { wall = { 0.34, 0.40 }, sides = { 1, 3 }, pick = "pedal_bin" },
})
also("living", {
  { wall = { 0.56, 0.32 }, sides = ANY, tall = true, clear = 0.4, pick = "grandfather_clock" },
  { wall = { 1.50, 0.62 }, sides = ANY, clear = 0.9, min_w = 5.0, pick = "upright_piano" },
})
also("bedroom", {
  { wall = { 0.84, 0.46 }, sides = ANY, clear = 0.6, min_w = 4.2, pick = "toy_chest" },
})
also("copy_room", {
  { wall = { 0.40, 0.32 }, sides = ANY, clear = 0.6, pick = "shredder" },
})
also("meeting", {
  { wall = { 0.82, 0.78 }, sides = { 1, 3 }, clear = 0.8, pick = "flip_chart" },
})
also("waiting", {
  { wall = { 0.40, 0.40 }, sides = { 1, 3, 0 }, clear = 0.6, pick = "ticket_dispenser" },
  { wall = { 1.02, 0.72 }, sides = { 3, 1, 0 }, tall = true, clear = 0.9, pick = "vending_machine" },
})
also("foyer", {
  { wall = { 1.02, 0.72 }, sides = { 3, 1, 2 }, tall = true, clear = 0.9, pick = "vending_machine" },
})
also("hotel_lobby", {
  { wall = { 0.66, 0.66 }, sides = ANY, tall = true, clear = 0.9, pick = "atm" },
  { wall = { 0.64, 1.12 }, sides = ANY, clear = 0.5, pick = "luggage_cart" },
})
also("hotel_room", {
  { wall = { 0.44, 0.44 }, sides = ANY, clear = 0.5, pick = "room_safe" },
})
also("ward", {
  { wall = { 0.52, 0.56 }, sides = ANY, count = { per = 4.0, min = 1, max = 3 }, pick = "iv_stand" },
})
also("exam", {
  { wall = { 0.56, 1.06 }, sides = ANY, pick = "exam_lamp" },
})

-- A CHILD'S ROOM (furniture.cpp: the smaller bedroom of a home with two or more, in about two homes in three). A
-- bunk bed or a single bed, a building at a time, its head to a wall; a desk; the toy shelf and the toy chest; a
-- play mat by the wall opposite; a dollhouse or an easel where there is room. Every piece is a prefab.
furniture_rooms.child_room = {
  { one_of = {
      { wall = { 1.12, 2.0 }, sides = "long", ring_sides = { 1, 3, 0 }, tall = true, pick = "bunk_bed" },
      { wall = { 0.98, 1.84 }, sides = "long", ring_sides = { 1, 3, 0 }, pick = "kids_bed" },
    } },
  { wall = { 0.92, 0.92 }, sides = { 1, 3, 2, 0 }, clear = 0.3, pick = "kids_desk" },
  { wall = { 1.22, 0.34 }, sides = ANY, clear = 0.5, pick = "toy_shelf" },
  { wall = { 0.84, 0.46 }, sides = ANY, clear = 0.5, pick = "toy_chest" },
  { wall = { 2.02, 1.42 }, sides = { 2, 0, 1, 3 }, min_w = 3.0, pick = "play_mat" },
  { wall = { 0.92, 0.48 }, sides = ANY, clear = 0.4, min_w = 3.4, pick = "dollhouse" },
  { wall = { 0.68, 0.52 }, sides = ANY, clear = 0.4, min_w = 3.8, pick = "kids_easel" },
}

-- A BARBER'S (the trade `barber`, trades.lua; the shop's room is furnished by the program named "shop:" and its
-- trade). The till at the back with someone behind it; down the side walls a mirror station each with its chair
-- turned to the mirror; the backwash chair and a dryer; seats to wait on by the window. Every piece but the
-- counter is a prefab (barber_shop.lua).
furniture_rooms["shop:barber"] = {
  { wall = { 1.8, 1.6 }, sides = { 2 }, set = { { pick = "shop_counter", x = 0.9, z = 0.85 } } },
  { wall = { 1.6, 2.0 }, sides = { 1, 3 }, count = { per = 1.9, min = 1, max = 4 }, tall = true,
    set = {
      { pick = "barber_station", x = 0.8 },
      { pick = "barber_chair", x = 0.8, z = 1.95, faces = "wall", fit = { 0.7, 1.1 } },
    } },
  { wall = { 2.52, 0.56 }, sides = { 0, 3, 1 }, clear = 0.6, pick = "barber_waiting_seats" },
  { wall = { 0.62, 1.2 }, sides = { 3, 1, 2 }, clear = 0.5, pick = "backwash_chair" },
  { wall = { 0.56, 0.92 }, sides = ANY, clear = 0.3, pick = "hood_dryer" },
  { wall = { 0.42, 0.38 }, sides = ANY, clear = 0.3, pick = "salon_trolley" },
}

-- A GYM (the trade `gym`): the desk at the back; a mirror down one wall; treadmills and bikes in rows along the
-- side walls; the rower; the weights corner (rack, bench, machine, bag); mats where the room is wide; lockers and
-- a bench to change on. Every piece but the counter is a prefab (gym.lua, lockers.lua).
furniture_rooms["shop:gym"] = {
  { wall = { 1.8, 1.6 }, sides = { 2 }, set = { { pick = "shop_counter", x = 0.9, z = 0.85 } } },
  { wall = { 3.04, 0.24 }, sides = { 1, 3 }, tall = true, clear = 0.8, pick = "mirror_wall" },
  { wall = { 0.9, 1.6 }, sides = { 3, 1 }, count = { per = 1.1, min = 1, max = 4 }, clear = 0.5, pick = "treadmill" },
  { wall = { 0.7, 1.1 }, sides = { 1, 3 }, count = { per = 0.9, min = 1, max = 4 }, clear = 0.5, pick = "exercise_bike" },
  { wall = { 1.9, 0.62 }, sides = { 2, 1, 3 }, clear = 0.9, pick = "dumbbell_rack" },
  { wall = { 2.12, 1.42 }, sides = ANY, clear = 0.5, pick = "bench_press" },
  { wall = { 1.14, 1.32 }, sides = ANY, tall = true, clear = 0.6, pick = "weight_machine" },
  { wall = { 0.6, 2.54 }, sides = ANY, clear = 0.4, min_w = 5.0, pick = "rowing_machine" },
  { wall = { 0.8, 1.1 }, sides = ANY, tall = true, clear = 0.6, pick = "punch_bag" },
  { wall = { 2.84, 1.82 }, sides = ANY, min_w = 6.5, pick = "yoga_mats" },
  { wall = { 1.32, 0.54 }, sides = { 2, 3, 1 }, tall = true, clear = 0.8, pick = "lockers" },
  { wall = { 1.62, 0.46 }, sides = ANY, clear = 0.5, pick = "gym_bench" },
}

-- THE CORNELL HOUSE's rooms (floor_programs.lua `cornell_house`, ADR-0655): the Cornell room's two blocks at the
-- box's own spots (its plan seen from the open front: the tall one back left, turned +17 degrees, the short one
-- front right, turned -17), and the bare rooms round it (nothing in them but the light)
furniture_rooms.cornell_room = {
  { at = { 0.34, 0.63 }, turn = 17.3, pick = "cornell_tall_block" },
  { at = { 0.67, 0.30 }, turn = -17.0, pick = "cornell_short_block" },
}
furniture_rooms.bare_room = {}
