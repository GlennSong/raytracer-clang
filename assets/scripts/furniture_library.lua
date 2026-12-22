-- furniture_library.lua -- THE FURNITURE LIBRARY's descriptions (Glenn, 2026-10-01: "tag the furniture for use in
-- different places ... the furniture could have interaction points like sitting"). One entry per kit piece, by its
-- name (furniture.pieces()). Loaded once by the engine (procgen/furniture_library.h); a piece with no entry is
-- scenery.
--
-- PIECE SPACE: x across the piece, y up from the floor, z out from the wall it backs onto. Every seat faces +z.
--   spots  the places a body goes, each {id, at}.
--   verbs  how a body uses them, the FIRST verb the primary (tap E), another the secondary (hold E). Each:
--            verb   "sit" | "lie"
--            spots  the spot ids it takes -- a verb is offered only while all of them are free, so a sofa
--                   seats three, or lets one lie down
--            eye    where the user's eye goes; look the way they face
--            exit   where they stand up, on the floor
--          A piece may list one verb several times (a sofa's three seats): the nearest free one is offered.

local function seat(x, y, z) return { x, y, z } end

furniture_library = {
  office_chair = {
    family = "seating", tags = { "office", "study" },
    spots = { { id = "seat", at = seat(0, 0.52, 0.35) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.24, 0.28 }, look = { 0, -0.08, 1 }, exit = { 0, 0, 1.05 } } },
  },
  dining_chair = {
    family = "seating", tags = { "kitchen", "dining", "living" },
    spots = { { id = "seat", at = seat(0, 0.49, 0.28) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.21, 0.22 }, look = { 0, -0.08, 1 }, exit = { 0, 0, 0.9 } } },
  },
  lounge_chair = {
    family = "seating", tags = { "living", "lobby", "study" },
    spots = { { id = "seat", at = seat(0, 0.45, 0.50) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.09, 0.36 }, look = { 0, -0.05, 1 }, exit = { 0, 0, 1.25 } } },
  },
  sofa = {
    family = "seating", tags = { "living", "lobby" },
    spots = {
      { id = "l", at = seat(-0.62, 0.435, 0.55) },
      { id = "m", at = seat(0.0, 0.435, 0.55) },
      { id = "r", at = seat(0.62, 0.435, 0.55) },
    },
    verbs = {
      { verb = "sit", spots = { "l" }, eye = { -0.62, 1.135, 0.45 }, look = { 0, -0.06, 1 }, exit = { -0.62, 0, 1.35 } },
      { verb = "sit", spots = { "m" }, eye = { 0.0, 1.135, 0.45 }, look = { 0, -0.06, 1 }, exit = { 0.0, 0, 1.35 } },
      { verb = "sit", spots = { "r" }, eye = { 0.62, 1.135, 0.45 }, look = { 0, -0.06, 1 }, exit = { 0.62, 0, 1.35 } },
      -- lying full length, the head on the left arm, looking up and along the sofa
      { verb = "lie", label = "lie down", spots = { "l", "m", "r" }, eye = { -0.78, 0.72, 0.52 }, look = { 1, 1.3, 0 },
        exit = { 0, 0, 1.35 } },
    },
  },
  bed = {
    family = "sleeping", tags = { "bedroom" },
    spots = {
      { id = "bed", at = seat(0, 0.58, 1.06) },
      { id = "edge_l", at = seat(-0.55, 0.58, 1.25) },
      { id = "edge_r", at = seat(0.55, 0.58, 1.25) },
    },
    verbs = {
      -- on the back, the head on the pillows at the headboard, looking up
      { verb = "lie", label = "lie down", spots = { "bed", "edge_l", "edge_r" }, eye = { 0, 0.82, 0.38 },
        look = { 0, 1.6, 1 }, exit = { 1.3, 0, 1.06 } },
      -- sitting on either edge, feet on the floor beside it
      { verb = "sit", label = "sit on the edge", spots = { "edge_l" }, eye = { -0.66, 1.28, 1.25 }, look = { -1, -0.08, 0 },
        exit = { -1.3, 0, 1.25 } },
      { verb = "sit", label = "sit on the edge", spots = { "edge_r" }, eye = { 0.66, 1.28, 1.25 }, look = { 1, -0.08, 0 },
        exit = { 1.3, 0, 1.25 } },
    },
  },
  -- OUTDOOR SEATING (M2): parks, plazas, forecourts, café terraces
  bench = {
    family = "seating", tags = { "outdoor", "public", "park" },
    spots = {
      { id = "l", at = seat(-0.55, 0.47, 0.35) },
      { id = "m", at = seat(0.0, 0.47, 0.35) },
      { id = "r", at = seat(0.55, 0.47, 0.35) },
    },
    verbs = {
      { verb = "sit", spots = { "l" }, eye = { -0.55, 1.17, 0.27 }, look = { 0, -0.05, 1 }, exit = { -0.55, 0, 1.1 } },
      { verb = "sit", spots = { "m" }, eye = { 0.0, 1.17, 0.27 }, look = { 0, -0.05, 1 }, exit = { 0.0, 0, 1.1 } },
      { verb = "sit", spots = { "r" }, eye = { 0.55, 1.17, 0.27 }, look = { 0, -0.05, 1 }, exit = { 0.55, 0, 1.1 } },
      { verb = "lie", label = "lie down", spots = { "l", "m", "r" }, eye = { -0.68, 0.70, 0.33 }, look = { 1, 1.4, 0 },
        exit = { 0, 0, 1.1 } },
    },
  },
  plaza_bench = {
    family = "seating", tags = { "outdoor", "public", "plaza" },
    spots = {
      { id = "l", at = seat(-0.55, 0.46, 0.27) },
      { id = "m", at = seat(0.0, 0.46, 0.27) },
      { id = "r", at = seat(0.55, 0.46, 0.27) },
    },
    verbs = {
      { verb = "sit", spots = { "l" }, eye = { -0.55, 1.16, 0.22 }, look = { 0, -0.05, 1 }, exit = { -0.55, 0, 1.0 } },
      { verb = "sit", spots = { "m" }, eye = { 0.0, 1.16, 0.22 }, look = { 0, -0.05, 1 }, exit = { 0.0, 0, 1.0 } },
      { verb = "sit", spots = { "r" }, eye = { 0.55, 1.16, 0.22 }, look = { 0, -0.05, 1 }, exit = { 0.55, 0, 1.0 } },
      { verb = "lie", label = "lie down", spots = { "l", "m", "r" }, eye = { -0.75, 0.66, 0.27 }, look = { 1, 1.4, 0 },
        exit = { 0, 0, 1.0 } },
    },
  },
  -- A BAR STOOL faces back to its counter (-z: the bar runs place them in front of it, turned out into the room).
  bar_stool = {
    family = "seating", tags = { "bar" },
    spots = { { id = "seat", at = seat(0, 0.80, 0.21) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.50, 0.26 }, look = { 0, -0.10, -1 }, exit = { 0, 0, 0.75 } } },
  },
  -- A BOOTH: two benches facing across the table (its end to the wall, +z the aisle).
  booth = {
    family = "seating", tags = { "bar", "restaurant" },
    spots = {
      { id = "l", at = seat(-0.68, 0.47, 0.75) },
      { id = "r", at = seat(0.68, 0.47, 0.75) },
    },
    verbs = {
      { verb = "sit", spots = { "l" }, eye = { -0.72, 1.15, 0.75 }, look = { 1, -0.10, 0 }, exit = { -0.55, 0, 1.75 } },
      { verb = "sit", spots = { "r" }, eye = { 0.72, 1.15, 0.75 }, look = { -1, -0.10, 0 }, exit = { 0.55, 0, 1.75 } },
    },
  },
  bistro_chair = {
    family = "seating", tags = { "outdoor", "cafe", "kitchen" },
    spots = { { id = "seat", at = seat(0, 0.48, 0.26) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.19, 0.20 }, look = { 0, -0.08, 1 }, exit = { 0, 0, 0.9 } } },
  },
  -- THE BEACH (Glenn, 2026-11-02: "a towel under them and an umbrella. Or lounge chairs -- a new type of chair that
  -- the agents and player can use"): a lounger and a towel to lie on, head at z = 0, feet toward +z (the sea); the
  -- umbrella over them is scenery
  sun_lounger = {
    family = "seating", tags = { "outdoor", "beach" },
    spots = { { id = "bed", at = seat(0, 0.40, 1.05) } },
    verbs = { { verb = "lie", label = "lie down", spots = { "bed" }, eye = { 0, 0.62, 0.28 }, look = { 0, 0.35, 1 },
                exit = { 0.75, 0, 1.0 } } },
  },
  beach_towel = {
    family = "seating", tags = { "outdoor", "beach" },
    spots = { { id = "bed", at = seat(0, 0.03, 0.90) } },
    verbs = { { verb = "lie", label = "lie down", spots = { "bed" }, eye = { 0, 0.20, 0.20 }, look = { 0, 0.4, 1 },
                exit = { 0.70, 0, 0.9 } } },
  },
  beach_umbrella = { family = "scenery", tags = { "outdoor", "beach" } },
  -- SURFACES AND STORAGE (M3): what they hold (anchors: a surface's centre, its footprint, what goods it takes) and
  -- the floor kept free in front of them (clearance: front, side) -- a desk's chair, a wardrobe's doors.
  desk = {
    family = "surface", tags = { "office", "study" },
    clearance = { front = 0.9 },
    anchors = {
      { id = "left", at = { -0.58, 0.745, 0.22 }, w = 0.3, d = 0.3, accepts = { "desk", "plant", "books" }, chance = 0.8 },
      { id = "right", at = { 0.58, 0.745, 0.55 }, w = 0.2, d = 0.2, accepts = { "drink" }, chance = 0.6 },
    },
  },
  nightstand = {
    family = "storage", tags = { "bedroom" },
    anchors = { { id = "top", at = { -0.12, 0.52, 0.18 }, w = 0.18, d = 0.3, accepts = { "books", "drink" }, chance = 0.6 } },
  },
  coffee_table = {
    family = "surface", tags = { "living" },
    clearance = { front = 0.5 },
    anchors = {
      { id = "a", at = { -0.28, 0.415, 0.30 }, w = 0.3, d = 0.3, accepts = { "books", "drink" }, chance = 0.8 },
      { id = "b", at = { 0.28, 0.415, 0.30 }, w = 0.3, d = 0.3, accepts = { "plant", "bowl", "vase" }, chance = 0.7 },
    },
  },
  dining_table = {
    family = "surface", tags = { "kitchen", "dining" },
    anchors = { { id = "centre", at = { 0.0, 0.76, 0.425 }, w = 0.35, d = 0.35, accepts = { "bowl", "vase" }, chance = 0.8 } },
  },
  tv_unit = {
    family = "storage", tags = { "living" },
    clearance = { front = 0.8 },
    anchors = {
      { id = "l", at = { -0.62, 0.51, 0.21 }, w = 0.28, d = 0.3, accepts = { "plant", "books", "vase" }, chance = 0.6 },
      { id = "r", at = { 0.62, 0.51, 0.21 }, w = 0.28, d = 0.3, accepts = { "plant", "books" }, chance = 0.5 },
    },
  },
  kitchen_base = {
    family = "storage", tags = { "kitchen" },
    clearance = { front = 0.9 },
    anchors = { { id = "worktop", at = { 0.0, 0.90, 0.32 }, w = 0.45, d = 0.4, accepts = { "kitchen", "bowl", "plant" }, chance = 0.35 } },
  },
  wardrobe = { family = "storage", tags = { "bedroom", "dorm" }, clearance = { front = 0.7 } },
  kitchen_tall = { family = "storage", tags = { "kitchen" }, clearance = { front = 0.9 } },
  filing_cabinet = { family = "storage", tags = { "office" }, clearance = { front = 0.6 } },
  -- WHAT THE ROOM PROGRAMS PICK BY (furniture_rooms.lua, M3b): every other piece a room holds, its family and tags.
  -- A program asks for "seating tagged office" or "storage tagged bedroom", and the slot's size settles which.
  monitor = { family = "appliance", tags = { "office", "study" } },
  rug = { family = "decor", tags = { "living", "floor" } },
  planter = { family = "decor", tags = { "plant", "office", "lobby" } },
  picture = { family = "decor", tags = { "art" } },
  kitchen_sink = { family = "fixture", tags = { "kitchen" } },
  kitchen_hob = { family = "appliance", tags = { "kitchen" } },
  kitchen_wall = { family = "storage", tags = { "kitchen", "wall" } },
  bathtub = { family = "fixture", tags = { "bathroom" } },
  vanity = { family = "fixture", tags = { "bathroom" } },
  shelving = { family = "storage", tags = { "closet" } },
  -- A MEETING TABLE's six chairs, three a side, each facing the table (Glenn, 2026-10-16: "I can't sit in the
  -- meeting room chairs")
  meeting_table = {
    family = "surface", tags = { "meeting" },
    spots = {
      { id = "n0", at = seat(-0.85, 0.52, 0.35) },
      { id = "n1", at = seat(0.0, 0.52, 0.35) },
      { id = "n2", at = seat(0.85, 0.52, 0.35) },
      { id = "s0", at = seat(-0.85, 0.52, 2.05) },
      { id = "s1", at = seat(0.0, 0.52, 2.05) },
      { id = "s2", at = seat(0.85, 0.52, 2.05) },
    },
    verbs = {
      { verb = "sit", spots = { "n0" }, eye = { -0.85, 1.22, 0.42 }, look = { 0, -0.10, 1 }, exit = { -0.85, 0, -0.45 } },
      { verb = "sit", spots = { "n1" }, eye = { 0.0, 1.22, 0.42 }, look = { 0, -0.10, 1 }, exit = { 0.0, 0, -0.45 } },
      { verb = "sit", spots = { "n2" }, eye = { 0.85, 1.22, 0.42 }, look = { 0, -0.10, 1 }, exit = { 0.85, 0, -0.45 } },
      { verb = "sit", spots = { "s0" }, eye = { -0.85, 1.22, 1.98 }, look = { 0, -0.10, -1 }, exit = { -0.85, 0, 3.00 } },
      { verb = "sit", spots = { "s1" }, eye = { 0.0, 1.22, 1.98 }, look = { 0, -0.10, -1 }, exit = { 0.0, 0, 3.00 } },
      { verb = "sit", spots = { "s2" }, eye = { 0.85, 1.22, 1.98 }, look = { 0, -0.10, -1 }, exit = { 0.85, 0, 3.00 } },
    },
  },
  whiteboard = { family = "fixture", tags = { "meeting", "classroom" } },
  -- A CUBICLE's chair, facing its desk at the back (-z); you walk in at its open front ("I still can't enter the
  -- cubes and sit in the chairs")
  cubicle = {
    family = "surface", tags = { "office", "open_plan" },
    spots = { { id = "seat", at = seat(0, 0.52, 1.2) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.22, 1.12 }, look = { 0, -0.10, -1 }, exit = { 0, 0, 2.7 } } },
  },
  water_cooler = { family = "appliance", tags = { "office", "drink" }, clearance = { front = 0.7 } },
  copier = { family = "appliance", tags = { "office", "print" }, clearance = { front = 0.9 } },
  -- a phone booth's stool, facing its shelf at the back (-z)
  phone_booth = {
    family = "fixture", tags = { "office", "booth" }, clearance = { front = 0.9 },
    spots = { { id = "seat", at = seat(0, 0.69, 0.62) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.38, 0.58 }, look = { 0, -0.10, -1 }, exit = { 0, 0, 1.4 } } },
  },
  -- a department store's fitting room: its bench at the back, under the hook, facing out past the curtain (+z)
  fitting_room = {
    family = "fixture", tags = { "shop", "fitting" }, clearance = { front = 0.9 },
    spots = { { id = "seat", at = seat(0, 0.47, 0.22) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.16, 0.26 }, look = { 0, -0.10, 1 }, exit = { 0, 0, 1.6 } } },
  },
  -- BENCHING's chairs either side of the desks, facing in (a bench for four has no seats at z 4.0: verbOnPiece)
  desk_pod = {
    family = "surface", tags = { "office", "open_plan" },
    spots = {
      { id = "l8", at = seat(-1.15, 0.52, 0.8) },
      { id = "r8", at = seat(1.15, 0.52, 0.8) },
      { id = "l24", at = seat(-1.15, 0.52, 2.4) },
      { id = "r24", at = seat(1.15, 0.52, 2.4) },
      { id = "l40", at = seat(-1.15, 0.52, 4.0) },
      { id = "r40", at = seat(1.15, 0.52, 4.0) },
    },
    verbs = {
      { verb = "sit", spots = { "l8" }, eye = { -1.08, 1.22, 0.8 }, look = { 1, -0.10, 0 }, exit = { -1.85, 0, 0.8 } },
      { verb = "sit", spots = { "r8" }, eye = { 1.08, 1.22, 0.8 }, look = { -1, -0.10, 0 }, exit = { 1.85, 0, 0.8 } },
      { verb = "sit", spots = { "l24" }, eye = { -1.08, 1.22, 2.4 }, look = { 1, -0.10, 0 }, exit = { -1.85, 0, 2.4 } },
      { verb = "sit", spots = { "r24" }, eye = { 1.08, 1.22, 2.4 }, look = { -1, -0.10, 0 }, exit = { 1.85, 0, 2.4 } },
      { verb = "sit", spots = { "l40" }, eye = { -1.08, 1.22, 4.0 }, look = { 1, -0.10, 0 }, exit = { -1.85, 0, 4.0 } },
      { verb = "sit", spots = { "r40" }, eye = { 1.08, 1.22, 4.0 }, look = { -1, -0.10, 0 }, exit = { 1.85, 0, 4.0 } },
    },
  },
  -- THE UNIVERSITY
  single_bed = {
    family = "sleeping", tags = { "dorm", "bedroom_single" },
    spots = {
      { id = "bed", at = seat(0, 0.50, 1.02) },
      { id = "edge", at = seat(0.30, 0.50, 1.20) },
    },
    verbs = {
      { verb = "lie", label = "lie down", spots = { "bed", "edge" }, eye = { 0, 0.74, 0.36 }, look = { 0, 1.6, 1 }, exit = { 0.85, 0, 1.0 } },
      { verb = "sit", spots = { "edge" }, eye = { 0.30, 1.18, 1.10 }, look = { 1, -0.1, 0 }, exit = { 0.85, 0, 1.2 } },
    },
  },
  school_desk = { family = "surface", tags = { "classroom", "study" } },
  school_chair = {
    family = "seating", tags = { "classroom", "study" },
    spots = { { id = "seat", at = seat(0, 0.47, 0.26) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.19, 0.22 }, look = { 0, -0.08, 1 }, exit = { 0, 0, 0.9 } } },
  },
  -- six tip-up seats on the row's riser (rise: the spots climb 0.18 m a tier with the style bits); built below
  lecture_row = { family = "seating", tags = { "lecture" }, rise = 0.18, spots = {}, verbs = {} },
  aisle_step = { family = "fixture", tags = { "lecture", "stair" } },
  -- THE CIVIC HALLS' AND THE HOSPITAL'S SEATS (Glenn, 2026-10-13: "you can't interact with the chairs" -- every piece
  -- added that day was scenery: no entry, no spots). Rows are built in a loop below.
  pew = { family = "seating", tags = { "church", "public" }, spots = {}, verbs = {} },
  waiting_seats = { family = "seating", tags = { "lobby", "public" }, spots = {}, verbs = {} },
  cinema_row = { family = "seating", tags = { "cinema" }, rise = 0.25, spots = {}, verbs = {} },
  jury_box = { family = "seating", tags = { "court" }, spots = {}, verbs = {} },
  judge_bench = {
    family = "seating", tags = { "court" },
    spots = { { id = "chair", at = seat(0, 0.86, 0.55) } },
    verbs = { { verb = "sit", label = "take the bench", spots = { "chair" }, eye = { 0, 1.56, 0.55 }, look = { 0, -0.12, 1 },
                exit = { 2.25, 0, 0.6 } } },   -- (down off the dais, past the witness box's end)
  },
  hospital_bed = {
    family = "sleeping", tags = { "hospital" },
    spots = { { id = "bed", at = seat(0, 0.64, 1.15) }, { id = "edge", at = seat(0.40, 0.64, 1.25) } },
    verbs = {
      { verb = "lie", label = "lie down", spots = { "bed", "edge" }, eye = { 0, 1.02, 0.45 }, look = { 0, 0.35, 1 },
        exit = { 0.95, 0, 1.15 } },
      { verb = "sit", label = "sit on the bed", spots = { "edge" }, eye = { 0.40, 1.34, 1.25 }, look = { 1, -0.1, 0 },
        exit = { 0.95, 0, 1.25 } },
    },
  },
  exam_couch = {
    family = "sleeping", tags = { "hospital" },
    spots = { { id = "couch", at = seat(0, 0.72, 1.10) }, { id = "edge", at = seat(0.25, 0.72, 1.20) } },
    verbs = {
      { verb = "sit", label = "sit on the couch", spots = { "edge" }, eye = { 0.25, 1.42, 1.20 }, look = { 1, -0.1, 0 },
        exit = { 0.75, 0, 1.20 } },
      { verb = "lie", label = "lie down", spots = { "couch", "edge" }, eye = { 0, 1.05, 0.35 }, look = { 0, 0.4, 1 },
        exit = { 0.75, 0, 1.10 } },
    },
  },
  -- the sports field's stand: three tiers of four seats, each its own place to sit (built in a loop, below)
  bleacher = { family = "seating", tags = { "outdoor", "sports" }, spots = {}, verbs = {} },
  -- STAFF PLACES (the people who work there, behind what they serve across; Glenn, 2026-10-09: "Ulu Coffee has the
  -- open sign lit up but nobody is there manning the restaurant"). Family "counter", tag "staff": the occupants plan
  -- puts a place's staff here first and never its customers. Each faces +z, the customer; staff stand at -z.
  shop_counter = {   -- (furniture.cpp sets it 0.85 m off the back wall: the server's aisle)
    family = "counter", tags = { "shop", "staff" },
    spots = { { id = "till", at = { 0.40, 0, -0.42 } }, { id = "side", at = { -0.45, 0, -0.42 } } },
    verbs = {
      { verb = "stand", label = "stand behind the counter", spots = { "till" }, eye = { 0.40, 1.62, -0.42 }, look = { 0, -0.2, 1 }, exit = { 0.40, 0, -0.42 } },
      { verb = "stand", label = "stand behind the counter", spots = { "side" }, eye = { -0.45, 1.62, -0.42 }, look = { 0, -0.2, 1 }, exit = { -0.45, 0, -0.42 } },
    },
  },
  bar_counter = {    -- (the bartender's 0.95 m aisle between it and the back bar)
    family = "counter", tags = { "bar", "staff" },
    spots = { { id = "l", at = { -0.45, 0, -0.45 } }, { id = "r", at = { 0.45, 0, -0.45 } } },
    verbs = {
      { verb = "stand", label = "stand behind the bar", spots = { "l" }, eye = { -0.45, 1.62, -0.45 }, look = { 0, -0.2, 1 }, exit = { -0.45, 0, -0.45 } },
      { verb = "stand", label = "stand behind the bar", spots = { "r" }, eye = { 0.45, 1.62, -0.45 }, look = { 0, -0.2, 1 }, exit = { 0.45, 0, -0.45 } },
    },
  },
  kitchen_pass = {   -- (the cooks' 1.1 m aisle between it and the line)
    family = "counter", tags = { "restaurant", "staff" },
    spots = { { id = "l", at = { -0.6, 0, -0.55 } }, { id = "r", at = { 0.6, 0, -0.55 } } },
    verbs = {
      { verb = "stand", label = "stand at the pass", spots = { "l" }, eye = { -0.6, 1.62, -0.55 }, look = { 0, -0.2, 1 }, exit = { -0.6, 0, -0.55 } },
      { verb = "stand", label = "stand at the pass", spots = { "r" }, eye = { 0.6, 1.62, -0.55 }, look = { 0, -0.2, 1 }, exit = { 0.6, 0, -0.55 } },
    },
  },
  checkout = {       -- the cashier beside the register, facing across the belt (-x)
    family = "counter", tags = { "shop", "staff" },
    spots = { { id = "cashier", at = { 0.80, 0, 2.30 } } },
    verbs = { { verb = "stand", label = "work the till", spots = { "cashier" }, eye = { 0.80, 1.62, 2.30 },
                look = { -1, -0.2, 0 }, exit = { 0.80, 0, 2.30 } } },
  },
  -- the lecturer's place: behind it, between it and the board, facing the hall
  lectern = {
    family = "fixture", tags = { "lecture" },
    spots = { { id = "stand", at = { 0, 0, -0.32 } } },
    verbs = { { verb = "stand", label = "stand at the lectern", spots = { "stand" }, eye = { 0, 1.62, -0.30 },
                look = { 0, -0.15, 1 }, exit = { 0, 0, -0.75 } } },
  },
  -- three places to stand and work at its front (its drawers' side, +z), facing it
  lab_bench = {
    family = "surface", tags = { "lab" },
    spots = { { id = "l", at = { -0.8, 0, 1.05 } }, { id = "m", at = { 0, 0, 1.05 } }, { id = "r", at = { 0.8, 0, 1.05 } } },
    verbs = {
      { verb = "stand", label = "stand at the bench", spots = { "l" }, eye = { -0.8, 1.62, 1.0 }, look = { 0, -0.45, -1 }, exit = { -0.8, 0, 1.45 } },
      { verb = "stand", label = "stand at the bench", spots = { "m" }, eye = { 0, 1.62, 1.0 }, look = { 0, -0.45, -1 }, exit = { 0, 0, 1.45 } },
      { verb = "stand", label = "stand at the bench", spots = { "r" }, eye = { 0.8, 1.62, 1.0 }, look = { 0, -0.45, -1 }, exit = { 0.8, 0, 1.45 } },
    },
  },
  -- eight chairs, four a side, part of the piece; built below
  reading_table = { family = "surface", tags = { "library" }, spots = {}, verbs = {} },
  bookcase = { family = "storage", tags = { "books", "library" }, variety = 8 },
  -- THE GOODS: small things the dressing pass stands on anchors, by their tags
  desk_lamp = { family = "goods", tags = { "desk", "lamp" } },
  potted_plant = { family = "goods", tags = { "plant" } },
  book_stack = { family = "goods", tags = { "books" } },
  kettle = { family = "goods", tags = { "kitchen" } },
  fruit_bowl = { family = "goods", tags = { "bowl", "kitchen" } },
  vase = { family = "goods", tags = { "vase" } },
  mug = { family = "goods", tags = { "drink" } },
  toilet = {
    family = "fixture", tags = { "bathroom" },
    spots = { { id = "seat", at = seat(0, 0.42, 0.42) } },
    verbs = { { verb = "sit", spots = { "seat" }, eye = { 0, 1.12, 0.36 }, look = { 0, -0.1, 1 }, exit = { 0, 0, 1.05 } } },
  },
}

-- THE LECTURE ROW's seats: six along the row, each its own place to sit, facing the board (+z); you get up into the
-- row's own aisle stair beside it (-x), at the riser's height
do
  local r = furniture_library.lecture_row
  for i = 0, 5 do
    local x = -1.4 + i * 0.56
    local id = "s" .. i
    r.spots[#r.spots + 1] = { id = id, at = { x, 0.48, 0.40 } }
    r.verbs[#r.verbs + 1] = { verb = "sit", spots = { id }, eye = { x, 1.20, 0.36 }, look = { 0, -0.12, 1 },
                             exit = { -1.95, 0, 0.6 } }
  end
end

-- THE PEW: four to a pew, each its own seat, getting out into the gap in front of it; THE WAITING SEATS: four on
-- their beam; THE CINEMA ROW: six on its riser (its tier's rise folded into the placement), out onto the aisle stair
-- at its left like a lecture row; THE JURY BOX: two rows of six, the back row up its step, out at the box's side
do
  local p = furniture_library.pew
  for i = 0, 3 do
    local x, id = -1.05 + i * 0.70, "s" .. i
    p.spots[#p.spots + 1] = { id = id, at = { x, 0.47, 0.42 } }
    p.verbs[#p.verbs + 1] = { verb = "sit", spots = { id }, eye = { x, 1.17, 0.36 }, look = { 0, -0.06, 1 }, exit = { x, 0, 0.92 } }
  end
  local w = furniture_library.waiting_seats
  for i = 0, 3 do
    local x, id = -0.79 + i * 0.527, "s" .. i
    w.spots[#w.spots + 1] = { id = id, at = { x, 0.47, 0.34 } }
    w.verbs[#w.verbs + 1] = { verb = "sit", spots = { id }, eye = { x, 1.17, 0.30 }, look = { 0, -0.05, 1 }, exit = { x, 0, 1.0 } }
  end
  local c = furniture_library.cinema_row
  for i = 0, 5 do
    local x, id = -1.4 + i * 0.56, "s" .. i
    c.spots[#c.spots + 1] = { id = id, at = { x, 0.48, 0.42 } }
    c.verbs[#c.verbs + 1] = { verb = "sit", spots = { id }, eye = { x, 1.16, 0.38 }, look = { 0, -0.04, 1 }, exit = { -1.95, 0, 0.6 } }
  end
  local j = furniture_library.jury_box
  for r = 0, 1 do
    for i = 0, 5 do
      local x, id = -1.45 + i * 0.58, "r" .. r .. "s" .. i
      local y, z = r == 0 and 0.70 or 0.50, r == 0 and 0.55 or 1.45
      j.spots[#j.spots + 1] = { id = id, at = { x, y, z } }
      j.verbs[#j.verbs + 1] = { verb = "sit", spots = { id }, eye = { x, y + 0.70, z - 0.04 }, look = { 0, -0.08, 1 },
                               exit = { 2.2, 0, 1.0 } }
    end
  end
end

-- THE READING TABLE's chairs: four a side at x = -0.9 .. 0.9, the near side (z 0.28) facing +z across the table,
-- the far side (z 1.72) facing back
do
  local r = furniture_library.reading_table
  for side = 0, 1 do
    local z = side == 0 and 0.28 or 1.72
    local f = side == 0 and 1 or -1
    for i = 0, 3 do
      local x = -0.9 + 0.6 * i
      local id = (side == 0 and "n" or "f") .. i
      r.spots[#r.spots + 1] = { id = id, at = { x, 0.49, z } }
      r.verbs[#r.verbs + 1] = { verb = "sit", spots = { id }, eye = { x, 1.20, z + f * 0.06 }, look = { 0, -0.25, f },
                               exit = { x - 0.32, 0, z - f * 0.30 } }
    end
  end
end

-- THE BLEACHER's seats: tier t (0 front), four seats along the plank, each a spot with its own sit verb
do
  local b = furniture_library.bleacher
  for t = 0, 2 do
    local y, z = 0.45 + 0.42 * t, 2.05 - 0.72 * t
    for i = 0, 3 do
      local x = -2.1 + 1.4 * i
      local id = "t" .. t .. "s" .. i
      b.spots[#b.spots + 1] = { id = id, at = { x, y + 0.02, z } }
      b.verbs[#b.verbs + 1] = { verb = "sit", spots = { id }, eye = { x, y + 0.72, z - 0.05 }, look = { 0, -0.1, 1 },
                               exit = { x, 0, 2.9 } }   -- down to the ground in front of the stand
    end
  end
end

-- PREFAB PIECES (#191, "One catalog": the floor planner places prefabs; Glenn, 2026-11-22: "I want to see new
-- prefabs used and integrated"). Each is a line in prefabs.lua of the same name, NOT a kit piece: it has moving
-- parts and things a person can do to it, and where a room program places one a copy of the prefab is stood
-- (BuildingInteriorSystem). Here it is given what the planner needs to place it: `size` (its footprint box: across,
-- up, out from the wall), a family, tags, and the floor kept free in front of it.
--
-- The tags are each piece's own, so no room program that asks by family and tags gets one of these by surprise:
-- a program names the piece (furniture_rooms.lua, "PREFAB PIECES IN ROOMS").
local function prefab(size, family, tags, front)
  return { prefab = true, size = size, family = family, tags = tags, clearance = { front = front or 0.7 } }
end
furniture_library.dishwasher        = prefab({ 0.60, 0.85, 0.66 }, "appliance", { "dishwasher" }, 0.9)
furniture_library.washing_machine   = prefab({ 0.60, 0.85, 0.68 }, "appliance", { "laundry" }, 0.8)
furniture_library.dryer             = prefab({ 0.60, 0.85, 0.68 }, "appliance", { "laundry", "dryer" }, 0.8)
furniture_library.pedal_bin         = prefab({ 0.31, 0.46, 0.39 }, "fixture", { "bin" }, 0.4)
furniture_library.shower            = prefab({ 0.90, 2.11, 0.92 }, "fixture", { "shower" }, 0.7)
furniture_library.grandfather_clock = prefab({ 0.52, 2.07, 0.31 }, "decor", { "clock" }, 0.4)
furniture_library.upright_piano     = prefab({ 1.49, 1.22, 0.61 }, "decor", { "piano" }, 0.9)
furniture_library.rocking_chair     = prefab({ 0.62, 1.13, 1.25 }, "seating", { "rocking" }, 0.3)
furniture_library.toy_chest         = prefab({ 0.82, 0.47, 0.44 }, "storage", { "toys" }, 0.6)
furniture_library.shredder          = prefab({ 0.38, 0.92, 0.31 }, "appliance", { "shredder" }, 0.6)
furniture_library.server_rack       = prefab({ 0.60, 2.00, 0.93 }, "appliance", { "server" }, 1.0)
furniture_library.flip_chart        = prefab({ 0.80, 1.86, 0.77 }, "decor", { "flip_chart" }, 0.8)
furniture_library.ticket_dispenser  = prefab({ 0.36, 1.50, 0.36 }, "fixture", { "queue" }, 0.6)
furniture_library.vending_machine   = prefab({ 1.00, 1.83, 0.70 }, "appliance", { "vending" }, 0.9)
furniture_library.atm               = prefab({ 0.64, 1.64, 0.65 }, "appliance", { "atm" }, 0.9)
furniture_library.luggage_cart      = prefab({ 0.60, 1.74, 1.10 }, "decor", { "luggage" }, 0.5)
furniture_library.room_safe         = prefab({ 0.42, 0.30, 0.43 }, "storage", { "safe" }, 0.5)
furniture_library.iv_stand          = prefab({ 0.50, 1.70, 0.55 }, "fixture", { "drip" }, 0.2)
furniture_library.exam_lamp         = prefab({ 0.54, 1.81, 1.04 }, "fixture", { "exam_lamp" }, 0.3)

-- THE CORNELL HOUSE's blocks (cornell_block.lua, ADR-0655), which its Cornell room stands at their spots
furniture_library.cornell_tall_block  = prefab({ 1.65, 3.30, 1.65 }, "decor", { "cornell" }, 0.3)
furniture_library.cornell_short_block = prefab({ 1.65, 1.65, 1.65 }, "decor", { "cornell" }, 0.3)

-- A CHILD'S ROOM's pieces (kids_room.lua), which the `child_room` program places (furniture_rooms.lua)
furniture_library.kids_bed   = prefab({ 0.96, 0.75, 1.80 }, "sleeping", { "child" }, 0.5)
furniture_library.bunk_bed   = prefab({ 1.10, 1.75, 1.97 }, "sleeping", { "child", "bunk" }, 0.6)
furniture_library.kids_desk  = prefab({ 0.90, 1.25, 0.90 }, "surface", { "child" }, 0.4)
furniture_library.toy_shelf  = prefab({ 1.20, 0.80, 0.32 }, "storage", { "child", "toys" }, 0.6)
furniture_library.play_mat   = prefab({ 2.00, 0.07, 1.40 }, "decor", { "child" }, 0.0)
furniture_library.dollhouse  = prefab({ 0.90, 1.02, 0.46 }, "decor", { "child", "toys" }, 0.5)
furniture_library.kids_easel = prefab({ 0.66, 1.20, 0.50 }, "decor", { "child" }, 0.4)

-- A BARBER'S and A GYM's pieces (barber_shop.lua, gym.lua), which the trades' own programs place ("shop:barber",
-- "shop:gym", furniture_rooms.lua)
furniture_library.barber_chair   = prefab({ 0.64, 1.49, 1.04 }, "seating", { "barber" }, 0.4)
furniture_library.barber_station = prefab({ 1.10, 2.20, 0.48 }, "storage", { "barber" }, 0.9)
furniture_library.backwash_chair = prefab({ 0.60, 1.06, 1.18 }, "seating", { "barber" }, 0.6)
furniture_library.hood_dryer     = prefab({ 0.54, 1.72, 0.90 }, "decor", { "barber" }, 0.4)
furniture_library.salon_trolley  = prefab({ 0.40, 0.89, 0.36 }, "storage", { "barber" }, 0.3)
furniture_library.barber_waiting_seats = prefab({ 2.50, 0.99, 0.54 }, "seating", { "barber", "waiting" }, 0.7)
furniture_library.treadmill      = prefab({ 0.74, 1.32, 1.55 }, "gym", { "cardio" }, 0.6)
furniture_library.exercise_bike  = prefab({ 0.50, 1.16, 1.04 }, "gym", { "cardio" }, 0.5)
furniture_library.rowing_machine = prefab({ 0.50, 0.87, 2.52 }, "gym", { "cardio" }, 0.5)
furniture_library.weight_machine = prefab({ 1.12, 2.75, 1.30 }, "gym", { "weights" }, 0.7)
furniture_library.punch_bag      = prefab({ 0.76, 2.24, 1.06 }, "gym", { "weights" }, 0.7)
furniture_library.dumbbell_rack  = prefab({ 1.88, 0.93, 0.60 }, "gym", { "weights" }, 0.9)
furniture_library.bench_press    = prefab({ 2.10, 1.28, 1.40 }, "gym", { "weights" }, 0.6)
furniture_library.yoga_mats      = prefab({ 2.82, 0.64, 1.80 }, "gym", { "floor" }, 0.2)
furniture_library.mirror_wall    = prefab({ 3.02, 2.04, 0.22 }, "decor", { "gym" }, 0.6)
furniture_library.gym_bench      = prefab({ 1.60, 0.46, 0.44 }, "seating", { "gym" }, 0.5)
furniture_library.lockers        = prefab({ 1.30, 1.91, 0.52 }, "storage", { "gym" }, 0.8)
