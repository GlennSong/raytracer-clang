-- RIG TABLES: how each KIND of thing moves (#191, model step 4).
--
-- A rig table lists a kind's joints: each one's name, what it hangs under, how it moves (turn or slide), about which
-- axis, and between which limits. A recipe applies the table to its model and gives only what is its own: where each
-- joint is, and any limit that differs. So every car has a `door_front_l` that opens the same way, and one script drives
-- them all. (Glenn, 2026-11-19: one rig table per kind.)
--
--   local rigs = require "rigs"
--   local joint = rigs.apply(car, "car", {
--     door_front_l = { pos = { 0.78, 0.4, 0.55 } },             -- the hinge line
--     susp_front_l = { pos = { 0.8, 0.33, 1.3 } },              -- steer_front_l and spin_front_l follow, at the same place
--     hood    = { pos = { 0, 0.85, 0.9 }, max = 55 },      -- this car's hood opens less far
--   })
--   joint.spin_front_l:use(tire)                                -- a joint is a node: hang meshes and pieces on it
--
-- The rules a table follows:
--   * Axes are in the model's own space as the model is built: +x is the left side, +y up, +z the front.
--   * THE SAME VALUE MEANS THE SAME ACTION ON BOTH SIDES. "door open 40" opens a left or a right door, so the two
--     hinge axes point opposite ways. "steer 20" swings both front wheels the same way, so their axes agree.
--   * MOTION SITS ABOVE ANY FLIP. A right-hand tire is the left one turned half a turn; that turn goes on the piece
--     under `spin_front_r`, never on the joint, or the same spin would roll the two sides opposite ways.
--   * Turn limits are degrees, slide limits metres, and 0 (the joint as placed) lies between them. A turn with no
--     limits has no end.
--
-- Joint names are the ones the car kit and the game already use for a car's panels (vehicle_kit.lua: door_front_l,
-- door_rear_r, hood, trunk, hatch, tailgate), carried on to the wheels (susp_front_l, steer_front_l, spin_front_l).
--
-- A joint a recipe gives no place for is left out (a two-door car has no rear doors), and a joint under it goes with
-- it. A place for a name the table lacks is an error.

local rigs = {}

rigs.kinds = {
  car = {
    -- doors: hinged at the front edge, opening outward
    { name = "door_front_l", motion = { turn = { 0, -1, 0 }, min = 0, max = 70 } },
    { name = "door_front_r", motion = { turn = { 0, 1, 0 }, min = 0, max = 70 } },
    { name = "door_rear_l", motion = { turn = { 0, -1, 0 }, min = 0, max = 65 } },
    { name = "door_rear_r", motion = { turn = { 0, 1, 0 }, min = 0, max = 65 } },
    -- lids: the hood hinged at its rear edge, the trunk at its front edge, both lifting
    { name = "hood", motion = { turn = { -1, 0, 0 }, min = 0, max = 60 } },
    { name = "trunk", motion = { turn = { 1, 0, 0 }, min = 0, max = 80 } },
    { name = "hatch", motion = { turn = { 1, 0, 0 }, min = 0, max = 80 } },
    -- a pickup's tailgate: on its foot, the top dropping back to lie flat
    { name = "tailgate", motion = { turn = { -1, 0, 0 }, min = 0, max = 90 } },
    -- a wheel: the suspension slides, the steering turns under it (fronts only), the spin turns under that.
    -- Positive steer swings the front of the wheel toward +x (left). Positive spin rolls the car forward.
    { name = "susp_front_l", motion = { slide = { 0, 1, 0 }, min = -0.10, max = 0.08 } },
    { name = "steer_front_l", parent = "susp_front_l", motion = { turn = { 0, 1, 0 }, min = -35, max = 35 } },
    { name = "spin_front_l", parent = "steer_front_l", motion = { turn = { 1, 0, 0 } } },
    { name = "susp_front_r", motion = { slide = { 0, 1, 0 }, min = -0.10, max = 0.08 } },
    { name = "steer_front_r", parent = "susp_front_r", motion = { turn = { 0, 1, 0 }, min = -35, max = 35 } },
    { name = "spin_front_r", parent = "steer_front_r", motion = { turn = { 1, 0, 0 } } },
    { name = "susp_rear_l", motion = { slide = { 0, 1, 0 }, min = -0.10, max = 0.08 } },
    { name = "spin_rear_l", parent = "susp_rear_l", motion = { turn = { 1, 0, 0 } } },
    { name = "susp_rear_r", motion = { slide = { 0, 1, 0 }, min = -0.10, max = 0.08 } },
    { name = "spin_rear_r", parent = "susp_rear_r", motion = { turn = { 1, 0, 0 } } },
  },

  -- A PERSON (#407, ADR-0684): the standard humanoid every character in the engine is mapped onto when it loads, so
  -- the walk, IK, ragdolls and the crowd pass ask for a joint by this name, never by a file's own. Parent-first.
  -- `need = true`: a character without it is refused (the rest are optional: the low-poly kit has no upper_chest; a
  -- joint whose parent a character lacks hangs from the nearest one it has). How each source tool names these joints
  -- is `rigs.sources.humanoid` below. Ball joints: no motion limits yet (the ragdolls' come with #407 step 1f).
  humanoid = {
    { name = "hips", need = true },
    { name = "spine", parent = "hips", need = true },
    { name = "chest", parent = "spine", need = true },
    { name = "upper_chest", parent = "chest" },
    { name = "neck", parent = "upper_chest", need = true },
    { name = "head", parent = "neck", need = true },
    { name = "shoulder.L", parent = "upper_chest" },
    { name = "upper_arm.L", parent = "shoulder.L", need = true },
    { name = "forearm.L", parent = "upper_arm.L", need = true },
    { name = "hand.L", parent = "forearm.L", need = true },
    { name = "shoulder.R", parent = "upper_chest" },
    { name = "upper_arm.R", parent = "shoulder.R", need = true },
    { name = "forearm.R", parent = "upper_arm.R", need = true },
    { name = "hand.R", parent = "forearm.R", need = true },
    { name = "thigh.L", parent = "hips", need = true },
    { name = "shin.L", parent = "thigh.L", need = true },
    { name = "foot.L", parent = "shin.L", need = true },
    { name = "toe.L", parent = "foot.L" },
    { name = "thigh.R", parent = "hips", need = true },
    { name = "shin.R", parent = "thigh.R", need = true },
    { name = "foot.R", parent = "shin.R", need = true },
    { name = "toe.R", parent = "foot.R" },
  },

  crane = {
    -- the cab turns on the mast without end; the boom lifts from level; the hook line runs out below the boom's tip.
    -- (The line runs along the boom's own "down", so it leans with the boom. A line that hangs plumb and swings
    -- needs a real joint: #311.)
    { name = "cabin", motion = { turn = { 0, 1, 0 } } },
    { name = "boom", parent = "cabin", motion = { turn = { -1, 0, 0 }, min = 0, max = 75 } },
    { name = "hook", parent = "boom", motion = { slide = { 0, -1, 0 }, min = 0, max = 6 } },
  },
}

-- WHAT OTHER TOOLS CALL A KIND'S JOINTS: sources[kind][family] = { joint = that family's name, ... }, with `prefix` put
-- in front of every name. A family that names nothing uses the joint names themselves. A joint a family leaves out
-- it does not have. A new source tool is a new table here.
rigs.sources = {
  humanoid = {
    -- ours: the joint names themselves (the low-poly kit, assets/characters/lowpoly)
    ours = {},

    -- Blender Rigify's deform bones (DEF-); its split twist bones (DEF-upper_arm.L.001) fold into their parent
    rigify = {
      prefix = "DEF-",
      hips = "spine", spine = "spine.001", chest = "spine.002", upper_chest = "spine.003",
      neck = "spine.004", head = "spine.006",
      ["shoulder.L"] = "shoulder.L", ["upper_arm.L"] = "upper_arm.L", ["forearm.L"] = "forearm.L", ["hand.L"] = "hand.L",
      ["shoulder.R"] = "shoulder.R", ["upper_arm.R"] = "upper_arm.R", ["forearm.R"] = "forearm.R", ["hand.R"] = "hand.R",
      ["thigh.L"] = "thigh.L", ["shin.L"] = "shin.L", ["foot.L"] = "foot.L", ["toe.L"] = "toe.L",
      ["thigh.R"] = "thigh.R", ["shin.R"] = "shin.R", ["foot.R"] = "foot.R", ["toe.R"] = "toe.R",
    },

    -- Mixamo (Catherine): mixamorig:Hips ...
    mixamo = {
      prefix = "mixamorig:",
      hips = "Hips", spine = "Spine", chest = "Spine1", upper_chest = "Spine2", neck = "Neck", head = "Head",
      ["shoulder.L"] = "LeftShoulder", ["upper_arm.L"] = "LeftArm", ["forearm.L"] = "LeftForeArm", ["hand.L"] = "LeftHand",
      ["shoulder.R"] = "RightShoulder", ["upper_arm.R"] = "RightArm", ["forearm.R"] = "RightForeArm", ["hand.R"] = "RightHand",
      ["thigh.L"] = "LeftUpLeg", ["shin.L"] = "LeftLeg", ["foot.L"] = "LeftFoot", ["toe.L"] = "LeftToeBase",
      ["thigh.R"] = "RightUpLeg", ["shin.R"] = "RightLeg", ["foot.R"] = "RightFoot", ["toe.R"] = "RightToeBase",
    },
  },
}

-- A PERSON'S HANDS AND FACE (ADR-0822), added to the humanoid above. With them it has the 109 bones that Catherine and
-- Natsumi share (~/Blender/pipeline/skeleton). Each joint is in a set: "body", "hands" or "face". What only one character
-- has (hair, a skirt) is in its own character.lua. None of these is needed: the low-poly people have only a body.
do
  local person, mixamo = rigs.kinds.humanoid, rigs.sources.humanoid.mixamo
  for _, joint in ipairs(person) do joint.set = "body" end
  local function add(set, name, parent, theirs)
    person[#person + 1] = { name = name, parent = parent, set = set }
    mixamo[name] = theirs
  end
  local sides = { L = "Left", R = "Right" }

  add("body", "head_top", "head", "HeadTop_End")
  for _, s in ipairs { "L", "R" } do
    local Side = sides[s]
    add("body", "toe_end." .. s, "toe." .. s, Side .. "Toe_End")
    add("body", "forearm_twist." .. s, "forearm." .. s, Side .. "ForeArmTwist")   -- halfway down it; follows the hand's turn

    for _, finger in ipairs { "thumb", "index", "middle", "ring", "pinky" } do    -- 1 at the palm, 4 at the tip
      local Finger = finger:sub(1, 1):upper() .. finger:sub(2)
      for k = 1, 4 do
        local under = k == 1 and "hand." .. s or finger .. "_" .. (k - 1) .. "." .. s
        add("hands", finger .. "_" .. k .. "." .. s, under, Side .. "Hand" .. Finger .. k)
      end
    end
  end

  add("face", "jaw", "head", "Jaw")
  add("face", "chin", "jaw", "Chin")
  add("face", "teeth_low", "jaw", "TeethBot")
  add("face", "teeth_up", "head", "TeethTop")
  add("face", "tongue_1", "jaw", "Tongue_1")
  add("face", "tongue_2", "tongue_1", "Tongue_2")
  add("face", "lip_low", "jaw", "LipBot")
  add("face", "lip_up", "head", "LipTop")
  for _, s in ipairs { "L", "R" } do
    local Side = sides[s]
    add("face", "lip_low." .. s, "jaw", Side .. "LipBot_01")
    add("face", "lip_up." .. s, "head", Side .. "LipTop_01")
    add("face", "lip_corner." .. s, "head", Side .. "LipCorner")
    add("face", "cheek_smile." .. s, "head", Side .. "CheekSmile")
    add("face", "cheek." .. s, "head", Side .. "Cheek")
    add("face", "eye." .. s, "head", Side .. "Eye")
    add("face", "lid_in." .. s, "head", Side .. "LidIn")
    add("face", "lid_out." .. s, "head", Side .. "LidOut")
    for k = 1, 3 do                                                               -- from the nose outward
      add("face", "brow_" .. k .. "." .. s, "head", Side .. "Brow_0" .. k)
      add("face", "lid_up_" .. k .. "." .. s, "head", Side .. "LidTop_0" .. k)
      add("face", "lid_low_" .. k .. "." .. s, "head", Side .. "LidBot_0" .. k)
    end
  end
end

-- A MOVEMENT MADE FOR ONE BODY, ON ANOTHER (ADR-0824, src/engine/anim/fit.h). Turns are copied joint by joint, measured from
-- the pose each body was modelled in.
rigs.fits = {
  humanoid = {
    -- One body is modelled with its arms straight out, another with them hanging. Each of these is first turned to point
    -- the way the other body's does, at the joint named; the hand goes with it. Not the legs: both stand on their feet.
    line_up = {
      ["upper_arm.L"] = "forearm.L", ["forearm.L"] = "hand.L",
      ["upper_arm.R"] = "forearm.R", ["forearm.R"] = "hand.R",
    },
    -- How far things slide (the hips over the floor, a lip over the teeth) goes by size: for each set, the joints it is
    -- measured along. The joints of a set not named here never slide.
    sizes = {
      body = { "thigh.L", "shin.L", "foot.L" },
      face = { "eye.L", "eye.R" },
    },
    -- Where a hand can rest, so that one on a hip lands on the other body's hip (ADR-0825): the skin of `of`, rolled round
    -- the line between two joints (no `to`: up to the top of that skin). `begins` and `ends`: how much of the line, 1 being
    -- all of it; the trunk's begins below the hips, for the seat.
    skin = {
      { of = { "hips", "spine", "chest", "upper_chest", "neck", "shoulder.L", "shoulder.R" }, from = "hips", to = "neck", begins = -0.4, ends = 1.1 },
      { of = { "head" }, from = "head", begins = 0, ends = 1 },
      { of = { "thigh.L" }, from = "thigh.L", to = "shin.L", begins = 0, ends = 1 },
      { of = { "thigh.R" }, from = "thigh.R", to = "shin.R", begins = 0, ends = 1 },
    },
  },
}

-- ARMS AND LEGS (ADR-0825, src/engine/anim/limbs.h): which three joints make one, and how far its elbow or knee folds, in
-- degrees from straight. Below 0 is past straight: people's elbows go there a little, and Catherine's do in her dance.
rigs.limbs = {
  humanoid = {
    { upper = "upper_arm.L", lower = "forearm.L", ["end"] = "hand.L", least = -20, most = 168 },
    { upper = "upper_arm.R", lower = "forearm.R", ["end"] = "hand.R", least = -20, most = 168 },
    { upper = "thigh.L", lower = "shin.L", ["end"] = "foot.L", least = -2, most = 155, leg = true },
    { upper = "thigh.R", lower = "shin.R", ["end"] = "foot.R", least = -2, most = 155, leg = true },
    -- Standing on uneven ground. Lengths are shares of the leg, from the hip to the ground.
    stance = {
      ankle = 30,       -- the steepest slope a foot lies flat on (degrees)
      drop = 0.35,      -- the furthest the hips come down for a lower foot
      step = 0.45,      -- the highest ground a foot is put up on
      lifted = 0.12,    -- a foot this far off the ground is in the air: it no longer lies along the ground
      touches = 0.02,   -- a point of its sole this near the ground is on it, and counts for its balance (ADR-0832)
      leans = 0.5,      -- how near the edge of its footprint a movement can lean by itself: 0 the middle, 1 the edge
      settle = 14,      -- how quickly it follows ground that changes under it (a second: two thirds of the way in 1/14 s)
      hold = 0.35,      -- how long a hand takes to a thing it holds, and back (s)
    },
  },
}

-- THE BODY AS SOLID PIECES (ADR-0826, ADR-0827, src/engine/anim/solid_body.h): what hair and skirts lie on, and what falls when
-- the character does. A piece is the skin that goes with `joint`, and with what hangs from that (fingers, a jaw) up to the next
-- piece. It hangs from the nearest piece above it; where the body lacks the joint, its weight goes to that piece.
--   weight   its share of the whole body's. The whole weighs `build` kilograms for each square metre of the height squared.
--   middle   which way it points in the middle of its range, in the body as modelled (+x its left, +y up, +z ahead); not
--            given: as it was modelled.
--   ahead, aside   how far it swings from there, either way (degrees): forward and back, and sideways; for an arm held out
--            sideways, forward and back, and up and down. How far an elbow or a knee folds is in rigs.limbs, not here.
--   round    how far it turns about its own length, either way (degrees)
--   stiff    what it takes to move the joint when the body is limp (N m)
--   strong   the most its muscles pull with (N m)
--   bare     hair and skirts do not meet it. The head: hair is held to it, and lies on it as styled.
-- The shares are a person's as measured (Winter's table, see CREDITS.md), the trunk's divided by hand among its pieces. The
-- ranges are a supple person's, by hand. So are the strengths: a fit adult's at that joint, roughly.
--
-- MUSCLES (ADR-0828): how the body does a movement by its own strength.
--   quick    how readily it answers: a muscle is a spring that would swing this many times a second
--   legs     how hard the legs hold up the hips while a foot is on the ground, in times the body's own weight
--   upright  ...and how hard they keep them from tipping over (N m)
--   What brings it back when something knocks it off its movement has to come through its feet (ADR-0833):
--   rights   how readily they press its weight back to where it should be: that much of the way a second, or as much as feet in
--            that place can
--   grips    how well its soles hold against turning round on the ground: friction. Feet apart hold better than together
--   late     how long it takes to feel that it is off balance (s)
--   reach    how far its hips can drop below where the movement has them, in lengths of its leg, and the legs still hold them.
--            Further, and it has lost its footing: it falls (falls.lua)
--   back     how long it takes from where its muscles had it back to the movement itself (s)
--   shaken   something knocked it off its movement: it sways, and rights itself.
--            off     from how far off that is (m sideways, on average over its weight)
--            quick   how readily its muscles answer then, but for its legs: a limb that was hit eases back
--            settle  how long it takes to be firm again, once it is back (s)
--   step     its weight is heading off its feet: it puts a foot where it can catch it, and goes on from there (ADR-0830). If no
--            number of steps would catch it, it falls. Lengths in lengths of its leg.
--            from    the shortest step worth taking
--            most    how far one step goes; further, and it takes another
--            over    how long each foot takes (s)
--            lift    how high it goes
--            round   twisted further than this over its feet, it steps round (degrees)
--   bumped   somebody walks into it (ADR-0830). They are taken to weigh what it does
--            share   how much it gets of the blow of two such bodies that meet and go on together. Whoever walks gives way too, and
--                    keeps on pushing for as long as they touch. (At the player's walk they step aside, at a run a few fall)
--            least   slower than this, they only touch (m/s)
--            again   somebody who keeps on walking pushes again after this long (s)
do
  local pieces = {
    { joint = "hips", weight = 0.142 },
    { joint = "spine", weight = 0.12, ahead = 25, aside = 18, round = 15, stiff = 15, strong = 300 },
    { joint = "chest", weight = 0.105, ahead = 20, aside = 18, round = 15, stiff = 15, strong = 250 },
    { joint = "upper_chest", weight = 0.11, ahead = 20, aside = 18, round = 15, stiff = 15, strong = 200 },
    { joint = "neck", weight = 0.012, ahead = 35, aside = 25, round = 35, stiff = 3, strong = 40 },
    { joint = "head", weight = 0.069, ahead = 35, aside = 30, round = 40, stiff = 3, strong = 30, bare = true },
  }
  for _, s in ipairs { "L", "R" } do
    local out = s == "L" and 1 or -1
    local function add(piece)
      piece.joint = piece.joint .. "." .. s
      if piece.middle then piece.middle[1] = out * piece.middle[1] end
      pieces[#pieces + 1] = piece
    end
    add { joint = "shoulder", weight = 0.01, ahead = 30, aside = 35, round = 30, stiff = 5, strong = 120 }
    add { joint = "upper_arm", weight = 0.028, middle = { 0.75, -0.2, 0.6 }, ahead = 105, aside = 105, round = 95, stiff = 2, strong = 90 }
    add { joint = "forearm", weight = 0.016, aside = 8, round = 95, stiff = 1, strong = 60 }
    add { joint = "hand", weight = 0.006, ahead = 40, aside = 80, round = 30, stiff = 0.3, strong = 12 }
    add { joint = "thigh", weight = 0.1, middle = { 0.12, -0.7, 0.7 }, ahead = 80, aside = 45, round = 50, stiff = 6, strong = 250 }
    add { joint = "shin", weight = 0.0465, aside = 10, round = 35, stiff = 4, strong = 200 }
    -- (a foot flat on the ground points 35 degrees down from the ankle to the ball; from there it goes 20 up and 50 down. From a
    -- foot as modelled in heels, which points down already, the same range would let it fold back under)
    add { joint = "foot", weight = 0.0145, middle = { 0, -0.77, 0.64 }, ahead = 35, aside = 25, round = 25, stiff = 1.5, strong = 120 }
  end
  rigs.solids = { humanoid = {
    build = 21, pieces = pieces,
    muscles = { quick = 10, legs = 5, upright = 300, rights = 3, grips = 0.9, late = 0.1, reach = 0.4, back = 0.3,
                shaken = { off = 0.02, quick = 2.5, settle = 0.8 },
                step = { from = 0.1, most = 0.9, over = 0.28, lift = 0.09, round = 30, opens = 70 },
                bumped = { share = 0.09, least = 0.5, again = 0.6 } },
  } }
end

-- Put a kind's joints on a model. `places` gives each joint the recipe has: { pos = {x,y,z} [, turn = {x,y,z}]
-- [, min =, max =] }, in its parent joint's space (a joint whose parent is another joint may be left out of
-- `places` and sits at its parent). Returns the joints by name, each a node of the model.
function rigs.apply(m, kind, places)
  local table_of = rigs.kinds[kind]
  if not table_of then error("rigs: no kind named '" .. tostring(kind) .. "'", 2) end
  local known = {}
  for _, joint in ipairs(table_of) do known[joint.name] = true end
  for name in pairs(places) do
    if not known[name] then error("rigs: the " .. kind .. " rig has no joint named '" .. tostring(name) .. "'", 2) end
  end
  local made = {}
  for _, joint in ipairs(table_of) do      -- the table's order: a parent always comes before what hangs under it
    local place = places[joint.name]
    local under = joint.parent and made[joint.parent]
    if place or under then                 -- given a place, or following a parent that was
      place = place or {}
      local motion = {}
      for k, v in pairs(joint.motion or {}) do motion[k] = v end
      if place.min ~= nil then motion.min = place.min end
      if place.max ~= nil then motion.max = place.max end
      local opts = { pos = place.pos, turn = place.turn, motion = motion }
      made[joint.name] = (under or m):node(joint.name, opts)
    end
  end
  return made
end

return rigs
