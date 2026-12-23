-- street_props.lua -- the KERB PROPS that are data (ADR-0354; Glenn, 2026-11-06: "if it was a fire hydrant, you might
-- knock a fire hydrant over and maybe it would spray water out").
--
-- Each entry is one kind the street planner places along the kerbs (planStreetFurniture's march, beside the bins,
-- racks and news boxes it already places) and the loader draws, collides and breaks:
--
--   name          what it is (the log, the census)
--   every         metres of kerb between two of them (per side of a link)
--   verge         metres from the kerb line out onto the pavement
--   junction      metres clear of a junction (sightlines)
--   main_only     only along main streets
--   prefab        the prefab it is drawn as (prefabs.lua), a copy in its street cell's batches (#315): with its uses
--                 (a bin's flap), and nothing else new -- its body and its breaking are still the entry's own, below
--   mesh()        the prop at the origin: y = 0 the pavement, +X along the street, +Z from the kerb to the buildings.
--                 The prefab's model is this mesh where the prefab is the kind itself (prop_models.lua street_prop);
--                 none where the prefab's model is a recipe of its own (the bus stops: bus_shelter.lua)
--   at_bus_stops  one at each bus stop instead of every so many metres (min_pavement, min_pavement_regional below)
--   seat_tags     the spot tags of its seats, by name (activities.lua): "transit", a bus stop's bench
--   collider      { half = {x, y, z} }: a box standing on the pavement
--   breaks_at     m/s: a car hitting it this hard knocks it loose (nil: it stops the car, as a tree does)
--   mass          kg once it is loose
--   spray         { effect, rate, up }: what comes out of the stub once it is knocked off (a hydrant's water)
--
-- The planner's own three (litter bin, bike rack, news boxes) move here when the street kit does (#191).

local props = {}

local function at(m, x, y, z) return mesh.translate(m, { x, y, z }) end

-- A FIRE HYDRANT: a red barrel on a flange, a domed bonnet with the operating nut, two hose outlets either side and
-- the pumper outlet to the street, its caps chained on. 0.78 m to the top of the nut.
local function hydrant()
  local red, cap, dark = { 0.72, 0.08, 0.06 }, { 0.93, 0.78, 0.12 }, { 0.22, 0.22, 0.22 }
  local parts = {
    mesh.paint(at(mesh.cylinder(0.15, 0.05), 0, 0.025, 0), dark),        -- the flange, bolted to the pavement
    mesh.paint(at(mesh.cylinder(0.105, 0.52), 0, 0.31, 0), red),         -- the barrel
    mesh.paint(at(mesh.cylinder(0.125, 0.05), 0, 0.10, 0), red),         -- the lower collar
    mesh.paint(at(mesh.cylinder(0.12, 0.05), 0, 0.57, 0), red),          -- the upper collar
    mesh.paint(at(mesh.cone(0.115, 0.14), 0, 0.66, 0), cap),             -- the bonnet
    mesh.paint(at(mesh.cylinder(0.025, 0.06), 0, 0.75, 0), dark),        -- the operating nut
  }
  -- the hose outlets, along the street, and the pumper outlet facing it (-Z)
  for _, sx in ipairs({ -1, 1 }) do
    parts[#parts + 1] = mesh.paint(at(mesh.rotate_z(mesh.cylinder(0.035, 0.12), math.pi * 0.5), sx * 0.15, 0.42, 0), red)
    parts[#parts + 1] = mesh.paint(at(mesh.rotate_z(mesh.cylinder(0.042, 0.03), math.pi * 0.5), sx * 0.215, 0.42, 0), cap)
  end
  parts[#parts + 1] = mesh.paint(at(mesh.rotate_x(mesh.cylinder(0.055, 0.12), math.pi * 0.5), 0, 0.40, -0.15), red)
  parts[#parts + 1] = mesh.paint(at(mesh.rotate_x(mesh.cylinder(0.062, 0.035), math.pi * 0.5), 0, 0.40, -0.215), cap)
  return mesh.merge(parts)
end

props[#props + 1] = {
  name = "hydrant",
  prefab = "hydrant",
  every = 90,
  verge = 0.55,
  junction = 6,
  main_only = false,
  mesh = hydrant,
  collider = { half = { 0.16, 0.39, 0.16 } },
  breaks_at = 2.0,
  mass = 90,   -- kg: cast iron
  spray = { effect = "splash", rate = 260, up = 7.5 },
}

-- A BUS STOP (ADR-0485; covered, ADR-0575): placed at each stop the roads state (`at_bus_stops`: the road file's bus
-- lines, ADR-0481), on the stop's kerb, not marched. Each stop takes the FIRST of these kinds its pavement has room for:
--   min_pavement           the pavement at the stop must be at least this wide (metres)
--   min_pavement_regional  ...or this, at a stop of a regional line (they get the shelter wherever it fits)
-- Both are models of bus_shelter.lua: the covered shelter, or the flag's pole and a bench. The shelter's back is its
-- origin, `verge` out from the kerb, so its open front stands 0.9 m back from the kerb, as the old post did.
-- [~ estimate] room: the shelter 1.45 m deep from 0.9 m out, and a walk of 1.5 m behind it (1.0 m at a regional stop).
props[#props + 1] = {
  name = "bus_shelter",
  prefab = "bus_shelter",
  at_bus_stops = true,
  seat_tags = { "transit" },   -- its bench is for the people waiting there (activities.lua: a bench pick excludes it)
  min_pavement = 3.85,
  min_pavement_regional = 3.35,
  verge = 2.35,
  junction = 0,
  main_only = false,
  -- (no `collider`: what a car meets is the model's own collision shapes -- the front posts, the end panels, the back,
  -- the flag's pole, the bench -- made bodies near the player as any prefab copy's are, so it stops at a post and
  -- the open front lets a person walk in)
  mass = 400,
}
props[#props + 1] = {
  name = "bus_stop",
  prefab = "bus_stop",
  at_bus_stops = true,
  seat_tags = { "transit" },
  verge = 0.9,
  junction = 0,
  main_only = false,
  collider = { half = { 1.25, 0.45, 0.30 } },
  -- (no breaks_at: a car stops at a bus stop's post and bench, as it does at a tree)
  mass = 120,
}

-- WHAT THE PLANNER ALREADY PLACES, as bodies: a car knocks the light pieces loose and stops at the rest
-- Each is drawn as its `prefab` (prefabs.lua), like the kinds above: a bin's flap swings, and so on. The box is the
-- prefab's own size.
props.legacy = {
  bin = { prefab = "litter_bin", collider = { half = { 0.27, 0.52, 0.29 } }, breaks_at = 2.0, mass = 25 },        -- a steel bin, 1.0 m
  bike_rack = { prefab = "bike_rack", collider = { half = { 1.20, 0.42, 0.10 } }, breaks_at = 4.0, mass = 35 },   -- hoops along the kerb
  news_boxes = { prefab = "newspaper_box", collider = { half = { 0.24, 0.60, 0.23 } }, breaks_at = 3.0, mass = 45 },
}
-- how a piece knocked loose leaves (ADR-0355): this share of the knock's speed on along it, and up `up` m/s plus
-- `up_per_speed` for each m/s of the knock
props.knock = { push = 0.6, up = 1.0, up_per_speed = 0.05 }
-- a street tree's trunk (it stops the car) and a lamp post's (so does it)
props.tree_trunk = { radius = 0.16, height = 2.6 }

-- HOW MANY TREES THE CITY HAS, AND HOW BIG (Glenn, 2026-12-22: "not all of the streets need to be heavily lined with
-- trees ... wider streets could have trees. For residentials and close buildings we could have narrower or smaller
-- trees"). A street's character still picks its planting (an avenue, a mix, none); this thins it by the street's width.
--   wide_from   a street whose carriageway is this many metres across is a wide one
--   bare        the share of streets left with no trees (on top of those whose character has none)
--   spacing     times the distance between two trees
--   crown       the furthest a tree reaches from its trunk, metres: a wider one is planted younger and smaller
--   kinds       what may grow there; any other kind becomes one of `instead`
--   models      each kind's recipe (tree_recipes.lua) and the age planted: "street" is a tree of ten or fifteen years,
--               small and full, its leaves faked with cards (a few thousand triangles)
--   trees       what grows in the gardens and in the parks, the same way
props.street_trees = {
  wide_from = 15,
  wide = { bare = 0.25, spacing = 1.4, crown = 3.8,
           kinds = { "oak", "maple", "beech", "river_birch", "sakura", "magnolia", "royal_palm", "coconut_palm", "pine", "spruce", "birch" },
           instead = { "oak" } },
  narrow = { bare = 0.55, spacing = 1.7, crown = 2.3,
             kinds = { "oak", "maple", "beech", "river_birch", "sakura", "magnolia", "pine", "spruce", "birch" },
             instead = { "sakura", "maple", "magnolia", "river_birch" } },
  models = {
    oak = { "oak", "street" }, maple = { "maple", "street" }, beech = { "beech", "street" }, birch = { "birch", "street" },
    river_birch = { "river_birch", "street" }, sakura = { "sakura", "street" }, magnolia = { "magnolia", "street" },
    spruce = { "spruce", "young" }, pine = { "pine" }, royal_palm = { "royal_palm" }, coconut_palm = { "coconut_palm" },
  },
  -- the gardens and courts round the buildings
  yard = { keep = 0.6, crown = 2.8,
           trees = { { "oak", "street" }, { "maple", "street" }, { "sakura", "street" }, { "magnolia", "street" }, { "birch", "street" } } },
  park = { crown = 5.5,
           trees = { { "oak", "young" }, { "oak", "mature" }, { "maple" }, { "sakura", "mature" }, { "birch" }, { "beech", "young" } } },
}
props.lamp_post = { radius = 0.09, height = 4.4 }

return props
