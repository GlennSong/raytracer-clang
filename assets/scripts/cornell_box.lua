-- THE CORNELL BOX as a room you can walk into (ADR-0652; Glenn, 2026-12-07: "Could we make a cornell box setup as a
-- room with interior objects?"). The test scene of global illumination since Goral et al. 1984, at the Cornell
-- Program of Computer Graphics' own measurements (CREDITS.md): a room 5.56 m wide, 5.49 m high and 5.59 m deep, its
-- floor, ceiling and back wall white, the wall on the left (seen from the front) red, on the right green, a square
-- light in the ceiling, a tall block turned 17 degrees one way and a short one turned 17 degrees the other. Matte
-- everywhere, at the reflectances renderers take for it (white 0.73; red 0.63 0.065 0.05; green 0.14 0.45 0.09).
-- What it tests: the walls' colours bled onto the white blocks, ceiling and floor; soft contact shadows and corners.
--
-- The room is a model's own ROOM (model_rooms.h): the marker `room` (role "room", a box) makes it one for the light
-- probes and keeps its lamp to it, and its inside is of materials with `indoor = true`, like a building's rooms. Its
-- outside is a plain grey skin, outdoors. The prefab's line gives the lamp its light (prefabs.lua `cornell_box`).
--
--   front    "door"    a front wall with a doorway 1.2 m wide (the classic look, lit only by its lamp: the doorway
--                      faces away from the sun)
--            "window"  a front wall with a window 2.8 x 2.6 m, its sill 1.6 m up: turned to the sun it lays a patch of
--                      sun on the floor (the sun's bounce test)
--            "open"    no front wall: the box as the paper drew it
--   ceiling  "light"   the light's panel, lit; "plain" none (the room lit by what comes in)
--   short    "block"   the short block; "mirror" a mirror ball in its place (ray-traced reflections of the walls)
--
-- The front faces -z; the model stands on y = 0 at its own origin, the middle of the room's floor. The room's floor
-- is 0.12 m up (on its slab).
local a = params{
  front   = { "door", "window", "open" },
  ceiling = { "light", "plain" },
  short   = { "block", "mirror" },
}

local W, H, D = 5.56, 5.49, 5.59      -- the room inside: across, up, deep
local T, L = 0.2, 0.02                -- the walls' thickness, and the painted lining's inside them
local F = 0.12                        -- the room's floor (on a 0.1 m slab and its 0.02 m lining)
local WHITE, RED, GREEN = { 0.73, 0.73, 0.73 }, { 0.63, 0.065, 0.05 }, { 0.14, 0.45, 0.09 }
local SKIN = { 0.55, 0.55, 0.53 }

local m = model.new()
m:material("cornell_matte", material.new{ roughness = 0.95, metallic = 0.0, indoor = true })
m:material("cornell_mirror", material.new{ roughness = 0.02, metallic = 1.0, indoor = true })
m:material("cornell_light", material.new{ roughness = 0.6, emission = { 12.0, 11.0, 9.6 }, indoor = true })
m:material("skin", material.new{ surface = "concrete", roughness = 0.9, metallic = 0.0 })

local inside, mirror, outside = {}, {}, {}
local function box(list, size, at, color, yaw)
  local b = mesh.box(size)
  if yaw then b = mesh.rotate_y(b, math.rad(yaw)) end
  list[#list + 1] = mesh.paint(mesh.translate(b, at), color)
end
local shapes = 0
local function solid(size, at, yaw)
  shapes = shapes + 1
  m:shape("wall_" .. shapes, { box = size, pos = at, turn = { 0, yaw or 0, 0 }, friction = 0.8 })
end

-- a wall across x from x0 to x1 and up from y0 to y1, `thick` deep about z, with a hole (or none) cut out of it
local function wall_x(list, x0, x1, y0, y1, z, thick, color, hole, collide)
  local pieces = {}
  if not hole then
    pieces[1] = { x0, x1, y0, y1 }
  else
    pieces[#pieces + 1] = { x0, hole[1], y0, y1 }           -- left of it
    pieces[#pieces + 1] = { hole[2], x1, y0, y1 }           -- right of it
    pieces[#pieces + 1] = { hole[1], hole[2], hole[4], y1 } -- over it
    if hole[3] > y0 then pieces[#pieces + 1] = { hole[1], hole[2], y0, hole[3] } end   -- under it (a sill)
  end
  for _, p in ipairs(pieces) do
    local w, h = p[2] - p[1], p[4] - p[3]
    if w > 1e-3 and h > 1e-3 then
      local size, at = { w, h, thick }, { (p[1] + p[2]) / 2, (p[3] + p[4]) / 2, z }
      box(list, size, at, color)
      if collide then solid(size, at) end
    end
  end
end

local top = F + H + L                 -- the lining's top over the room: the roof slab sits on it
-- THE SHELL (outside, grey): the floor slab, the roof, the back and side walls, solid
box(outside, { W + 2 * T, 0.1, D + 2 * T }, { 0, 0.05, 0 }, SKIN)
solid({ W + 2 * T, 0.1, D + 2 * T }, { 0, 0.05, 0 })
box(outside, { W + 2 * T, T, D + 2 * T }, { 0, top + T / 2, 0 }, SKIN)
solid({ W + 2 * T, T, D + 2 * T }, { 0, top + T / 2, 0 })
wall_x(outside, -W / 2 - T, W / 2 + T, 0.1, top, D / 2 + T / 2, T, SKIN, nil, true)
for _, s in ipairs{ -1, 1 } do
  box(outside, { T, top - 0.1, D }, { s * (W / 2 + T / 2), (0.1 + top) / 2, 0 }, SKIN)
  solid({ T, top - 0.1, D }, { s * (W / 2 + T / 2), (0.1 + top) / 2, 0 })
end

-- THE ROOM'S LINING (inside, the Cornell colours): floor, ceiling, back wall white, +x red, -x green
box(inside, { W, L, D }, { 0, F - L / 2, 0 }, WHITE)
box(inside, { W, L, D }, { 0, F + H + L / 2, 0 }, WHITE)
box(inside, { W - 2 * L, H, L }, { 0, F + H / 2, D / 2 - L / 2 }, WHITE)
box(inside, { L, H, D }, { W / 2 - L / 2, F + H / 2, 0 }, RED)
box(inside, { L, H, D }, { -W / 2 + L / 2, F + H / 2, 0 }, GREEN)

-- THE FRONT: a wall with a doorway or a window, or nothing
local hole = nil
if a.front == "door" then hole = { -0.6, 0.6, F, F + 2.4 } end
if a.front == "window" then hole = { -1.4, 1.4, F + 1.6, F + 4.2 } end
if a.front ~= "open" then
  wall_x(outside, -W / 2 - T, W / 2 + T, 0.1, top, -D / 2 - T / 2, T, SKIN, hole, true)
  wall_x(inside, -W / 2 + L, W / 2 - L, F, F + H, -D / 2 + L / 2, L, WHITE, hole, false)
  -- the opening's reveals: the wall's thickness round it, inside colour
  if hole then
    local z, d = -D / 2 - T / 2 + L / 2, T + L
    for _, x in ipairs{ hole[1], hole[2] } do box(inside, { 0.01, hole[4] - hole[3], d }, { x, (hole[3] + hole[4]) / 2, z }, WHITE) end
    box(inside, { hole[2] - hole[1], 0.01, d }, { 0, hole[4], z }, WHITE)
    if hole[3] > F then box(inside, { hole[2] - hole[1], 0.01, d }, { 0, hole[3], z }, WHITE) end
  end
end

-- THE LIGHT: the paper's 1.30 x 1.05 m panel in the middle of the ceiling, and the lamp under it (its light is the
-- prefab line's, a `cornell_panel` in lights.lua)
local lit = {}
if a.ceiling == "light" then box(lit, { 1.30, 0.02, 1.05 }, { 0, F + H - 0.01, 0 }, { 1, 1, 1 }) end
m:marker("lamp", { pos = { 0, F + H - 0.06, 0 }, turn = { 90, 0, 0 }, role = "lamp" })

-- THE BLOCKS (the paper's corners, centred on the room): the tall one by the red wall at the back, turned +17
-- degrees; the short one by the green wall at the front, turned -17 (or a mirror ball in its place)
local TALL = { 0.905, 0.718 }
local SHORT = { -0.925, -1.105 }
box(inside, { 1.65, 3.30, 1.65 }, { TALL[1], F + 1.65, TALL[2] }, WHITE, 17.3)
solid({ 1.65, 3.30, 1.65 }, { TALL[1], F + 1.65, TALL[2] }, 17.3)
if a.short == "block" then
  box(inside, { 1.65, 1.65, 1.65 }, { SHORT[1], F + 0.825, SHORT[2] }, WHITE, -17.0)
  solid({ 1.65, 1.65, 1.65 }, { SHORT[1], F + 0.825, SHORT[2] }, -17.0)
else
  mirror[1] = mesh.paint(mesh.translate(mesh.sphere(0.8), { SHORT[1], F + 0.8, SHORT[2] }), { 0.95, 0.95, 0.95 })
  m:shape("ball", { sphere = 0.8, pos = { SHORT[1], F + 0.8, SHORT[2] } })
end

m:add(mesh.merge(outside), "skin")
m:add(mesh.merge(inside), "cornell_matte")
if #mirror > 0 then m:add(mesh.merge(mirror), "cornell_mirror") end
if #lit > 0 then m:add(mesh.merge(lit), "cornell_light") end

-- THE ROOM: its box on the floor's middle
m:marker("room", { pos = { 0, F, 0 }, role = "room", size = { W, H, D } })
return m
