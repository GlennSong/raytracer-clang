-- A BUS STOP YOU CAN WAIT AT (Glenn, 2026-12-01: "can you make something that's like a covered bus stop you'd see in
-- a city?"). Two sizes, each a model with seats people (and the player) sit on:
--
--   kind = "shelter"   a covered shelter: a steel frame and a flat roof, a glass back and one glass end, an advert
--                      panel at the other end, a bench along the back, the stop's flag on its own pole at the kerb end
--                      and a timetable panel inside. 4.0 m long, 1.45 m deep, the roof at 2.5 m.
--   kind = "post"      where the pavement is too narrow for one: the flag's pole and a bench beside it, its back to the
--                      buildings, as the stop always was, but one you can sit on.
--
-- It stands on y = 0, +X along the street, +Z from the kerb toward the buildings, as every kerb prop does
-- (street_props.lua). The shelter's back is the origin's line (z = 0): the planner stands it `verge` out from the
-- kerb, so the open front faces the kerb and the bus.
--
-- Sizes [~ estimate]: a city shelter's common module, a 4 m long, 1.4-1.5 m deep cantilever with a 2.4-2.6 m roof and
-- an end advert of the "6-sheet" poster size (1200 x 1800 mm); a seat at 0.45 m. CREDITS.md has the source.
--
-- Markers: seat_1.. (role "seat": the player sits there with E, and the city's people waiting for a bus do), "flag"
-- (the stop's flag), "timetable" (where the lines that call there are written, city_render.cpp).
local kit = require "model_kit"
local V = kit.V

local a = params{
  kind  = { "shelter", "post" },
  frame = kit.metals,     -- the steel's finish
}
local steel = kit.metal[a.frame] or kit.STEEL
local FLAG, BAND, POSTER = kit.paint.yellow, kit.paint.navy, kit.paint.cream
local GLASS = V(0.70, 0.80, 0.84)   -- a pale sea-green tint, as toughened glass is edge-on
local m = model.new()
local far = m:level(60)
local k = kit.maker()

-- THE STOP'S FLAG on its pole: a yellow plate with a navy band, its face to the street (-Z), 2.9 m to the top
local function flag_pole(x, z)
  k.box("metal", V(x, 1.3, z), V(0.07, 2.6, 0.07), 0.01, steel, 1)
  k.box("paint", V(x, 2.62, z - 0.05), V(0.50, 0.36, 0.03), 0.004, FLAG, 1)
  k.box("paint", V(x, 2.52, z - 0.07), V(0.50, 0.08, 0.01), 0.0, BAND, 1)
  m:marker("flag", { pos = { x, 2.62, z - 0.07 }, turn = { 0, 180, 0 } })
  m:shape("pole", { box = { 0.08, 2.6, 0.08 }, pos = { x, 1.3, z } })
end

-- A BENCH of slats on two legs, `L` long, its middle at (x, z), facing the street; `n` seats on it
local function bench(x, z, L, n)
  for i = 0, 2 do k.box("wood", V(x, 0.44, z - 0.16 + i * 0.11), V(L, 0.035, 0.09), 0.006, kit.wood("oak"), 1) end
  for _, sx in ipairs{ -L / 2 + 0.15, L / 2 - 0.15 } do
    k.box("metal", V(x + sx, 0.21, z - 0.05), V(0.05, 0.42, 0.34), 0.006, steel, 1)
  end
  for i = 1, n do
    m:marker("seat_" .. i, { pos = { x - L / 2 + (i - 0.5) * L / n, 0.46, z - 0.06 }, turn = { 0, 180, 0 }, role = "seat", size = 0.45 })
  end
  m:shape("bench", { box = { L, 0.44, 0.36 }, pos = { x, 0.22, z - 0.05 }, friction = 0.9 })
end

if a.kind == "shelter" then
  local L, D, H = 4.0, 1.45, 2.5
  -- the frame: three posts along the back, two at the front corners, and the roof's edge beams
  for _, x in ipairs{ -L / 2, 0, L / 2 } do k.box("metal", V(x, H / 2, -0.03), V(0.07, H, 0.07), 0.01, steel, 1) end
  for _, x in ipairs{ -L / 2, L / 2 } do k.box("metal", V(x, H / 2, -D + 0.05), V(0.07, H, 0.07), 0.01, steel, 1) end
  k.box("metal", V(0, H - 0.05, -0.03), V(L + 0.07, 0.10, 0.08), 0.01, steel, 1)
  k.box("metal", V(0, H - 0.05, -D + 0.05), V(L + 0.07, 0.10, 0.08), 0.01, steel, 1)
  -- the roof: a flat panel over the frame, a little past it all round, and its fascia toward the street
  k.box("metal", V(0, H + 0.03, -D / 2 + 0.02), V(L + 0.3, 0.06, D + 0.25), 0.01, steel * 0.8, 1)
  k.box("paint", V(0, H - 0.02, -D - 0.10), V(L + 0.3, 0.16, 0.03), 0.004, BAND, 1)
  -- the glass: the back, in two panes between the posts, kept clear of the ground; and the end away from the kerb's
  -- flag (+X)
  for _, x in ipairs{ -L / 4, L / 4 } do k.box("glass", V(x, 1.25, -0.03), V(L / 2 - 0.08, 2.1, 0.012), 0.0, GLASS, 1) end
  k.box("glass", V(L / 2, 1.25, -D / 2 + 0.01), V(0.012, 2.1, D - 0.16), 0.0, GLASS, 1)
  -- the advert at the other end (-X): a lit poster of the 6-sheet size in a steel case, readable from both sides
  k.box("metal", V(-L / 2, 1.25, -D / 2 + 0.01), V(0.12, 1.98, 1.36), 0.01, steel, 1)
  for _, s in ipairs{ -1, 1 } do
    k.box("light", V(-L / 2 + s * 0.065, 1.27, -D / 2 + 0.01), V(0.004, 1.80, 1.20), 0.0, POSTER, 1)
    -- (what it advertises: a business of the town lettered across the poster, the shop signs' own boards; role
    -- "poster", facing out of its face)
    m:marker("poster_" .. (s < 0 and 1 or 2), { pos = { -L / 2 + s * 0.068, 1.55, -D / 2 + 0.01 }, turn = { 0, s * 90, 0 },
                                                role = "poster", size = 1.1 })
  end
  -- the bench along the back, four seats; the timetable on the back glass beside it, at reading height
  bench(0.15, -0.30, 2.5, 4)
  k.box("paint", V(1.55, 1.45, -0.05), V(0.55, 0.75, 0.02), 0.004, kit.WHITE, 1)
  m:marker("timetable", { pos = { 1.55, 1.45, -0.065 }, turn = { 0, 180, 0 }, size = 0.55 })
  -- the flag's pole at the kerb end, ahead of the shelter's front corner
  flag_pole(L / 2 + 0.35, -D - 0.05)
  -- solid: the back and the end panels, the advert, the roof; the front is open
  m:shape("back", { box = { L, H, 0.08 }, pos = { 0, H / 2, -0.03 } })
  m:shape("end_glass", { box = { 0.08, H, D }, pos = { L / 2, H / 2, -D / 2 } })
  m:shape("advert", { box = { 0.14, H, D }, pos = { -L / 2, H / 2, -D / 2 } })
  m:shape("roof", { box = { L + 0.3, 0.08, D + 0.25 }, pos = { 0, H + 0.03, -D / 2 + 0.02 } })
  for i, x in ipairs{ -L / 2, L / 2 } do m:shape("front_post_" .. i, { box = { 0.08, H, 0.08 }, pos = { x, H / 2, -D + 0.05 } }) end
  -- far: the roof, the back, the advert and the flag as plain boxes
  kit.far_box(m, m, "metal", { L + 0.3, 0.08, D + 0.25 }, { 0, H + 0.03, -D / 2 + 0.02 }, steel * 0.8, far)
  kit.far_box(m, m, "glass", { L, 2.1, 0.02 }, { 0, 1.25, -0.03 }, GLASS, far)
  kit.far_box(m, m, "light", { 0.13, 1.8, 1.2 }, { -L / 2, 1.27, -D / 2 + 0.01 }, POSTER, far)
  kit.far_box(m, m, "paint", { 0.5, 0.36, 0.04 }, { L / 2 + 0.35, 2.62, -D - 0.1 }, FLAG, far)
else
  -- the pole and a bench beside it, its back to the buildings (+Z), as the stop was (ADR-0485), now with seats
  flag_pole(-1.3, 0)
  bench(0.3, 0.42, 1.8, 3)
  k.box("wood", V(0.3, 0.70, 0.60), V(1.8, 0.30, 0.04), 0.006, kit.wood("oak"), 1)   -- the back rest
  m:shape("back_rest", { box = { 1.8, 0.4, 0.05 }, pos = { 0.3, 0.70, 0.60 } })
  kit.far_box(m, m, "wood", { 1.8, 0.05, 0.42 }, { 0.3, 0.45, 0.37 }, kit.wood("oak"), far)
  kit.far_box(m, m, "paint", { 0.5, 0.36, 0.04 }, { -1.3, 2.62, -0.05 }, FLAG, far)
  kit.far_box(m, m, "metal", { 0.07, 2.6, 0.07 }, { -1.3, 1.3, 0 }, steel, far)
end
kit.put(m, m, k)
return m
