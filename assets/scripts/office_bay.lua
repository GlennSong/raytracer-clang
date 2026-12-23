-- ONE BAY OF A WORKPLACE (facade_kits.lua `office`): mid-rises, slabs, the offices of a works or a business park.
--
-- `style` is the building's look, named in the kit's list:
--   prewar    broad stone piers running up the whole front, bronze panels between the storeys, sash windows in pairs
--   precast   every bay one deep concrete frame, its sides splayed in to a single sheet of glass
--   ribbon    long strips of window right across the front, smooth bands of panel between them
--   brick     brick piers and steel windows of many panes under concrete lintels
-- A window bay is kept under 350 triangles. The grammar draws the pane itself, `inset` back.
local F = require "facade_shapes"
local a = args or {}
local w, h = a.w or 3.5, a.h or 4.0
local kind, full = a.kind or "window", a.full ~= false
local style, wallMat = a.style or "prewar", a.wall or "concrete"
local WALL, STONE = a.color or { 0.7, 0.68, 0.62 }, a.trim or { 0.7, 0.68, 0.62 }
local tone = math.floor((a.look or 0) / 4) % 5
local S, shade = F.maker(), F.shade
local o = { w = w, h = h, x0 = a.x0 or 0.6, x1 = a.x1 or (w - 0.6), sill = a.sill or 0.75, head = a.head or 3.4, rise = 0,
            inset = a.inset or 0.12, depth = a.depth or 0.3, wallMat = wallMat, WALL = WALL, STONE = STONE,
            left_end = a.left_end, right_end = a.right_end, ml = a.left_end and (a.left or 0) or 0, mr = a.right_end and (a.right or 0) or 0, leaf = a.leaf }
local x0, x1, sill, head, inset, ml, mr = o.x0, o.x1, o.sill, o.head, o.inset, o.ml, o.mr
local B = require("facade_openings")(S, o)
local bar = B.bar
local METAL = ({ { 0.075, 0.065, 0.055 }, { 0.10, 0.10, 0.105 }, { 0.20, 0.145, 0.085 }, { 0.42, 0.43, 0.44 }, { 0.07, 0.10, 0.09 } })[tone + 1]
local flat = { { x0, head }, { x1, head } }
local shopish = kind == "shop" or kind == "shop_door"
local doorish = kind == "door" or kind == "shop_door" or kind == "back_door"

-- the whole bay standing `z` proud, mitred round the building's corners, with a hole hx0..hx1, hy0..hy1 (or none)
local function shell(z, hx0, hx1, hy0, hy1, col)
  local l, r = -ml * z, w + mr * z
  local function q(xa, xb, ya, yb) if xb - xa > 1e-4 and yb - ya > 1e-4 then S.quad(wallMat, { xa, ya, z }, { xb, ya, z }, { xb, yb, z }, { xa, yb, z }, { 0, 0, 1 }, col) end end
  if hx0 then q(l, hx0, 0, h); q(hx1, r, 0, h); q(hx0, hx1, 0, hy0); q(hx0, hx1, hy1, h) else q(l, r, 0, h) end
  for _, e in ipairs{ { 0, -1 }, { h, 1 } } do
    S.quad(wallMat, { 0, e[1], 0 }, { w, e[1], 0 }, { r, e[1], z }, { l, e[1], z }, { 0, e[2], 0 }, shade(col, 0.9))
  end
  if o.left_end and math.abs(ml) < 0.05 then S.quad(wallMat, { 0, 0, 0 }, { 0, 0, z }, { 0, h, z }, { 0, h, 0 }, { -1, 0, 0 }, col) end
  if o.right_end and math.abs(mr) < 0.05 then S.quad(wallMat, { w, 0, 0 }, { w, 0, z }, { w, h, z }, { w, h, 0 }, { 1, 0, 0 }, col) end
end
-- a metal window: its frame, `nx` lights across and `ny` up
local function glazing(nx, ny, col, t)
  local zb, zf, f = -inset, -inset * 0.4, 0.05
  bar("detail", x0, x0 + f, sill, head, zb, zf, col); bar("detail", x1 - f, x1, sill, head, zb, zf, col)
  bar("detail", x0 + f, x1 - f, sill, sill + f, zb, zf, col, true); bar("detail", x0 + f, x1 - f, head - f, head, zb, zf, col, true)
  for i = 1, nx - 1 do local x = x0 + (x1 - x0) * i / nx; bar("detail", x - t, x + t, sill + f, head - f, zb, zf - 0.015, col) end
  for i = 1, ny - 1 do local y = sill + (head - sill) * i / ny; bar("detail", x0 + f, x1 - f, y - t, y + t, zb, zf - 0.025, col, true) end
end

if not full then   -- from far off: the wall and its opening, and what makes the look
  if kind == "blank" then S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL); return S.model() end
  if doorish then o.sill = 0 end
  B.wall(shopish and "concrete" or wallMat, shopish and STONE or WALL, flat)
  if kind == "window" and style == "ribbon" then
    for _, e in ipairs{ { 0, x0 }, { x1, w } } do S.quad("pane", { e[1], sill, 0.02 }, { e[2], sill, 0.02 }, { e[2], head, 0.02 }, { e[1], head, 0.02 }, { 0, 0, 1 }, { 0.10, 0.12, 0.13 }) end
  elseif kind == "window" and style == "prewar" then
    S.quad("detail", { x0, 0.1, 0.02 }, { x1, 0.1, 0.02 }, { x1, sill - 0.12, 0.02 }, { x0, sill - 0.12, 0.02 }, { 0, 0, 1 }, METAL)
  end
  return S.model()
end

if kind == "blank" then
  if style == "precast" then shell(0.22, nil, nil, nil, nil, WALL)
  else S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL) end
  return S.model()
end
if kind == "back_door" then
  o.sill = 0
  B.wall(wallMat, WALL, flat)
  B.reveals(wallMat, shade(WALL, 0.8), flat, w / 2, -1e6, o.depth)
  B.leaf(-math.min(o.depth, 0.18), METAL)
  bar("detail", x0 - 0.10, x1 + 0.10, head + 0.05, head + 0.13, 0, 0.55, METAL)
  return S.model()
end
if kind ~= "window" then
  require("facade_modernfront")(S, B, o, { door = doorish, canopy = kind == "door", shop = a.retail, metal = METAL, stone = STONE })
  return S.model()
end

if style == "precast" then
  local z, hx0, hx1, hy0, hy1 = 0.22, math.min(0.20, x0), math.max(w - 0.20, x1), math.max(0.16, sill - 0.42), math.min(h - 0.16, head + 0.22)
  shell(z, hx0, hx1, hy0, hy1, WALL)
  local p, q = { { hx0, hy0 }, { hx1, hy0 }, { hx1, hy1 }, { hx0, hy1 } }, { { x0, sill }, { x1, sill }, { x1, head }, { x0, head } }
  local function n3(x, y) local l = math.sqrt(x * x + y * y + 1); return { x / l, y / l, 1 / l } end
  local N = { n3(0, z / (sill - hy0 + 1e-6)), n3(-z / (hx1 - x1 + 1e-6), 0), n3(0, -z / (hy1 - head + 1e-6)), n3(z / (x0 - hx0 + 1e-6), 0) }
  local K = { 1.0, 0.92, 0.75, 0.92 }
  for i = 1, 4 do
    local j = i % 4 + 1
    S.quad(wallMat, { p[i][1], p[i][2], z }, { p[j][1], p[j][2], z }, { q[j][1], q[j][2], 0 }, { q[i][1], q[i][2], 0 }, N[i], shade(WALL, K[i]))
  end
  B.reveals("detail", METAL, flat, w / 2, -1e6, inset)
  glazing(2, 1, METAL, 0.02)
  -- the joint between one frame and the next
  for _, x in ipairs{ 0, w - 0.012 } do S.quad("detail", { x, 0, z + 0.003 }, { x + 0.012, 0, z + 0.003 }, { x + 0.012, h, z + 0.003 }, { x, h, z + 0.003 }, { 0, 0, 1 }, shade(WALL, 0.35)) end
  S.quad("detail", { 0, 0, z + 0.003 }, { w, 0, z + 0.003 }, { w, 0.018, z + 0.003 }, { 0, 0.018, z + 0.003 }, { 0, 0, 1 }, shade(WALL, 0.35))
  return S.model()
end

B.wall(wallMat, WALL, flat)
B.reveals(style == "ribbon" and "detail" or wallMat, style == "ribbon" and METAL or shade(WALL, 0.86), flat, w / 2, -1e6, inset)
if style == "ribbon" then
  -- dark glass carries the strip on over the piers; an aluminium line runs along its foot and its head
  for _, e in ipairs{ { 0, x0 }, { x1, w } } do
    S.quad("pane", { e[1], sill, 0.010 }, { e[2], sill, 0.010 }, { e[2], head, 0.010 }, { e[1], head, 0.010 }, { 0, 0, 1 }, { 0.10, 0.12, 0.13 })
  end
  local ALU = shade(METAL, 1.5)
  for _, y in ipairs{ sill - 0.05, head } do S.slab("detail", 0, w, y, y + 0.05, 0, 0.07, ALU, ml, mr) end
  for _, x in ipairs{ x0, x1 } do bar("detail", x - 0.025, x + 0.025, sill, head, 0, 0.055, ALU) end
  bar("detail", 0, 0.025, sill, head, 0, 0.055, ALU); bar("detail", w - 0.025, w, sill, head, 0, 0.055, ALU)
  glazing(math.max(1, math.floor((x1 - x0) / 1.15 + 0.5)), 1, ALU, 0.02)
  for i = 0, 2 do   -- the joints of the panels, two to a bay, and one along the middle of the band
    local x = w * i / 2
    for _, y in ipairs{ { 0, sill - 0.05 }, { head + 0.05, h } } do
      S.quad("detail", { math.max(0, x - 0.006), y[1], 0.004 }, { math.min(w, x + 0.006), y[1], 0.004 }, { math.min(w, x + 0.006), y[2], 0.004 }, { math.max(0, x - 0.006), y[2], 0.004 }, { 0, 0, 1 }, shade(WALL, 0.45))
    end
  end
  return S.model()
end

-- the piers stand proud and turn the corner
local p, z = math.max(0.12, x0 - 0.10), style == "prewar" and 0.20 or 0.11
S.slab(wallMat, 0, p, 0, h, 0, z, WALL, ml, 0)
S.slab(wallMat, w - p, w, 0, h, 0, z, WALL, 0, mr)
if style == "prewar" then
  -- the panel under the window: a bronze frame round three raised squares
  local b, t = 0.10, sill - 0.16
  S.quad("detail", { x0, b, 0.012 }, { x1, b, 0.012 }, { x1, t, 0.012 }, { x0, t, 0.012 }, { 0, 0, 1 }, shade(METAL, 0.8))
  bar("detail", x0, x1, b, b + 0.05, 0, 0.05, METAL); bar("detail", x0, x1, t - 0.05, t, 0, 0.05, METAL)
  local n = 3
  for i = 0, n - 1 do
    local l, r = x0 + (x1 - x0) * (i + 0.10) / n, x0 + (x1 - x0) * (i + 0.90) / n
    bar("detail", l, r, b + 0.11, t - 0.11, 0.012, 0.045, shade(METAL, 1.3))
  end
  bar("trim", x0, x1, sill - 0.12, sill, 0, 0.10, STONE, true)
  bar("trim", x0, x1, head + 0.02, head + 0.20, 0, 0.04, STONE, true)
  -- a thin shaft up the middle of each pier, where there is room for one
  if p > 0.42 then for _, x in ipairs{ p * 0.5, w - p * 0.5 } do bar(wallMat, x - 0.07, x + 0.07, 0, h, z, z + 0.05, shade(WALL, 1.04), false) end end
  B.sashes(flat, -1e6, shade(METAL, 1.2), false, a.variant or 0, a.storey or 1, a.look or 0)
  return S.model()
end
bar("concrete", x0 - 0.10, x1 + 0.10, head, head + 0.26, 0, 0.06, STONE)
bar("concrete", x0 - 0.06, x1 + 0.06, sill - 0.13, sill, 0, 0.09, STONE)
glazing(math.max(2, math.floor((x1 - x0) / 0.60 + 0.5)), 4, METAL, 0.014)
return S.model()
