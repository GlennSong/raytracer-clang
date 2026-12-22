-- ONE BAY OF AN ORDINARY TOWN BUILDING (facade_kits.lua `town_masonry`): walk-ups, flats over shops, corner shops.
--
-- `look` is the building's, one number for the whole of it: its style (what stands round a window) and its paint.
--   style 0   a stone lintel with a keystone, a stone sill
--   style 1   a course of bricks on end over the window, a stone sill
--   style 2   a moulded hood on two brackets, a moulded casing down each side
--   style 3   broad piers, the wall set back between them, a panel under each window
-- `wall` names the material the walls are of. These stand by the hundred: a window bay is kept under 330 triangles.
-- The grammar gives the bay's size and its opening and draws the pane itself, `inset` back.
local F = require "facade_shapes"
local a = args or {}
local w, h = a.w or 3.5, a.h or 3.2
local kind, full = a.kind or "window", a.full ~= false
local x0, x1 = a.x0 or 0.95, a.x1 or (w - 0.95)
local sill, head, rise = a.sill or 0.8, a.head or 2.6, a.rise or 0
local inset = a.inset or 0.12
local wallMat = a.wall or "brick"
local WALL, STONE = a.color or { 0.55, 0.28, 0.2 }, a.trim or { 0.8, 0.78, 0.72 }
local look = a.look or 0
local style, tone = look % 4, math.floor(look / 4) % 5
local ml, mr = a.left_end and (a.left or 0) or 0, a.right_end and (a.right or 0) or 0
local S, shade, roll = F.maker(), F.shade, F.roll
-- the joinery: the sashes, and the shopfront's paint
local SASH = ({ { 0.86, 0.85, 0.80 }, { 0.80, 0.77, 0.68 }, { 0.10, 0.11, 0.11 }, { 0.13, 0.19, 0.16 }, { 0.88, 0.88, 0.86 } })[tone + 1]
local SHOP = ({ { 0.05, 0.12, 0.10 }, { 0.09, 0.12, 0.20 }, { 0.22, 0.06, 0.05 }, { 0.09, 0.09, 0.09 }, { 0.40, 0.42, 0.36 } })[tone + 1]
local SHOPL = shade(SHOP, 1.45)

-- the wall's face at `z` with the opening left out
local function wall(part, col, pts, z, xa, xb, y0, y1)
  z, xa, xb, y0, y1 = z or 0, xa or 0, xb or w, y0 or 0, y1 or h
  local n = { 0, 0, 1 }
  local function q(l, r, b, t) if r - l > 1e-4 and t - b > 1e-4 then S.quad(part, { l, b, z }, { r, b, z }, { r, t, z }, { l, t, z }, n, col) end end
  q(xa, x0, y0, y1); q(x1, xb, y0, y1); q(x0, x1, y0, sill)
  for i = 1, #pts - 1 do
    local p, r = pts[i], pts[i + 1]
    S.quad(part, { p[1], p[2], z }, { r[1], r[2], z }, { r[1], y1, z }, { p[1], y1, z }, n, col)
  end
end
-- the opening's sides, `d` deep, from the wall's face at `z`
local function reveals(part, col, pts, cx, cy, d, z)
  z = z or 0
  local spring = pts[1][2]
  S.quad(part, { x0, sill, -d }, { x0, sill, z }, { x0, spring, z }, { x0, spring, -d }, { 1, 0, 0 }, col)
  S.quad(part, { x1, sill, -d }, { x1, sill, z }, { x1, spring, z }, { x1, spring, -d }, { -1, 0, 0 }, col)
  S.quad(part, { x0, sill, -d }, { x1, sill, -d }, { x1, sill, z }, { x0, sill, z }, { 0, 1, 0 }, col)
  for i = 1, #pts - 1 do
    local p, q = pts[i], pts[i + 1]
    local nx, ny = cx - (p[1] + q[1]) / 2, cy - (p[2] + q[2]) / 2
    local l = math.sqrt(nx * nx + ny * ny)
    S.quad(part, { p[1], p[2], -d }, { q[1], q[2], -d }, { q[1], q[2], z }, { p[1], p[2], z }, { nx / l, ny / l, 0 }, col)
  end
end
-- a bar the street sees from the front and the sides only: its back is in the glass or the wall
local function bar(part, xa, xb, y0, y1, zb, zf, col, noends)
  S.quad(part, { xa, y0, zf }, { xb, y0, zf }, { xb, y1, zf }, { xa, y1, zf }, { 0, 0, 1 }, col)
  S.quad(part, { xa, y1, zb }, { xb, y1, zb }, { xb, y1, zf }, { xa, y1, zf }, { 0, 1, 0 }, col)
  S.quad(part, { xa, y0, zb }, { xb, y0, zb }, { xb, y0, zf }, { xa, y0, zf }, { 0, -1, 0 }, col)
  if noends then return end
  S.quad(part, { xa, y0, zb }, { xa, y0, zf }, { xa, y1, zf }, { xa, y1, zb }, { -1, 0, 0 }, col)
  S.quad(part, { xb, y0, zb }, { xb, y0, zf }, { xb, y1, zf }, { xb, y1, zb }, { 1, 0, 0 }, col)
end
-- the building's corner: long and short stones by turns where it has them, a plain pier in style 3
local function corner(y0, y1)
  if a.quoins and style ~= 3 then
    local n = math.max(2, math.floor((y1 - y0) / 0.4 + 0.5))
    local s = (y1 - y0) / n
    for i = 0, n - 1 do
      local len = i % 2 == 0 and 0.50 or 0.32
      local b, t = y0 + i * s + 0.012, y0 + (i + 1) * s - 0.012
      if a.left_end and ml > 0.2 then S.slab("trim", 0, len, b, t, 0, 0.045, STONE, ml, 0) end
      if a.right_end and mr > 0.2 then S.slab("trim", w - len, w, b, t, 0, 0.045, STONE, 0, mr) end
    end
  end
end

if not full then   -- from far off: the wall, its opening, the sill and the lintel
  local pts = F.arch(x0, x1, head, rise, 4)
  if kind == "blank" then S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL); return S.model() end
  local shopish = kind == "shop" or kind == "shop_door"
  if kind == "door" or kind == "shop_door" or kind == "back_door" then sill = 0 end
  wall(shopish and "detail" or wallMat, shopish and SHOP or WALL, pts, 0, 0, w, 0, shopish and 3.45 or h)
  if shopish then
    S.quad(wallMat, { 0, 3.45, 0 }, { w, 3.45, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL)
  elseif kind == "window" then
    bar("trim", x0 - 0.1, x1 + 0.1, sill - 0.13, sill, 0, 0.08, STONE)
    if rise == 0 and style ~= 1 then bar("trim", x0 - 0.12, x1 + 0.12, head, head + 0.22, 0, 0.05, STONE) end
  end
  return S.model()
end

if kind == "blank" then
  S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL)
  corner(0, h)
  return S.model()
end

if kind == "window" then
  local pts, cx, cy, R = F.arch(x0, x1, head, rise, 8)
  local spring = pts[1][2]
  wall(wallMat, WALL, pts)
  reveals(wallMat, shade(WALL, 0.86), pts, cx, cy, inset)
  corner(0, h)
  if style == 3 then   -- the piers stand proud, and turn the corner
    local p = math.max(0.2, x0 - 0.16)
    S.slab(wallMat, 0, p, 0, h, 0, 0.10, WALL, ml, 0)
    S.slab(wallMat, w - p, w, 0, h, 0, 0.10, WALL, 0, mr)
    if sill > 0.5 then   -- the panel under the window: a raised border round the plain wall
      local b, t = 0.12, sill - 0.20
      bar("trim", x0, x1, b, b + 0.05, 0, 0.03, STONE); bar("trim", x0, x1, t - 0.05, t, 0, 0.03, STONE)
      bar("trim", x0, x0 + 0.05, b + 0.05, t - 0.05, 0, 0.03, STONE); bar("trim", x1 - 0.05, x1, b + 0.05, t - 0.05, 0, 0.03, STONE)
    end
  end
  -- the sill: it falls to the street, and its ends run into the wall past the opening
  local e = style == 3 and 0.04 or 0.10
  bar("trim", x0 - e, x1 + e, sill - 0.12, sill - 0.012, 0, 0.085, STONE)
  S.quad("trim", { x0, sill + 0.006, -inset }, { x1, sill + 0.006, -inset }, { x1, sill - 0.012, 0.085 }, { x0, sill - 0.012, 0.085 }, { 0, 1, 0 }, STONE)
  -- the head
  if rise > 0 then
    local t = style == 1 and 0.20 or 0.16
    local mat, col = style == 1 and wallMat or "trim", style == 1 and shade(WALL, 0.8) or STONE
    local function out(p, r, z) local dx, dy = p[1] - cx, p[2] - cy; local l = math.sqrt(dx * dx + dy * dy); return { p[1] + dx / l * r, p[2] + dy / l * r, z } end
    for i = 1, #pts - 1 do
      local p, q, z = pts[i], pts[i + 1], 0.05
      local c = shade(col, style == 1 and (0.9 + 0.25 * roll(i, look)) or 1)
      S.quad(mat, out(p, 0, z), out(q, 0, z), out(q, t, z), out(p, t, z), { 0, 0, 1 }, c)
      local mx, my = (p[1] + q[1]) / 2 - cx, (p[2] + q[2]) / 2 - cy
      local l = math.sqrt(mx * mx + my * my)
      S.quad(mat, out(p, t, 0), out(q, t, 0), out(q, t, z), out(p, t, z), { mx / l, my / l, 0 }, c)
      S.quad(mat, out(p, 0, 0), out(q, 0, 0), out(q, 0, z), out(p, 0, z), { -mx / l, -my / l, 0 }, c)
    end
    if style ~= 1 then   -- the keystone, and the stones the arch stands on
      S.put("trim", mesh.block({ { cx - 0.07, head - 0.03, 0 }, { cx + 0.07, head - 0.03, 0 }, { cx + 0.07, head - 0.03, 0.09 }, { cx - 0.07, head - 0.03, 0.09 } },
                               { { cx - 0.11, head + t + 0.05, 0 }, { cx + 0.11, head + t + 0.05, 0 }, { cx + 0.11, head + t + 0.05, 0.09 }, { cx - 0.11, head + t + 0.05, 0.09 } }, STONE))
      bar("trim", x0 - 0.18, x0, spring - 0.12, spring, 0, 0.07, STONE); bar("trim", x1, x1 + 0.18, spring - 0.12, spring, 0, 0.07, STONE)
    end
  elseif style == 1 then   -- bricks on end, each its own shade
    local n = math.floor((x1 - x0 + 0.24) / 0.085 + 0.5)
    local s = (x1 - x0 + 0.24) / n
    bar(wallMat, x0 - 0.12, x1 + 0.12, head, head + 0.215, 0, 0.018, shade({ 0.78, 0.75, 0.70 }, 0.75))
    for i = 0, n - 1 do
      local l = x0 - 0.12 + s * i
      S.quad(wallMat, { l + 0.005, head + 0.004, 0.022 }, { l + s - 0.005, head + 0.004, 0.022 }, { l + s - 0.005, head + 0.211, 0.022 }, { l + 0.005, head + 0.211, 0.022 },
             { 0, 0, 1 }, shade(WALL, 0.75 + 0.4 * roll(i, look)))
    end
  elseif style == 2 then   -- the casing, two brackets and the hood they carry
    for _, x in ipairs{ x0 - 0.13, x1 } do bar("trim", x, x + 0.13, sill, head, 0, 0.045, STONE) end
    bar("trim", x0 - 0.13, x1 + 0.13, head, head + 0.16, 0, 0.05, STONE)
    for _, x in ipairs{ x0 - 0.13, x1 + 0.01 } do
      S.plate("trim", { { 0.05, head - 0.02 }, { 0.09, head + 0.0 }, { 0.15, head + 0.16 }, { 0.05, head + 0.16 } }, x, x + 0.12, STONE)
    end
    S.mould("trim", { { 0, head + 0.16 }, { 0.17, head + 0.16 }, { 0.17, head + 0.20 }, { 0.21, head + 0.25 }, { 0.21, head + 0.27 }, { 0, head + 0.33 } }, x0 - 0.20, x1 + 0.20, STONE, 0, 0, true)
  else
    bar("trim", x0 - 0.13, x1 + 0.13, head, head + 0.23, 0, 0.05, STONE)
    if style == 0 then
      S.put("trim", mesh.block({ { cx - 0.08, head - 0.02, 0 }, { cx + 0.08, head - 0.02, 0 }, { cx + 0.08, head - 0.02, 0.085 }, { cx - 0.08, head - 0.02, 0.085 } },
                               { { cx - 0.12, head + 0.29, 0 }, { cx + 0.12, head + 0.29, 0 }, { cx + 0.12, head + 0.29, 0.085 }, { cx - 0.12, head + 0.29, 0.085 } }, STONE))
    end
  end
  -- THE SASHES: a boxed frame, and in it one or two windows that slide; the upper sash stands in front of the lower
  local zb, zf, fw = -inset, -inset * 0.35, 0.055
  bar("detail", x0, x0 + fw, sill, spring, zb, zf, SASH); bar("detail", x1 - fw, x1, sill, spring, zb, zf, SASH)
  bar("detail", x0 + fw, x1 - fw, sill, sill + 0.05, zb, zf, SASH, true)
  if rise > 0 then
    for i = 1, #pts - 1 do
      local p, q = pts[i], pts[i + 1]
      local function inn(s) local dx, dy = cx - s[1], cy - s[2]; local l = math.sqrt(dx * dx + dy * dy); return { s[1] + dx / l * fw, s[2] + dy / l * fw } end
      local pi, qi = inn(p), inn(q)
      S.quad("detail", { pi[1], pi[2], zf }, { qi[1], qi[2], zf }, { q[1], q[2], zf }, { p[1], p[2], zf }, { 0, 0, 1 }, SASH)
    end
    bar("detail", x0 + fw, x1 - fw, spring - 0.03, spring + 0.03, zb, zf, SASH, true)
  else
    bar("detail", x0 + fw, x1 - fw, head - fw, head, zb, zf, SASH, true)
  end
  local lights = x1 - x0 > 1.45 and 2 or 1
  if lights == 2 then
    bar("detail", cx - 0.06, cx + 0.06, sill + 0.05, spring - (rise > 0 and 0.03 or fw), zb, zf, SASH)
    if rise > 0 then bar("detail", cx - 0.02, cx + 0.02, spring + 0.03, head - fw, zb, zf - 0.02, SASH) end
  end
  local mid = sill + (spring - sill) * 0.5
  for i = 0, lights - 1 do
    local l = lights == 1 and x0 + fw or (i == 0 and x0 + fw or cx + 0.06)
    local r = lights == 1 and x1 - fw or (i == 0 and cx - 0.06 or x1 - fw)
    bar("detail", l, r, mid - 0.025, mid + 0.025, zb, zf - 0.015, SASH, true)
    bar("detail", l, r, sill + 0.05, sill + 0.12, zb, zf - 0.03, SASH, true)      -- the lower sash's rail
    if tone % 2 == 0 then   -- panes: one bar down the upper sash
      local m = (l + r) / 2
      bar("detail", m - 0.012, m + 0.012, mid + 0.025, spring - (rise > 0 and 0.03 or fw), zb, zf - 0.03, SASH)
    end
    -- a blind somebody pulled part way down, against the glass on the street side (a far pane is opaque)
    local pull = roll(i + (a.variant or 0) * 3.1, (a.storey or 1) * 1.7 + look)
    if pull > 0.70 then
      local yb = spring - (spring - sill) * (pull - 0.6) * 1.8
      S.quad("trim", { l, yb, zb + 0.004 }, { r, yb, zb + 0.004 }, { r, spring - 0.03, zb + 0.004 }, { l, spring - 0.03, zb + 0.004 }, { 0, 0, 1 }, { 0.56, 0.53, 0.46 })
    end
  end
  return S.model()
end

local flat = { { x0, head }, { x1, head } }
local deep = a.depth or 0.3
local function leaf(z, col)   -- a building nobody can go into still has its door
  if not a.leaf then return end
  S.quad("door", { x0, 0, z }, { x1, 0, z }, { x1, head, z }, { x0, head, z }, { 0, 0, 1 }, col)
  local m = (x0 + x1) / 2
  for _, s in ipairs{ { x0 + 0.12, m - 0.08 }, { m + 0.08, x1 - 0.12 } } do
    for _, y in ipairs{ { 0.25, 0.95 }, { 1.15, head - 0.2 } } do bar("door", s[1], s[2], y[1], y[2], z, z + 0.02, shade(col, 0.8)) end
  end
end

if kind == "back_door" or kind == "door" and not a.retail then
  sill = 0
  wall(wallMat, WALL, flat)
  reveals(wallMat, shade(WALL, 0.8), flat, (x0 + x1) / 2, -1e6, deep)
  corner(0, h)
  leaf(-math.min(deep, 0.18), SHOP)
  if kind == "back_door" then
    bar("trim", x0 - 0.12, x1 + 0.12, head, head + 0.2, 0, 0.05, STONE)
    return S.model()
  end
  -- THE FRONT DOOR: a pilaster each side on its own block, a frieze over them, and a hood on brackets
  for _, x in ipairs{ x0 - 0.28, x1 + 0.02 } do
    S.slab("trim", x, x + 0.26, 0.10, head + 0.05, 0, 0.09, STONE)
    S.slab("trim", x - 0.03, x + 0.29, 0, 0.32, 0, 0.13, STONE)
    S.slab("trim", x - 0.03, x + 0.29, head - 0.10, head + 0.05, 0, 0.13, STONE)
    S.plate("trim", { { 0.09, head + 0.10 }, { 0.16, head + 0.12 }, { 0.34, head + 0.37 }, { 0.09, head + 0.37 } }, x + 0.05, x + 0.21, STONE)
  end
  bar("trim", x0 - 0.30, x1 + 0.30, head + 0.05, head + 0.37, 0, 0.09, STONE)
  S.mould("trim", { { 0, head + 0.37 }, { 0.42, head + 0.37 }, { 0.42, head + 0.43 }, { 0.48, head + 0.50 }, { 0.48, head + 0.54 }, { 0, head + 0.64 } }, x0 - 0.42, x1 + 0.42, STONE, 0, 0, true)
  S.slab("lit", (x0 + x1) / 2 - 0.09, (x0 + x1) / 2 + 0.09, head + 0.14, head + 0.29, 0.09, 0.13, { 1.0, 0.80, 0.52 })
  return S.model()
end

-- THE SHOPFRONT: painted timber from pier to pier. The sign board over it is the grammar's (3.57 to 4.12 m).
local door = kind == "shop_door" or kind == "door"
local TOP = 3.45
local p = 0.17                                       -- half the pilaster two bays share
if door then sill = 0 end
wall("detail", SHOP, flat, 0, 0, w, 0, TOP)
S.quad(wallMat, { 0, TOP, 0 }, { w, TOP, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL)
reveals("detail", shade(SHOP, 1.15), flat, (x0 + x1) / 2, -1e6, door and deep or inset)
for _, e in ipairs{ { 0, p, ml, 0 }, { w - p, w, 0, mr } } do
  S.slab("detail", e[1], e[2], 0.28, TOP, 0, 0.09, SHOP, e[3], e[4])
  S.slab("detail", e[1], e[2], 0, 0.28, 0, 0.12, SHOPL, e[3], e[4])
  S.slab("detail", e[1], e[2], TOP - 0.22, TOP, 0.09, 0.14, SHOPL, e[3], e[4])
end
S.mould("detail", { { 0, TOP - 0.02 }, { 0.12, TOP - 0.02 }, { 0.12, TOP + 0.03 }, { 0.17, TOP + 0.08 }, { 0.17, TOP + 0.10 }, { 0, TOP + 0.12 } }, 0, w, SHOPL, ml, mr)
if door then
  leaf(-math.min(deep, 0.18), SHOPL)
  -- glazed sides stand either side of the way in, a light over it
  bar("detail", x0 - 0.08, x0, 0, head + 0.06, 0, 0.05, SHOPL); bar("detail", x1, x1 + 0.08, 0, head + 0.06, 0, 0.05, SHOPL)
  bar("detail", x0 - 0.08, x1 + 0.08, head, head + 0.07, 0, 0.06, SHOPL)
  S.quad("lit", { x0, head + 0.12, 0.006 }, { x1, head + 0.12, 0.006 }, { x1, TOP - 0.08, 0.006 }, { x0, TOP - 0.08, 0.006 }, { 0, 0, 1 }, { 1.0, 0.82, 0.56 })
  for i = 1, 3 do local x = x0 + (x1 - x0) * i / 4; bar("detail", x - 0.015, x + 0.015, head + 0.10, TOP - 0.06, 0, 0.03, SHOPL) end
  for _, e in ipairs{ { p + 0.06, x0 - 0.14 }, { x1 + 0.14, w - p - 0.06 } } do
    if e[2] - e[1] > 0.15 then
      bar("detail", e[1], e[2], 0.14, 0.95, 0, 0.022, SHOPL)
      bar("detail", e[1], e[2], 1.05, TOP - 0.3, 0, 0.022, SHOPL)
    end
  end
  return S.model()
end
-- the window: a panelled riser, a moulded sill, slim posts, small panes along the top
local n = math.max(2, math.floor((x1 - x0) / 1.05 + 0.5))
local pw, bar1 = (x1 - x0) / n, head - 0.62
for i = 0, n - 1 do
  if sill > 0.3 then bar("detail", x0 + pw * i + 0.07, x0 + pw * (i + 1) - 0.07, 0.10, sill - 0.09, 0, 0.022, SHOPL) end
end
S.mould("detail", { { 0, sill - 0.05 }, { 0.07, sill - 0.04 }, { 0.07, sill + 0.01 }, { -inset, sill + 0.03 } }, x0, x1, SHOPL)
local zb, zf = -inset, -inset + 0.07
bar("detail", x0, x0 + 0.05, sill, head, zb, zf, SHOPL); bar("detail", x1 - 0.05, x1, sill, head, zb, zf, SHOPL)
bar("detail", x0, x1, head - 0.05, head, zb, zf, SHOPL, true)
bar("detail", x0, x1, bar1 - 0.035, bar1 + 0.035, zb, zf + 0.01, SHOPL, true)
for i = 1, n - 1 do bar("detail", x0 + pw * i - 0.03, x0 + pw * i + 0.03, sill, bar1, zb, zf, SHOPL) end
for i = 1, n * 3 - 1 do local x = x0 + pw * i / 3; bar("detail", x - 0.012, x + 0.012, bar1 + 0.035, head - 0.05, zb, zf - 0.03, SHOPL) end
if style % 2 == 1 then   -- an awning on its arms: canvas out over the pavement, a scalloped edge you walk under
  local CAN = ({ { 0.20, 0.33, 0.27 }, { 0.50, 0.13, 0.11 }, { 0.17, 0.23, 0.38 }, { 0.55, 0.42, 0.20 }, { 0.30, 0.30, 0.31 } })[tone + 1]
  local WHITE = { 0.80, 0.78, 0.72 }
  local yT, yB, out = TOP - 0.06, 2.62, 1.15
  local m = 10
  local s = w / m
  local dz, dy = out - 0.1, yB - yT
  local l = math.sqrt(dz * dz + dy * dy)
  for i = 0, m - 1 do
    local c = i % 2 == 0 and CAN or WHITE
    local l0, r0 = s * i, s * (i + 1)
    for _, k in ipairs{ 1, -1 } do     -- the top, and the underside you see from the pavement
      local off = k > 0 and 0.004 or 0
      S.quad("detail", { l0, yB + off, out }, { r0, yB + off, out }, { r0, yT + off, 0.1 }, { l0, yT + off, 0.1 }, { 0, dz / l * k, -dy / l * k }, shade(c, k > 0 and 1 or 0.7))
      S.quad("detail", { l0, yB - 0.20, out + off }, { r0, yB - 0.20, out + off }, { r0, yB, out + off }, { l0, yB, out + off }, { 0, 0, k }, shade(c, k > 0 and 1 or 0.7))
    end
  end
end
return S.model()
