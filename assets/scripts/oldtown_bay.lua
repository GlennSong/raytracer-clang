-- ONE BAY OF AN OLD-TOWN BUILDING (facade_kits.lua `old_town`): houses, grand houses and cafes under tiled roofs.
--
-- `style` is the building's look, named in the kit's list:
--   french    tall casements in a moulded stone casing, louvred shutters, iron balconies on the first floor
--   plaster   a smooth painted band round the window, board shutters, a tiled sill, a flower box here and there
--   stone     a stone storey at the street; casings with ears and, on the first floor, a pediment
--   timber    a plastered or bare street storey, and over it the house's own oak frame with its braces
-- Balconies and pediments are for the street (`front`). The grammar gives the bay's size and its opening and draws the pane itself, `inset` back. A window: under 450
-- triangles, the first floor's (balcony, pediment) under 800.
local F = require "facade_shapes"
local a = args or {}
local w, h = a.w or 3.5, a.h or 3.2
local kind, full = a.kind or "window", a.full ~= false
local wallMat, style = a.wall or "stucco", a.style or "french"
local WALL, STONE = a.color or { 0.78, 0.68, 0.5 }, a.trim or { 0.78, 0.74, 0.65 }
local look, storey = a.look or 0, a.storey or 1
local tone = math.floor(look / 4) % 5
local S, shade, roll = F.maker(), F.shade, F.roll
local o = { w = w, h = h, x0 = a.x0 or 1.15, x1 = a.x1 or (w - 1.15), sill = a.sill or 0.6, head = a.head or 2.6, rise = a.rise or 0,
            inset = a.inset or 0.12, depth = a.depth or 0.3, wallMat = wallMat, WALL = WALL, STONE = STONE,
            left_end = a.left_end, right_end = a.right_end, ml = a.left_end and (a.left or 0) or 0, mr = a.right_end and (a.right or 0) or 0,
            quoins = a.quoins and (style == "french" or style == "stone" and storey > 0), leaf = a.leaf }
local x0, x1, head, rise = o.x0, o.x1, o.head, o.rise
local cx = (x0 + x1) / 2
local B = require("facade_openings")(S, o)
local bar = B.bar

local PAINT = ({ { 0.13, 0.24, 0.19 }, { 0.20, 0.32, 0.42 }, { 0.36, 0.13, 0.09 }, { 0.42, 0.46, 0.38 }, { 0.25, 0.17, 0.11 } })[tone + 1]
local JOIN = ({ { 0.84, 0.82, 0.76 }, { 0.84, 0.83, 0.80 }, { 0.80, 0.75, 0.64 }, { 0.84, 0.82, 0.76 }, { 0.30, 0.21, 0.14 } })[tone + 1]
local OAK = ({ { 0.115, 0.075, 0.050 }, { 0.17, 0.115, 0.075 }, { 0.09, 0.065, 0.05 }, { 0.22, 0.10, 0.07 }, { 0.14, 0.10, 0.07 } })[tone + 1]
local BAND = shade(WALL, 1.0)
for i = 1, 3 do BAND[i] = math.min(0.88, WALL[i] * 0.45 + 0.47) end   -- the painted band: the wall's own colour, much paler
local street = storey == 0

-- THE OAK FRAME of one bay: posts, plates and rails, a stud each side of the window, a brace in each lower corner
local function frame(wins)
  local z = 0.035
  local function beam(xa, xb, y0, y1, zf) bar("wood", xa, xb, y0, y1, 0, zf or z, shade(OAK, 0.88 + 0.24 * roll(xa * 3.7 + y0, look))) end
  local function brace(xa, ya, xb, yb, t)   -- a leaning timber, t across
    local dx, dy = xb - xa, yb - ya
    local l = math.sqrt(dx * dx + dy * dy)
    local nx, ny = -dy / l * t / 2, dx / l * t / 2
    local p = { { xa - nx, ya - ny }, { xb - nx, yb - ny }, { xb + nx, yb + ny }, { xa + nx, ya + ny } }
    local zz = z - 0.006
    S.quad("wood", { p[1][1], p[1][2], zz }, { p[2][1], p[2][2], zz }, { p[3][1], p[3][2], zz }, { p[4][1], p[4][2], zz }, { 0, 0, 1 }, shade(OAK, 0.95))
    if not full then return end
    for _, s in ipairs{ { p[1], p[2], -1 }, { p[4], p[3], 1 } } do
      S.quad("wood", { s[1][1], s[1][2], 0 }, { s[2][1], s[2][2], 0 }, { s[2][1], s[2][2], zz }, { s[1][1], s[1][2], zz }, { nx / t * 2 * s[3], ny / t * 2 * s[3], 0 }, shade(OAK, 0.8))
    end
  end
  local pw = 0.10                                   -- half the post two bays share
  beam(0, w, 0, 0.20, z + 0.02); beam(0, w, h - 0.17, h, z + 0.01)
  beam(0, a.left_end and 0.20 or pw, 0.20, h - 0.17); beam(w - (a.right_end and 0.20 or pw), w, 0.20, h - 0.17)
  -- the corner post shows its other side round the corner: the plates run on to meet the next wall's
  if a.left_end and o.ml > 0.2 then S.slab("wood", 0, 0.05, 0, h, 0, z, OAK, o.ml, 0) end
  if a.right_end and o.mr > 0.2 then S.slab("wood", w - 0.05, w, 0, h, 0, z, OAK, 0, o.mr) end
  if not wins then
    local n = math.max(1, math.floor(w / 1.2))
    for i = 1, n do local x = w * i / (n + 1); beam(x - 0.08, x + 0.08, 0.20, h - 0.17) end
    beam(0.10, w - 0.10, h * 0.5 - 0.08, h * 0.5 + 0.08, z - 0.01)
    return
  end
  local sl, sr = x0 - 0.17, x1 + 0.17
  beam(sl, x0, 0.20, h - 0.17); beam(x1, sr, 0.20, h - 0.17)
  beam(x0, x1, o.sill - 0.15, o.sill, z + 0.03); beam(x0, x1, head, head + 0.15)
  beam(0.10, sl, o.sill - 0.15, o.sill, z - 0.01); beam(sr, w - 0.10, o.sill - 0.15, o.sill, z - 0.01)
  if sl > 0.55 then
    if (a.variant or 0) % 2 == 0 then   -- from the post's foot up to the stud
      brace(0.16, o.sill + 0.05, sl - 0.05, h - 0.24, 0.14); brace(w - 0.16, o.sill + 0.05, sr + 0.05, h - 0.24, 0.14)
    else                                -- a saltire: two crossing
      brace(0.16, o.sill + 0.05, sl - 0.05, h - 0.24, 0.12); brace(sl - 0.05, o.sill + 0.05, 0.16, h - 0.24, 0.12)
      brace(w - 0.16, o.sill + 0.05, sr + 0.05, h - 0.24, 0.12); brace(sr + 0.05, o.sill + 0.05, w - 0.16, h - 0.24, 0.12)
    end
  end
  if full then   -- the ends of the floor's joists under the plate
    local n = math.floor(w / 0.70 + 0.5)
    for i = 0, n - 1 do local x = (i + 0.5) * w / n; 
      S.quad("wood", { x - 0.07, -0.17, 0.13 }, { x + 0.07, -0.17, 0.13 }, { x + 0.07, 0, 0.13 }, { x - 0.07, 0, 0.13 }, { 0, 0, 1 }, shade(OAK, 0.9))
      S.quad("wood", { x - 0.07, -0.17, 0 }, { x + 0.07, -0.17, 0 }, { x + 0.07, -0.17, 0.13 }, { x - 0.07, -0.17, 0.13 }, { 0, -1, 0 }, shade(OAK, 0.7))
      S.quad("wood", { x - 0.07, 0, 0 }, { x + 0.07, 0, 0 }, { x + 0.07, 0, 0.13 }, { x - 0.07, 0, 0.13 }, { 0, 1, 0 }, shade(OAK, 0.8))
      for _, e in ipairs{ -1, 1 } do S.quad("wood", { x + 0.07 * e, -0.17, 0 }, { x + 0.07 * e, 0, 0 }, { x + 0.07 * e, 0, 0.13 }, { x + 0.07 * e, -0.17, 0.13 }, { e, 0, 0 }, shade(OAK, 0.75)) end
    end
  end
end
-- a storey of stone blocks at the street: courses with a groove between, either side of the opening
local function blocks(y1, top, gap)   -- (`gap`: the room its lintel stones take each side, over the opening)
  local n = math.max(3, math.floor(y1 / 0.42 + 0.5))
  local d = y1 / n
  for i = 0, n - 1 do
    local b, t = d * i + 0.014, d * (i + 1) - 0.014
    local inOpening = b < top and t > o.sill
    local function run(l, r, m0, m1)
      if r - l < 0.03 then return end
      if full then S.slab("trim", l, r, b, t, 0, 0.05, STONE, m0, m1) else S.quad("trim", { l, b, 0.03 }, { r, b, 0.03 }, { r, t, 0.03 }, { l, t, 0.03 }, { 0, 0, 1 }, STONE) end
    end
    if inOpening then local g = t > head and gap or 0.02; run(0, x0 - g, o.ml, 0); run(x1 + g, w, 0, o.mr) else run(0, w, o.ml, o.mr) end
  end
end

if kind == "shop" or kind == "shop_door" or (kind == "door" and a.retail) then
  if not full then
    if kind ~= "shop" then o.sill = 0 end
    B.wall("detail", PAINT, F.arch(x0, x1, head, 0), 0, 0, w, 0, 3.45)
    S.quad(wallMat, { 0, 3.45, 0 }, { w, 3.45, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL)
    return S.model()
  end
  require("facade_shopfront")(S, B, o, { door = kind ~= "shop", paint = PAINT, awning = style == "french" or style == "plaster", tone = tone })
  return S.model()
end

if kind == "blank" then
  S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL)
  if style == "timber" and not street then frame(false) elseif style == "stone" and street then o.sill = 1e6; blocks(h - 0.35, -1) end
  if full then B.corner(0, h) end
  return S.model()
end

if kind == "door" or kind == "back_door" then
  o.sill = 0
  local flat = { { x0, head }, { x1, head } }
  B.wall(wallMat, WALL, flat)
  if style == "stone" and street then blocks(h - 0.35, head + 0.25) end
  if not full then return S.model() end
  local z = style == "stone" and street and 0.05 or 0
  B.reveals(wallMat, shade(WALL, 0.8), flat, cx, -1e6, o.depth, z)
  B.corner(0, h)
  B.leaf(-math.min(o.depth, 0.18), PAINT)
  if kind == "back_door" then bar("trim", x0 - 0.12, x1 + 0.12, head, head + 0.18, 0, 0.06, STONE); return S.model() end
  if style == "timber" then      -- two oak posts, a lintel, and a little tiled roof on struts
    for _, x in ipairs{ x0 - 0.20, x1 + 0.02 } do
      S.slab("wood", x, x + 0.18, 0, head + 0.04, 0, 0.08, OAK)
      S.plate("wood", { { 0.08, head - 0.45 }, { 0.16, head - 0.45 }, { 0.62, head + 0.20 }, { 0.62, head + 0.28 }, { 0.08, head + 0.28 } }, x + 0.04, x + 0.14, OAK)
    end
    S.slab("wood", x0 - 0.24, x1 + 0.24, head + 0.04, head + 0.26, 0, 0.10, OAK)
  elseif style == "plaster" then -- the painted band, wider at a door
    for _, x in ipairs{ x0 - 0.18, x1 } do bar(wallMat, x, x + 0.18, 0, head + 0.18, 0, 0.025, BAND) end
    bar(wallMat, x0, x1, head, head + 0.18, 0, 0.025, BAND)
  else                           -- stone: a casing with a keystone, a flat hood on two consoles
    for _, x in ipairs{ x0 - 0.22, x1 } do bar("trim", x, x + 0.22, 0, head + 0.20, 0, z + 0.07, STONE) end
    bar("trim", x0, x1, head, head + 0.20, 0, z + 0.07, STONE)
    for _, x in ipairs{ x0 - 0.20, x1 + 0.04 } do
      S.plate("trim", { { 0, head + 0.20 }, { z + 0.12, head + 0.22 }, { 0.36, head + 0.44 }, { 0.36, head + 0.50 }, { 0, head + 0.50 } }, x, x + 0.16, STONE)
    end
    S.mould("trim", { { 0, head + 0.50 }, { 0.44, head + 0.50 }, { 0.44, head + 0.55 }, { 0.50, head + 0.62 }, { 0.50, head + 0.65 }, { 0, head + 0.74 } }, x0 - 0.34, x1 + 0.34, STONE, 0, 0, true)
  end
  if style == "timber" or style == "plaster" then   -- the porch roof: tiles, their underside boards
    local yb, yt, out = head + 0.30, head + 0.72, 0.78
    local l = math.sqrt(out * out + (yt - yb) ^ 2)
    local TILE = { 0.42, 0.20, 0.13 }
    S.quad("trim", { x0 - 0.40, yb, out }, { x1 + 0.40, yb, out }, { x1 + 0.40, yt, 0 }, { x0 - 0.40, yt, 0 }, { 0, out / l, (yt - yb) / l }, TILE)
    S.quad("wood", { x0 - 0.40, yb - 0.05, out }, { x1 + 0.40, yb - 0.05, out }, { x1 + 0.40, yt - 0.05, 0 }, { x0 - 0.40, yt - 0.05, 0 }, { 0, -out / l, -(yt - yb) / l }, OAK)
    S.quad("trim", { x0 - 0.40, yb - 0.05, out }, { x1 + 0.40, yb - 0.05, out }, { x1 + 0.40, yb, out }, { x0 - 0.40, yb, out }, { 0, 0, 1 }, shade(TILE, 0.8))
    for _, e in ipairs{ { x0 - 0.40, -1 }, { x1 + 0.40, 1 } } do
      S.quad("trim", { e[1], yb - 0.05, out }, { e[1], yb, out }, { e[1], yt, 0 }, { e[1], yt - 0.05, 0 }, { e[2], 0, 0 }, shade(TILE, 0.8))
    end
    local n = 9                  -- the rolls of the tiles
    for i = 0, n do
      local x = x0 - 0.38 + (x1 - x0 + 0.76) * i / n
      S.quad("trim", { x - 0.035, yb, out + 0.01 }, { x, yb + 0.045, out + 0.01 }, { x, yt + 0.045, 0 }, { x - 0.035, yt, 0 }, { -0.78, 0.55, 0.30 }, shade(TILE, 1.12))
      S.quad("trim", { x, yb + 0.045, out + 0.01 }, { x + 0.035, yb, out + 0.01 }, { x + 0.035, yt, 0 }, { x, yt + 0.045, 0 }, { 0.78, 0.55, 0.30 }, shade(TILE, 1.12))
    end
    if style == "plaster" then
      for _, x in ipairs{ x0 - 0.34, x1 + 0.24 } do
        S.plate("wood", { { 0, head - 0.30 }, { 0.07, head - 0.30 }, { 0.62, head + 0.24 }, { 0.62, head + 0.30 }, { 0, head + 0.30 } }, x, x + 0.10, OAK)
      end
    end
  end
  S.slab("lit", x1 + 0.30, x1 + 0.44, head - 0.42, head - 0.18, 0.08, 0.22, { 1.0, 0.80, 0.52 })   -- the lantern by the door
  S.slab("detail", x1 + 0.28, x1 + 0.46, head - 0.18, head - 0.14, 0, 0.24, { 0.04, 0.04, 0.04 })
  return S.model()
end

-- A WINDOW
local pts, _, cy = F.arch(x0, x1, head, rise, full and 8 or 4)
local spring = pts[1][2]
local timbered = style == "timber" and not street
local proud = style == "stone" and street and 0.05 or 0
B.wall(wallMat, WALL, pts)
if style == "stone" and street then blocks(h - 0.35, head + 0.30, rise == 0 and 0.17 or 0.02) end
if timbered then frame(true) end
if not full then   -- from far off: the wall, its opening, the shutters' colour, the sill
  if style == "french" or style == "plaster" then
    local sw = math.min((x1 - x0) / 2, x0 - 0.1)
    for _, l in ipairs{ x0 - 0.03 - sw, x1 + 0.03 } do S.quad("detail", { l, o.sill, 0.04 }, { l + sw, o.sill, 0.04 }, { l + sw, spring, 0.04 }, { l, spring, 0.04 }, { 0, 0, 1 }, PAINT) end
  elseif style == "stone" and not street then
    bar("trim", x0 - 0.16, x1 + 0.16, head + 0.02, head + 0.30, 0, 0.12, STONE)
  end
  if not timbered then bar("trim", x0 - 0.1, x1 + 0.1, o.sill - 0.12, o.sill, 0, 0.08, STONE) end
  return S.model()
end
B.reveals(wallMat, shade(WALL, 0.86), pts, cx, cy, o.inset, proud)
B.corner(0, h)
if timbered then
  B.casements(pts, cy, JOIN, 4)
  return S.model()
end
-- the sill
local SILL = style == "plaster" and { 0.46, 0.23, 0.15 } or STONE
bar("trim", x0 - 0.10, x1 + 0.10, o.sill - 0.10, o.sill - 0.012, 0, 0.10 + proud, SILL)
S.quad("trim", { x0, o.sill + 0.006, -o.inset }, { x1, o.sill + 0.006, -o.inset }, { x1, o.sill - 0.012, 0.10 + proud }, { x0, o.sill - 0.012, 0.10 + proud }, { 0, 1, 0 }, SILL)
B.casements(pts, cy, JOIN, 3)

if style == "french" then
  local t = 0.12                                    -- the casing, under the shutters' edge
  if rise > 0 then B.ring(pts, cx, cy, 0.15, "trim", STONE, false, look)
  else
    bar("trim", x0 - t, x1 + t, head, head + 0.16, 0, 0.05, STONE)
    S.mould("trim", { { 0, head + 0.16 }, { 0.12, head + 0.17 }, { 0.12, head + 0.21 }, { 0.15, head + 0.24 }, { 0, head + 0.29 } }, x0 - t - 0.05, x1 + t + 0.05, STONE, 0, 0, true)
  end
  S.put("trim", mesh.block({ { cx - 0.07, head - 0.02, 0 }, { cx + 0.07, head - 0.02, 0 }, { cx + 0.07, head - 0.02, 0.08 }, { cx - 0.07, head - 0.02, 0.08 } },
                           { { cx - 0.10, head + 0.20, 0 }, { cx + 0.10, head + 0.20, 0 }, { cx + 0.10, head + 0.20, 0.09 }, { cx - 0.10, head + 0.20, 0.09 } }, STONE))
  B.shutters(spring - 0.01, PAINT, true)
  if storey == 1 and a.front then B.balcony(x0 - 0.35, x1 + 0.35, 0.48, STONE) end
elseif style == "plaster" or style == "timber" then
  local t = 0.14
  if rise > 0 then B.ring(pts, cx, cy, t, wallMat, BAND, false, look) else bar(wallMat, x0 - t, x1 + t, head, head + t, 0, 0.022, BAND) end
  for _, x in ipairs{ x0 - t, x1 } do bar(wallMat, x, x + t, o.sill, spring, 0, 0.022, BAND) end
  B.shutters(spring - 0.01, style == "timber" and OAK or PAINT, false, 0.06)
  if roll((a.variant or 0) + 0.3, storey + look) > 0.62 then   -- a flower box on the sill
    local yb, zb = o.sill - 0.012, 0.02
    bar("wood", x0 + 0.06, x1 - 0.06, yb, yb + 0.17, zb, 0.24, OAK)
    local n = 5
    for i = 0, n - 1 do
      local r = 0.09 + 0.045 * roll(i, look + storey)
      local c, y, z = x0 + 0.12 + (x1 - x0 - 0.24) * (i + 0.5) / n, yb + 0.17 + r * 0.45, 0.13 + 0.05 * (roll(i, 5.1) - 0.5)
      local G = i % 3 == 1 and ({ { 0.62, 0.05, 0.06 }, { 0.70, 0.20, 0.32 }, { 0.75, 0.62, 0.58 } })[tone % 3 + 1] or shade({ 0.075, 0.16, 0.04 }, 0.8 + 0.7 * roll(i, 2.2))
      local top, k = { c, y + r, z }, {}
      for j = 0, 3 do local t0 = j * 2 * math.pi / 4 + i; k[j + 1] = { c + math.cos(t0) * r * 1.2, y - 0.3 * r * roll(i, j), z + math.sin(t0) * r } end
      for j = 1, 4 do                                 -- a tuft: four leaves to a point, four hanging under them
        local p, q = k[j], k[j % 4 + 1]
        local mx, mz = (p[1] + q[1]) / 2 - c, (p[3] + q[3]) / 2 - z
        local l = math.sqrt(mx * mx + mz * mz)
        S.put("detail", mesh.polygon({ p, q, top }, {}, { mx / l * 0.7, 0.71, mz / l * 0.7 }, shade(G, 0.9 + 0.3 * roll(j, i))))
        S.put("detail", mesh.polygon({ p, q, { c, y - r * 0.7, z } }, {}, { mx / l * 0.7, -0.71, mz / l * 0.7 }, shade(G, 0.6)))
      end
    end
  end
else   -- stone: a casing with ears, and over it a hood, a pediment on the first floor (pointed and round by turns)
  if street then
    if rise == 0 then
      local n = 5                                     -- the lintel's wedge stones
      for i = 0, n - 1 do
        local l0, l1 = x0 + (x1 - x0) * i / n, x0 + (x1 - x0) * (i + 1) / n
        local t0, t1 = l0 + (l0 - cx) * 0.22, l1 + (l1 - cx) * 0.22
        local z = i == 2 and 0.10 or 0.06
        S.put("trim", mesh.block({ { l0 + 0.006, head, 0 }, { l1 - 0.006, head, 0 }, { l1 - 0.006, head, z }, { l0 + 0.006, head, z } },
                                 { { t0 + 0.006, head + 0.34, 0 }, { t1 - 0.006, head + 0.34, 0 }, { t1 - 0.006, head + 0.34, z }, { t0 + 0.006, head + 0.34, z } }, STONE))
      end
    else B.ring(pts, cx, cy, 0.22, "trim", STONE, false, look) end
    return S.model()
  end
  if rise > 0 then
    B.ring(pts, cx, cy, 0.16, "trim", STONE, false, look)
    for _, x in ipairs{ x0 - 0.16, x1 } do bar("trim", x, x + 0.16, o.sill, spring, 0, 0.05, STONE) end
  else
    for _, x in ipairs{ x0 - 0.16, x1 } do bar("trim", x, x + 0.16, o.sill, head, 0, 0.05, STONE) end
    bar("trim", x0 - 0.22, x1 + 0.22, head, head + 0.17, 0, 0.055, STONE)
    local y, l, r = head + 0.17, x0 - 0.30, x1 + 0.30
    S.mould("trim", { { 0, y }, { 0.14, y + 0.01 }, { 0.14, y + 0.05 }, { 0.19, y + 0.09 }, { 0.19, y + 0.11 }, { 0, y + 0.13 } }, l, r, STONE, 0, 0, true)
    if storey == 1 and a.front and h - y > 0.42 then
      local yb, ph = y + 0.11, math.min(0.34, h - y - 0.14)
      local k, top = {}, {}
      local n = (a.variant or 0) % 2 == 0 and 2 or 8
      for i = 0, n do
        local t = i / n
        top[i + 1] = { l + (r - l) * t, yb + (n == 2 and ph * (1 - math.abs(2 * t - 1)) or ph * math.sin(math.pi * t) ^ 0.8) }
      end
      for i = 1, n do                                 -- the raking course, out as far as the hood, and the field behind it
        local p, q = top[i], top[i + 1]
        local dx, dy = q[1] - p[1], q[2] - p[2]
        local d = math.sqrt(dx * dx + dy * dy)
        local t = 0.07
        S.quad("trim", { p[1], p[2] - 0.0, 0.17 }, { q[1], q[2], 0.17 }, { q[1], q[2] + t, 0.17 }, { p[1], p[2] + t, 0.17 }, { 0, 0, 1 }, STONE)
        S.quad("trim", { p[1], p[2] + t, 0 }, { q[1], q[2] + t, 0 }, { q[1], q[2] + t, 0.17 }, { p[1], p[2] + t, 0.17 }, { -dy / d, dx / d, 0 }, STONE)
        S.quad("trim", { p[1], p[2], 0.05 }, { q[1], q[2], 0.05 }, { q[1], q[2], 0.17 }, { p[1], p[2], 0.17 }, { dy / d, -dx / d, 0 }, STONE)
        if math.max(p[2], q[2]) - yb > 1e-3 then
          local ring = { { p[1], yb, 0.05 }, { q[1], yb, 0.05 } }
          if q[2] - yb > 1e-3 then ring[#ring + 1] = { q[1], q[2], 0.05 } end
          if p[2] - yb > 1e-3 then ring[#ring + 1] = { p[1], p[2], 0.05 } end
          S.put("trim", mesh.polygon(ring, {}, { 0, 0, 1 }, shade(STONE, 0.92)))
        end
      end
    end
  end
  for _, x in ipairs{ x0 - 0.12, x1 - 0.02 } do     -- the sill's two little brackets
    S.plate("trim", { { 0, o.sill - 0.30 }, { 0.05, o.sill - 0.28 }, { 0.09, o.sill - 0.10 }, { 0, o.sill - 0.10 } }, x, x + 0.14, STONE)
  end
end
return S.model()
