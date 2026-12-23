-- ONE BAY OF A HOUSE (facade_kits.lua `house`, `porch_house`): siding, render or brick, with painted joinery.
--
-- `style` is the house's look:
--   colonial    six panes over six, louvred shutters on the street side, a pedimented front door
--   craftsman   broad flat casings, three narrow lights over one pane, a board between the storeys
--   farm        plain casings, two over two, a gabled hood over the door
--   cottage     casements, board shutters, a flower box here and there, a gabled hood
-- The grammar gives the bay's size and its opening and draws the pane itself, `inset` back. A window: under 330 triangles.
local F = require "facade_shapes"
local a = args or {}
local w, h = a.w or 3.5, a.h or 3.0
local kind, full = a.kind or "window", a.full ~= false
local wallMat, style = a.wall or "siding", a.style or "colonial"
local WALL, TRIM = a.color or { 0.8, 0.8, 0.75 }, a.trim or { 0.85, 0.84, 0.80 }
local look, storey = a.look or 0, a.storey or 1
local tone = math.floor(look / 4) % 5
local boards = wallMat == "siding" or wallMat == "wall"
local S, shade = F.maker(), F.shade
local o = { w = w, h = h, x0 = a.x0 or 1.1, x1 = a.x1 or (w - 1.1), sill = a.sill or 0.8, head = a.head or 2.3, rise = a.rise or 0,
            inset = a.inset or 0.12, depth = a.depth or 0.3, wallMat = wallMat, WALL = WALL, STONE = TRIM,
            left_end = a.left_end, right_end = a.right_end, ml = a.left_end and (a.left or 0) or 0, mr = a.right_end and (a.right or 0) or 0,
            quoins = a.quoins and not boards, leaf = a.leaf }
local x0, x1, head, rise = o.x0, o.x1, o.head, o.rise
local cx = (x0 + x1) / 2
local B = require("facade_openings")(S, o)
local bar = B.bar
-- the shutters and the front door
local PAINT = ({ { 0.09, 0.13, 0.12 }, { 0.12, 0.19, 0.30 }, { 0.33, 0.06, 0.06 }, { 0.10, 0.22, 0.15 }, { 0.42, 0.28, 0.08 } })[tone + 1]
local OAK = { 0.30, 0.19, 0.11 }
local ROOF = a.roof or { 0.40, 0.36, 0.34 }

-- the boards at the house's corners, and the one between two storeys
local function dress()
  if boards then
    if a.left_end and o.ml > 0.2 then S.slab("trim", 0, 0.13, 0, h, 0, 0.032, TRIM, o.ml, 0) end
    if a.right_end and o.mr > 0.2 then S.slab("trim", w - 0.13, w, 0, h, 0, 0.032, TRIM, 0, o.mr) end
  end
  if storey > 0 and (style == "craftsman" or boards) then
    S.slab("trim", 0, w, -0.11, 0.09, 0, 0.040, TRIM, o.ml, o.mr)
    if full then S.slab("trim", 0, w, 0.09, 0.115, 0, 0.065, TRIM, o.ml, o.mr) end
  end
  if full then B.corner(0, h) end
end

if kind == "blank" then
  S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL)
  dress()
  return S.model()
end

if kind ~= "window" then
  o.sill = 0
  local flat = { { x0, head }, { x1, head } }
  B.wall(wallMat, WALL, flat)
  dress()
  if not full then return S.model() end
  B.reveals("trim", shade(TRIM, 0.9), flat, cx, -1e6, o.depth)
  B.leaf(-math.min(o.depth, 0.18), PAINT)
  local plain = kind == "back_door" or style == "craftsman"
  if plain then                                       -- a casing, its head board wider than its sides
    for _, x in ipairs{ x0 - 0.12, x1 } do bar("trim", x, x + 0.12, 0, head, 0, 0.04, TRIM) end
    bar("trim", x0 - 0.18, x1 + 0.18, head, head + 0.17, 0, 0.055, TRIM)
    bar("trim", x0 - 0.22, x1 + 0.22, head + 0.17, head + 0.20, 0, 0.085, TRIM)
  elseif style == "colonial" then                     -- fluted pilasters, a frieze, a pointed pediment
    for _, x in ipairs{ x0 - 0.26, x1 + 0.04 } do
      S.slab("trim", x, x + 0.22, 0, head + 0.06, 0, 0.07, TRIM)
      S.slab("trim", x - 0.03, x + 0.25, 0, 0.24, 0, 0.10, TRIM)
      S.slab("trim", x - 0.03, x + 0.25, head - 0.04, head + 0.06, 0, 0.10, TRIM)
      for i = 0, 2 do S.quad("trim", { x + 0.045 + 0.05 * i, 0.32, 0.072 }, { x + 0.070 + 0.05 * i, 0.32, 0.072 }, { x + 0.070 + 0.05 * i, head - 0.12, 0.072 }, { x + 0.045 + 0.05 * i, head - 0.12, 0.072 }, { 0, 0, 1 }, shade(TRIM, 0.7)) end
    end
    local l, r, y = x0 - 0.34, x1 + 0.34, head + 0.24
    bar("trim", x0 - 0.28, x1 + 0.28, head + 0.06, y, 0, 0.08, TRIM)
    bar("trim", l, r, y, y + 0.06, 0, 0.18, TRIM)
    local ph = math.min(0.42, h - y - 0.20)
    if ph > 0.15 then
      S.put("trim", mesh.polygon({ { l + 0.06, y + 0.06, 0.06 }, { r - 0.06, y + 0.06, 0.06 }, { cx, y + ph, 0.06 } }, {}, { 0, 0, 1 }, shade(TRIM, 0.93)))
      for _, e in ipairs{ { l, cx, -1 }, { r, cx, 1 } } do   -- the two raking boards
        local d = math.sqrt((cx - l) ^ 2 + ph ^ 2)
        local nx, ny = ph / d * e[3], (cx - l) / d
        local ax, ay, bx, by = e[1], y + 0.06, cx, y + 0.06 + ph
        S.quad("trim", { ax, ay - 0.0, 0.18 }, { bx, by - 0.07, 0.18 }, { bx, by, 0.18 }, { ax, ay + 0.0001, 0.18 }, { 0, 0, 1 }, TRIM)
        S.quad("trim", { ax, ay, 0 }, { bx, by, 0 }, { bx, by, 0.18 }, { ax, ay, 0.18 }, { nx, ny, 0 }, TRIM)
        S.quad("trim", { ax, ay, 0.06 }, { bx, by - 0.07, 0.06 }, { bx, by - 0.07, 0.18 }, { ax, ay, 0.18 }, { -nx, -ny, 0 }, shade(TRIM, 0.85))
      end
    end
  else                                                -- farm, cottage: a casing, and a little gabled roof on two brackets
    for _, x in ipairs{ x0 - 0.12, x1 } do bar("trim", x, x + 0.12, 0, head + 0.14, 0, 0.04, TRIM) end
    bar("trim", x0, x1, head, head + 0.14, 0, 0.04, TRIM)
    local l, r, y, out = x0 - 0.38, x1 + 0.38, head + 0.22, 0.85
    local ph = math.min(0.55, h - y - 0.12)
    if ph > 0.2 then
      local d = math.sqrt((cx - l) ^ 2 + ph ^ 2)
      for _, e in ipairs{ { l, -1 }, { r, 1 } } do
        local nx, ny = ph / d * e[2], (cx - l) / d
        S.quad("shingle", { e[1], y + 0.05, 0 }, { cx, y + 0.05 + ph, 0 }, { cx, y + 0.05 + ph, out }, { e[1], y + 0.05, out }, { nx, ny, 0 }, ROOF)
        S.quad("trim", { e[1], y - 0.03, 0 }, { cx, y - 0.03 + ph, 0 }, { cx, y - 0.03 + ph, out }, { e[1], y - 0.03, out }, { -nx, -ny, 0 }, shade(TRIM, 0.85))
        S.quad("trim", { e[1], y - 0.03, out }, { cx, y - 0.03 + ph, out }, { cx, y + 0.05 + ph, out }, { e[1], y + 0.05, out }, { 0, 0, 1 }, TRIM)
        S.quad("trim", { e[1], y - 0.03, 0 }, { e[1], y + 0.05, 0 }, { e[1], y + 0.05, out }, { e[1], y - 0.03, out }, { e[2], 0, 0 }, TRIM)
      end
      S.put(wallMat, mesh.polygon({ { l + 0.10, y, out - 0.08 }, { r - 0.10, y, out - 0.08 }, { cx, y + ph * 0.86, out - 0.08 } }, {}, { 0, 0, 1 }, WALL))
      S.slab("trim", l + 0.06, r - 0.06, y - 0.09, y, out - 0.16, out - 0.04, TRIM)
      for _, x in ipairs{ l + 0.08, r - 0.18 } do
        S.slab("trim", x, x + 0.10, y - 0.09, y, 0, out - 0.16, TRIM)
        S.plate("trim", { { 0, y - 0.72 }, { 0.09, y - 0.72 }, { out - 0.18, y - 0.18 }, { out - 0.10, y - 0.09 }, { 0, y - 0.09 } }, x + 0.015, x + 0.085, TRIM)
      end
    end
  end
  if kind == "door" then                              -- the lamp by the door
    local x = x1 + 0.42
    S.slab("lit", x - 0.05, x + 0.05, 1.72, 1.92, 0.06, 0.16, { 1.0, 0.80, 0.52 })
    S.slab("detail", x - 0.075, x + 0.075, 1.92, 1.97, 0, 0.19, { 0.04, 0.04, 0.045 })
  end
  return S.model()
end

-- A WINDOW
local pts, _, cy = F.arch(x0, x1, head, rise, full and 8 or 4)
local spring = pts[1][2]
B.wall(wallMat, WALL, pts)
dress()
local shutter = (style == "colonial" and a.front) or style == "cottage"
if not full then
  if rise == 0 then
    bar("trim", x0 - 0.11, x1 + 0.11, head, head + 0.13, 0, 0.04, TRIM)
    if not shutter then for _, x in ipairs{ x0 - 0.11, x1 } do S.quad("trim", { x, o.sill, 0.035 }, { x + 0.11, o.sill, 0.035 }, { x + 0.11, head, 0.035 }, { x, head, 0.035 }, { 0, 0, 1 }, TRIM) end end
  end
  bar("trim", x0 - 0.13, x1 + 0.13, o.sill - 0.06, o.sill, 0, 0.07, TRIM)
  if shutter then
    local sw = math.min((x1 - x0) / 2, x0 - 0.17)
    if sw > 0.25 then for _, l in ipairs{ x0 - 0.12 - sw, x1 + 0.12 } do S.quad("detail", { l, o.sill, 0.045 }, { l + sw, o.sill, 0.045 }, { l + sw, spring, 0.045 }, { l, spring, 0.045 }, { 0, 0, 1 }, PAINT) end end
  end
  return S.model()
end
B.reveals("trim", shade(TRIM, 0.88), pts, cx, cy, o.inset)
-- the casing: sides, head, sill and the apron under it
local side = style == "craftsman" and 0.14 or 0.11
if rise > 0 then B.ring(pts, cx, cy, side, "trim", TRIM, false, look) end
for _, x in ipairs{ x0 - side, x1 } do bar("trim", x, x + side, o.sill, spring, 0, 0.036, TRIM) end
if rise == 0 then
  local hh = style == "craftsman" and 0.18 or 0.13
  local e = style == "craftsman" and 0.06 or 0
  bar("trim", x0 - side - e, x1 + side + e, head, head + hh, 0, style == "craftsman" and 0.055 or 0.038, TRIM)
  bar("trim", x0 - side - e - 0.03, x1 + side + e + 0.03, head + hh, head + hh + 0.03, 0, 0.085, TRIM)
end
bar("trim", x0 - side - 0.04, x1 + side + 0.04, o.sill - 0.045, o.sill, 0, 0.085, TRIM)
S.quad("trim", { x0, o.sill + 0.004, -o.inset }, { x1, o.sill + 0.004, -o.inset }, { x1, o.sill + 0.001, 0.02 }, { x0, o.sill + 0.001, 0.02 }, { 0, 1, 0 }, TRIM)
if style ~= "cottage" then bar("trim", x0 - side, x1 + side, o.sill - 0.13, o.sill - 0.045, 0, 0.03, TRIM) end

local JOIN = tone == 1 and { 0.10, 0.11, 0.11 } or { 0.86, 0.85, 0.82 }
if style == "cottage" then
  B.casements(pts, cy, JOIN, 3)
  B.shutters(spring - 0.01, PAINT, false, side + 0.01)
  B.flowers((a.variant or 0) + 0.3, storey + look, 0.62, { 0.80, 0.78, 0.72 }, tone)
else
  B.sashes(pts, cy, JOIN, style == "farm", a.variant or 0, storey, look)
  local zb, zf, l, r = -o.inset, -o.inset * 0.35 - 0.03, x0 + 0.055, x1 - 0.055
  local mid, top = o.sill + (spring - o.sill) * 0.5, spring - (rise > 0 and 0.03 or 0.055)
  local function up(x, y0, y1) bar("detail", x - 0.011, x + 0.011, y0, y1, zb, zf, JOIN) end
  if style == "craftsman" then
    for i = 1, 3 do up(l + (r - l) * i / 4, mid + 0.025, top) end
  elseif style == "colonial" then                     -- six over six
    for i = 1, 2 do up(l + (r - l) * i / 3, mid + 0.025, top); up(l + (r - l) * i / 3, o.sill + 0.12, mid - 0.025) end
    for _, y in ipairs{ (mid + top) / 2, (o.sill + 0.12 + mid) / 2 } do bar("detail", l, r, y - 0.011, y + 0.011, zb, zf, JOIN, true) end
  else up(cx, o.sill + 0.12, mid - 0.025) end
  if shutter then B.shutters(spring - 0.01, PAINT, true, side + 0.01) end
end
return S.model()
