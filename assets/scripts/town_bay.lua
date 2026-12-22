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

local o = { w = w, h = h, x0 = x0, x1 = x1, sill = sill, head = head, rise = rise, inset = inset, depth = a.depth or 0.3, wallMat = wallMat, WALL = WALL,
            STONE = STONE, left_end = a.left_end, right_end = a.right_end, ml = ml, mr = mr, quoins = a.quoins and style ~= 3, leaf = a.leaf }
local B = require("facade_openings")(S, o)
local wall, reveals, bar, corner = B.wall, B.reveals, B.bar, B.corner

if not full then   -- from far off: the wall, its opening, the sill and the lintel
  local pts = F.arch(x0, x1, head, rise, 4)
  if kind == "blank" then S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL); return S.model() end
  local shopish = kind == "shop" or kind == "shop_door"
  if kind == "door" or kind == "shop_door" or kind == "back_door" then sill, o.sill = 0, 0 end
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
    B.ring(pts, cx, cy, t, mat, col, style == 1, look)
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
  B.sashes(pts, cy, SASH, tone % 2 == 0, a.variant or 0, a.storey or 1, look)
  return S.model()
end

local flat = { { x0, head }, { x1, head } }
local deep = a.depth or 0.3
if kind == "back_door" or kind == "door" and not a.retail then
  sill, o.sill = 0, 0
  wall(wallMat, WALL, flat)
  reveals(wallMat, shade(WALL, 0.8), flat, (x0 + x1) / 2, -1e6, deep)
  corner(0, h)
  B.leaf(-math.min(deep, 0.18), SHOP)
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

require("facade_shopfront")(S, B, o, { door = kind == "shop_door" or kind == "door", paint = SHOP, awning = style % 2 == 1, tone = tone })
return S.model()
