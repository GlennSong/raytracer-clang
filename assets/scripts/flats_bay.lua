-- ONE BAY OF A MODERN BLOCK OF FLATS (facade_kits.lua `flats`): condos and terraces with real balconies.
--
-- `style` is the building's look:
--   render   smooth pale render, a coloured panel beside each window, glass balconies
--   timber   render and boarding by turns, balconies of flat bars
--   brick    brick walls, black windows, balconies of thin uprights
-- `opens`: the opening is a pair of glass doors; `balcony`: the depth of the balcony they open onto (0: a roof is there), its
-- ends `balcony_side` in from the bay's. A door people use (`leaf` false) is hung, not drawn. Under 700 triangles a bay.
local F = require "facade_shapes"
local a = args or {}
local w, h = a.w or 3.5, a.h or 3.2
local kind, full = a.kind or "window", a.full ~= false
local style, wallMat = a.style or "render", a.wall or "stucco"
local WALL, STONE = a.color or { 0.8, 0.78, 0.74 }, a.trim or { 0.6, 0.6, 0.6 }
local look = a.look or 0
local DEEP, SIDE = a.balcony or 0, a.balcony_side or 0.35
local tone = math.floor(look / 4) % 5
local S, shade = F.maker(), F.shade
local o = { w = w, h = h, x0 = a.x0 or 0.75, x1 = a.x1 or (w - 0.75), sill = a.sill or 0.8, head = a.head or 2.6, rise = 0,
            inset = a.inset or 0.12, depth = a.depth or 0.3, wallMat = wallMat, WALL = WALL, STONE = STONE,
            left_end = a.left_end, right_end = a.right_end, ml = a.left_end and (a.left or 0) or 0, mr = a.right_end and (a.right or 0) or 0, leaf = a.leaf }
local x0, x1, sill, head, inset = o.x0, o.x1, o.sill, o.head, o.inset
local B = require("facade_openings")(S, o)
local bar = B.bar
local METAL = style == "render" and ({ { 0.09, 0.10, 0.11 }, { 0.62, 0.63, 0.63 }, { 0.10, 0.10, 0.10 }, { 0.30, 0.31, 0.32 }, { 0.12, 0.10, 0.09 } })[tone + 1] or { 0.055, 0.057, 0.06 }
local ACCENT = ({ { 0.22, 0.27, 0.31 }, { 0.44, 0.28, 0.15 }, { 0.30, 0.34, 0.27 }, { 0.40, 0.18, 0.11 }, { 0.36, 0.35, 0.33 } })[tone + 1]
local WOOD = ({ { 0.34, 0.20, 0.105 }, { 0.42, 0.27, 0.15 }, { 0.26, 0.16, 0.10 }, { 0.38, 0.32, 0.25 }, { 0.30, 0.17, 0.09 } })[tone + 1]
local flat = { { x0, head }, { x1, head } }
local doorish = kind == "door" or kind == "shop_door" or kind == "back_door"

-- the strip beside the window: a coloured panel, or boards
local function strip()
  if x0 < 0.45 or style == "brick" then return end
  local l, r = x0 - 0.42, x0
  if style == "timber" then
    if not full then S.quad("wood", { l, sill, 0.03 }, { r, sill, 0.03 }, { r, head, 0.03 }, { l, head, 0.03 }, { 0, 0, 1 }, WOOD); return end
    for i = 0, 3 do local x = l + 0.105 * i; bar("wood", x, x + 0.095, sill, head, 0, 0.035, shade(WOOD, 0.85 + 0.3 * F.roll(i, look))) end
  else bar("detail", l, r, sill, head, 0, 0.02, ACCENT) end
end

if not full then
  if kind == "blank" then S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL); return S.model() end
  if doorish then o.sill = 0 end
  B.wall(wallMat, WALL, flat)
  if kind == "window" then strip() end
  if DEEP > 0 then S.slab("concrete", SIDE, w - SIDE, -0.12, 0.06, 0, DEEP, STONE) end
  return S.model()
end
if kind == "blank" then S.quad(wallMat, { 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL); return S.model() end
if kind == "back_door" then
  o.sill = 0
  B.wall(wallMat, WALL, flat); B.reveals(wallMat, shade(WALL, 0.8), flat, w / 2, -1e6, o.depth)
  B.leaf(-math.min(o.depth, 0.18), METAL)
  return S.model()
end
if kind ~= "window" then
  require("facade_modernfront")(S, B, o, { door = doorish, canopy = kind == "door", shop = a.retail, metal = METAL, stone = STONE })
  return S.model()
end

B.wall(wallMat, WALL, flat)
B.reveals(style == "brick" and wallMat or "detail", style == "brick" and shade(WALL, 0.86) or METAL, flat, w / 2, -1e6, inset)
strip()
if not a.opens or a.leaf then
-- the window: two lights, a slim frame, a metal sill
local zb, zf, f, cx = -inset, -inset * 0.4, 0.055, (x0 + x1) / 2
bar("detail", x0, x0 + f, sill, head, zb, zf, METAL); bar("detail", x1 - f, x1, sill, head, zb, zf, METAL)
bar("detail", x0 + f, x1 - f, sill, sill + f, zb, zf, METAL, true); bar("detail", x0 + f, x1 - f, head - f, head, zb, zf, METAL, true)
bar("detail", cx - 0.04, cx + 0.04, sill + f, head - f, zb, zf, METAL)
end
if style == "brick" then bar("concrete", x0 - 0.10, x1 + 0.10, head, head + 0.20, 0, 0.03, STONE) end
if not a.opens then bar("detail", x0 - 0.04, x1 + 0.04, sill - 0.05, sill, -inset, 0.06, METAL) end

-- A RAILING along the points { {x, z}, ... } from y0 up: glass in a rail, flat bars, or thin uprights
local function railing(pts, y0)
  local top = y0 + 1.05
  for i = 1, #pts - 1 do
    local p, q = pts[i], pts[i + 1]
    local along = math.abs(q[1] - p[1]) > math.abs(q[2] - p[2])
    local t = 0.022
    local function beam(ya, yb)
      if along then S.slab("detail", math.min(p[1], q[1]) - t, math.max(p[1], q[1]) + t, ya, yb, p[2] - t, p[2] + t, METAL)
      else S.slab("detail", p[1] - t, p[1] + t, ya, yb, math.min(p[2], q[2]), math.max(p[2], q[2]) - t, METAL) end
    end
    beam(top - 0.045, top)
    if style == "render" then
      for _, s in ipairs{ 1, -1 } do
        local n = along and { 0, 0, s } or { s, 0, 0 }
        S.quad("glass", { p[1], y0 + 0.06, p[2] }, { q[1], y0 + 0.06, q[2] }, { q[1], top - 0.05, q[2] }, { p[1], top - 0.05, p[2] }, n, { 1, 1, 1 })
      end
      beam(y0 + 0.02, y0 + 0.06)
    elseif style == "timber" then
      for k = 0, 4 do beam(y0 + 0.10 + 0.17 * k, y0 + 0.19 + 0.17 * k) end
    else
      beam(y0 + 0.08, y0 + 0.11)
      local l = math.max(math.abs(q[1] - p[1]), math.abs(q[2] - p[2]))
      local n, r = math.max(1, math.floor(l / 0.125 + 0.5)), 0.008
      for k = 0, n - 1 do
        local x, z = p[1] + (q[1] - p[1]) * (k + 0.5) / n, p[2] + (q[2] - p[2]) * (k + 0.5) / n
        for _, s in ipairs{ { -r, r, r, r, 0, 1 }, { r, r, r, -r, 1, 0 }, { r, -r, -r, -r, 0, -1 }, { -r, -r, -r, r, -1, 0 } } do
          S.quad("detail", { x + s[1], y0 + 0.11, z + s[2] }, { x + s[3], y0 + 0.11, z + s[4] }, { x + s[3], top - 0.04, z + s[4] }, { x + s[1], top - 0.04, z + s[2] }, { s[5], 0, s[6] }, METAL)
        end
      end
    end
  end
end
if DEEP > 0 then
  local l, r, out = SIDE, w - SIDE, DEEP
  S.slab("concrete", l, r, -0.12, 0.06, 0, out, STONE)
  S.quad("wood", { l + 0.03, 0.064, 0 }, { r - 0.03, 0.064, 0 }, { r - 0.03, 0.064, out - 0.03 }, { l + 0.03, 0.064, out - 0.03 }, { 0, 1, 0 }, shade(WOOD, 0.9))
  railing({ { l + 0.05, 0 }, { l + 0.05, out - 0.05 }, { r - 0.05, out - 0.05 }, { r - 0.05, 0 } }, 0.06)
end
return S.model()
