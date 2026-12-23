-- A PAINTED TIMBER SHOPFRONT, pier to pier, for any kit (facade_kits.lua): pilasters, a riser, slim posts, small panes along
-- the top, an awning where asked.   require("facade_shopfront")(S, B, o, { door =, paint =, awning =, tone = })
-- S, B, o are facade_openings.lua's.
local F = require "facade_shapes"
local shade = F.shade

return function(S, B, o, k)
local w, h, x0, x1, inset, ml, mr = o.w, o.h, o.x0, o.x1, o.inset, o.ml, o.mr
local wallMat, WALL = o.wallMat, o.WALL
local SHOP, SHOPL = k.paint, shade(k.paint, 1.45)
local door, awning, tone, deep = k.door, k.awning, k.tone, o.depth
local flat = { { x0, o.head }, { x1, o.head } }
-- THE SHOPFRONT: painted timber from pier to pier. The sign board over it is the grammar's (3.57 to 4.12 m).
local TOP = 3.45
local p = 0.17                                       -- half the pilaster two bays share
if door then o.sill = 0 end
B.wall("detail", SHOP, flat, 0, 0, w, 0, TOP)
S.quad(wallMat, { 0, TOP, 0 }, { w, TOP, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, WALL)
B.reveals("detail", shade(SHOP, 1.15), flat, (x0 + x1) / 2, -1e6, door and deep or inset)
for _, e in ipairs{ { 0, p, ml, 0 }, { w - p, w, 0, mr } } do
  S.slab("detail", e[1], e[2], 0.28, TOP, 0, 0.09, SHOP, e[3], e[4])
  S.slab("detail", e[1], e[2], 0, 0.28, 0, 0.12, SHOPL, e[3], e[4])
  S.slab("detail", e[1], e[2], TOP - 0.22, TOP, 0.09, 0.14, SHOPL, e[3], e[4])
end
S.mould("detail", { { 0, TOP - 0.02 }, { 0.12, TOP - 0.02 }, { 0.12, TOP + 0.03 }, { 0.17, TOP + 0.08 }, { 0.17, TOP + 0.10 }, { 0, TOP + 0.12 } }, 0, w, SHOPL, ml, mr)
if door then
  B.leaf(-math.min(deep, 0.18), SHOPL)
  -- glazed sides stand either side of the way in, a light over it
  B.bar("detail", x0 - 0.08, x0, 0, o.head + 0.06, 0, 0.05, SHOPL); B.bar("detail", x1, x1 + 0.08, 0, o.head + 0.06, 0, 0.05, SHOPL)
  B.bar("detail", x0 - 0.08, x1 + 0.08, o.head, o.head + 0.07, 0, 0.06, SHOPL)
  S.quad("lit", { x0, o.head + 0.12, 0.006 }, { x1, o.head + 0.12, 0.006 }, { x1, TOP - 0.08, 0.006 }, { x0, TOP - 0.08, 0.006 }, { 0, 0, 1 }, { 1.0, 0.82, 0.56 })
  for i = 1, 3 do local x = x0 + (x1 - x0) * i / 4; B.bar("detail", x - 0.015, x + 0.015, o.head + 0.10, TOP - 0.06, 0, 0.03, SHOPL) end
  for _, e in ipairs{ { p + 0.06, x0 - 0.14 }, { x1 + 0.14, w - p - 0.06 } } do
    if e[2] - e[1] > 0.15 then
      B.bar("detail", e[1], e[2], 0.14, 0.95, 0, 0.022, SHOPL)
      B.bar("detail", e[1], e[2], 1.05, TOP - 0.3, 0, 0.022, SHOPL)
    end
  end
  return
end
-- the window: a panelled riser, a moulded o.sill, slim posts, small panes along the top
local n = math.max(2, math.floor((x1 - x0) / 1.05 + 0.5))
local pw, bar1 = (x1 - x0) / n, o.head - 0.62
for i = 0, n - 1 do
  if o.sill > 0.3 then B.bar("detail", x0 + pw * i + 0.07, x0 + pw * (i + 1) - 0.07, 0.10, o.sill - 0.09, 0, 0.022, SHOPL) end
end
S.mould("detail", { { 0, o.sill - 0.05 }, { 0.07, o.sill - 0.04 }, { 0.07, o.sill + 0.01 }, { -inset, o.sill + 0.03 } }, x0, x1, SHOPL)
local zb, zf = -inset, -inset + 0.07
B.bar("detail", x0, x0 + 0.05, o.sill, o.head, zb, zf, SHOPL); B.bar("detail", x1 - 0.05, x1, o.sill, o.head, zb, zf, SHOPL)
B.bar("detail", x0, x1, o.head - 0.05, o.head, zb, zf, SHOPL, true)
B.bar("detail", x0, x1, bar1 - 0.035, bar1 + 0.035, zb, zf + 0.01, SHOPL, true)
for i = 1, n - 1 do B.bar("detail", x0 + pw * i - 0.03, x0 + pw * i + 0.03, o.sill, bar1, zb, zf, SHOPL) end
for i = 1, n * 3 - 1 do local x = x0 + pw * i / 3; B.bar("detail", x - 0.012, x + 0.012, bar1 + 0.035, o.head - 0.05, zb, zf - 0.03, SHOPL) end
if awning then   -- an awning on its arms: canvas out over the pavement, a scalloped edge you walk under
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
end
