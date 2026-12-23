-- THE STREET STOREY OF A MODERN BUILDING, for any kit (facade_kits.lua): stone piers, glass between them in slim metal
-- frames, a flat steel canopy with lights in it over the way in.
--   require("facade_modernfront")(S, B, o, { door =, canopy =, shop =, metal =, stone = })     S, B, o are facade_openings.lua's
-- The sign board over a shop is the grammar's (3.57 to 4.12 m).
local F = require "facade_shapes"
local shade = F.shade

return function(S, B, o, k)
local w, h, x0, x1, inset, ml, mr = o.w, o.h, o.x0, o.x1, o.inset, o.ml, o.mr
local METAL, STONE = k.metal, k.stone
local TOP = k.shop and math.min(3.45, h - 0.4) or o.head + 0.75
local flat = { { x0, o.head }, { x1, o.head } }
if k.door then o.sill = 0 end
local p = math.min(0.22, x0 - 0.02)                  -- half the pier two bays share
B.wall("concrete", STONE, flat, 0, 0, w, 0, h)
B.reveals("detail", METAL, flat, (x0 + x1) / 2, -1e6, k.door and o.depth or inset)
-- the piers, on a darker plinth, and the joints of the stone over the glass
for _, e in ipairs{ { 0, p, ml, 0 }, { w - p, w, 0, mr } } do
  S.slab("concrete", e[1], e[2], 0.30, h, 0, 0.10, STONE, e[3], e[4])
  S.slab("concrete", e[1], e[2], 0, 0.30, 0, 0.13, shade(STONE, 0.55), e[3], e[4])
end
if h - TOP > 1.2 then
  for _, y in ipairs{ TOP + 0.78, h - 0.30 } do
    S.quad("detail", { p, y, 0.004 }, { w - p, y, 0.004 }, { w - p, y + 0.02, 0.004 }, { p, y + 0.02, 0.004 }, { 0, 0, 1 }, shade(STONE, 0.35))
  end
end
local function pane(xa, xb, y0, y1)                  -- a fixed light in its frame, on the wall
  if xb - xa < 0.12 or y1 - y0 < 0.12 then return end
  local t = 0.045
  S.quad("pane", { xa, y0, 0.012 }, { xb, y0, 0.012 }, { xb, y1, 0.012 }, { xa, y1, 0.012 }, { 0, 0, 1 }, { 0.10, 0.12, 0.13 })
  for _, y in ipairs{ y0, y1 - t } do B.bar("detail", xa, xb, y, y + t, 0, 0.05, METAL) end
  for _, x in ipairs{ xa, xb - t } do   -- (the sides, with no top or foot of their own: the rails cover them)
    S.quad("detail", { x, y0 + t, 0.05 }, { x + t, y0 + t, 0.05 }, { x + t, y1 - t, 0.05 }, { x, y1 - t, 0.05 }, { 0, 0, 1 }, METAL)
    S.quad("detail", { x, y0 + t, 0 }, { x, y0 + t, 0.05 }, { x, y1 - t, 0.05 }, { x, y1 - t, 0 }, { -1, 0, 0 }, METAL)
    S.quad("detail", { x + t, y0 + t, 0 }, { x + t, y0 + t, 0.05 }, { x + t, y1 - t, 0.05 }, { x + t, y1 - t, 0 }, { 1, 0, 0 }, METAL)
  end
end
if k.door then
  B.leaf(-math.min(o.depth, 0.18), shade(METAL, 1.6))
  pane(p, x0, 0.10, TOP); pane(x1, w - p, 0.10, TOP); pane(x0, x1, o.head + 0.02, TOP)
  if k.canopy then
    local y, out = TOP - 0.42, 1.5
    S.slab("detail", 0.10, w - 0.10, y, y + 0.20, 0, out, METAL)
    for i = 0, 2 do
      local x = w * (0.25 + 0.25 * i)
      S.quad("lit", { x - 0.09, y - 0.004, out * 0.5 - 0.09 }, { x + 0.09, y - 0.004, out * 0.5 - 0.09 }, { x + 0.09, y - 0.004, out * 0.5 + 0.09 }, { x - 0.09, y - 0.004, out * 0.5 + 0.09 },
             { 0, -1, 0 }, { 1.0, 0.86, 0.64 })
    end
  end
  return
end
-- the window: slim posts, a rail at transom height, a sill
local n = math.max(1, math.floor((x1 - x0) / 1.4 + 0.5))
local pw, zb, zf = (x1 - x0) / n, -inset, -inset + 0.08
B.bar("detail", x0, x0 + 0.05, o.sill, o.head, zb, zf, METAL); B.bar("detail", x1 - 0.05, x1, o.sill, o.head, zb, zf, METAL)
for i = 1, n - 1 do B.bar("detail", x0 + pw * i - 0.025, x0 + pw * i + 0.025, o.sill, o.head, zb, zf, METAL) end
if o.head - o.sill > 2.2 then B.bar("detail", x0, x1, 2.35, 2.40, zb, zf - 0.01, METAL, true) end
S.slab("detail", x0 - 0.02, x1 + 0.02, o.sill - 0.06, o.sill, -inset, 0.05, METAL)
end
