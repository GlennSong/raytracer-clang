-- A HOUSE'S GABLE (facade_kits.lua `gable`): the triangle of wall under a pitched roof's end, `w` wide, y = 0 at the wall's
-- top. The roof's underside stands 0.05 + `pitch` a metre in from either end. Boards up the two rakes, one across the
-- foot, and an attic window, or a louvred vent where a window has no room; a craftsman's roof stands on knee braces.
local F = require "facade_shapes"
local a = args or {}
local w, pitch, over, full = a.w or 8, a.pitch or 0.5, a.over or 0.4, a.full ~= false
local TRIM, style = a.trim or { 0.85, 0.84, 0.80 }, a.style or "colonial"
local S = F.maker()
local cx = w / 2
local function under(x) return 0.05 + pitch * math.min(x, w - x) end
local top = under(cx)
local k = math.sqrt(1 + pitch * pitch)
S.slab("trim", 0, w, -0.12, 0.05, 0, 0.045, TRIM, a.left or 1, a.right or 1)
for _, s in ipairs{ { 0, 1 }, { w, -1 } } do          -- a rake's board: its face, and its under edge
  local t = 0.19 * k
  local x1 = cx
  local foot = s[1] + s[2] * (t - 0.05) / pitch        -- where its under edge meets the foot board
  S.put("trim", mesh.polygon({ { s[1], 0.05, 0.035 }, { foot, 0.05, 0.035 }, { x1, top - t, 0.035 }, { x1, top, 0.035 } }, {}, { 0, 0, 1 }, TRIM))
  S.quad("trim", { foot, 0.05, 0 }, { x1, top - t, 0 }, { x1, top - t, 0.035 }, { foot, 0.05, 0.035 }, { s[2] * pitch / k, -1 / k, 0 }, F.shade(TRIM, 0.85))
end
local function frame(x0, x1, y0, y1, e)
  for _, x in ipairs{ x0 - e, x1 } do S.slab("trim", x, x + e, y0, y1, 0, 0.05, TRIM) end
  S.slab("trim", x0 - e - 0.03, x1 + e + 0.03, y1, y1 + e, 0, 0.055, TRIM)
  S.slab("trim", x0 - e - 0.04, x1 + e + 0.04, y0 - 0.05, y0, 0, 0.085, TRIM)
end
local clear = top - 0.19 * k                          -- the room under the boards at the middle
if clear - pitch * 0.55 > 1.55 then                   -- an attic window, 0.8 by 1.0
  local x0, x1, y0, y1 = cx - 0.40, cx + 0.40, 0.42, 1.38
  S.quad("detail", { x0, y0, 0.006 }, { x1, y0, 0.006 }, { x1, y1, 0.006 }, { x0, y1, 0.006 }, { 0, 0, 1 }, { 0.035, 0.042, 0.050 })
  frame(x0, x1, y0, y1, 0.10)
  if full then
    S.slab("detail", x0, x1, 0.88, 0.93, 0, 0.035, { 0.86, 0.85, 0.82 })
    S.slab("detail", cx - 0.012, cx + 0.012, y0, y1, 0, 0.022, { 0.86, 0.85, 0.82 })
    for _, x in ipairs{ x0, x1 - 0.045 } do S.slab("detail", x, x + 0.045, y0, y1, 0, 0.03, { 0.86, 0.85, 0.82 }) end
  end
elseif clear - pitch * 0.35 > 0.85 then               -- a vent
  local x0, x1, y0, y1 = cx - 0.22, cx + 0.22, 0.28, 0.74
  S.quad("detail", { x0, y0, 0.004 }, { x1, y0, 0.004 }, { x1, y1, 0.004 }, { x0, y1, 0.004 }, { 0, 0, 1 }, { 0.05, 0.05, 0.05 })
  if full then
    frame(x0, x1, y0, y1, 0.07)
    for i = 0, 5 do
      local y, d = y0 + (y1 - y0) * i / 6, (y1 - y0) / 6
      S.quad("trim", { x0, y, 0.04 }, { x1, y, 0.04 }, { x1, y + d * 0.8, 0.008 }, { x0, y + d * 0.8, 0.008 }, { 0, 0.46, 0.888 }, TRIM)
    end
  end
end
if full and style == "craftsman" then                 -- knee braces at the foot of each rake and at the ridge
  for _, x in ipairs{ 0.35, cx, w - 0.35 } do
    local y = under(x) - 0.04
    S.slab("trim", x - 0.05, x + 0.05, y - 0.62, y - 0.02, 0, 0.09, TRIM)
    S.slab("trim", x - 0.05, x + 0.05, y - 0.12, y - 0.02, 0.09, over - 0.02, TRIM)
    S.plate("trim", { { 0.09, y - 0.58 }, { 0.09, y - 0.46 }, { over - 0.13, y - 0.12 }, { over - 0.03, y - 0.12 } }, x - 0.035, x + 0.035, TRIM)
  end
end
return S.model()
