-- UNDER A HOUSE'S EAVES (facade_kits.lua `eaves`), along one wall `w` long: y = 0 is the wall's top; the roof's underside
-- comes down `pitch` a metre as it goes out, for `over` metres; the street storey's floor is `drop` below.
-- A board along the wall's top, the rafters' feet (craftsman, cottage) or a boarded soffit, a gutter and its downpipe.
local F = require "facade_shapes"
local a = args or {}
local w, pitch, over, drop = a.w or 10, a.pitch or 0.5, a.over or 0.45, a.drop or 6
local ml, mr = a.left or 1, a.right or 1
local TRIM, style, full = a.trim or { 0.85, 0.84, 0.80 }, a.style or "colonial", a.full ~= false
local S = F.maker()
local function under(z) return 0.045 - z * pitch end
if style == "craftsman" or style == "cottage" then
  S.slab("trim", 0, w, -0.24, -0.03, 0, 0.035, TRIM, ml, mr)
  if full then
    local n, z1 = math.max(1, math.floor(w / 0.7 + 0.5)), over - 0.04
    local b0, b1, t0, t1 = under(0) - 0.14, under(z1) - 0.10, under(0), under(z1)
    local k = math.sqrt(z1 * z1 + (b0 - b1) ^ 2)
    for i = 0, n - 1 do
      local l = (i + 0.5) * w / n - 0.045
      local r = l + 0.09
      for _, e in ipairs{ { l, -1 }, { r, 1 } } do S.quad("trim", { e[1], b0, 0 }, { e[1], b1, z1 }, { e[1], t1, z1 }, { e[1], t0, 0 }, { e[2], 0, 0 }, TRIM) end
      S.quad("trim", { l, b1, z1 }, { r, b1, z1 }, { r, t1, z1 }, { l, t1, z1 }, { 0, 0, 1 }, TRIM)
      S.quad("trim", { l, b0, 0 }, { r, b0, 0 }, { r, b1, z1 }, { l, b1, z1 }, { 0, -z1 / k, -(b0 - b1) / k }, TRIM)
    end
  end
else                     -- a flat soffit from the eave's edge back to the wall, a frieze under it
  local y = under(over) - 0.01
  S.quad("trim", { -ml * 0, y, 0 }, { w, y, 0 }, { w + mr * over, y, over }, { -ml * over, y, over }, { 0, -1, 0 }, TRIM)
  S.mould("trim", { { 0, y - 0.24 }, { 0.035, y - 0.24 }, { 0.035, y - 0.07 }, { 0.11, y } }, 0, w, TRIM, ml, mr)
end
-- the gutter along the eave, dark inside
local y0, y1 = 0.075 - over * pitch, 0.185 - over * pitch
local G = F.shade(TRIM, 0.95)
S.mould("trim", { { over, y0 }, { over + 0.085, y0 }, { over + 0.115, y1 } }, 0, w, G, ml, mr, false)
S.quad("detail", { -ml * over, y1 - 0.02, over }, { w + mr * over, y1 - 0.02, over }, { w + mr * (over + 0.105), y1 - 0.02, over + 0.11 }, { -ml * (over + 0.105), y1 - 0.02, over + 0.11 }, { 0, 1, 0 }, { 0.08, 0.08, 0.08 })
if full then
  for _, e in ipairs{ { -ml * (over + 0.05), -1 }, { w + mr * (over + 0.05), 1 } } do   -- its two stopped ends (inside the next one's, round a hip)
    S.quad("trim", { e[1], y0, over }, { e[1], y0, over + 0.085 }, { e[1], y1 - 0.02, over + 0.11 }, { e[1], y1 - 0.02, over }, { e[2], 0, 0 }, G)
  end
  -- the downpipe: out of the gutter, back to the wall, down to a shoe over the ground
  local x, r = 0.24, 0.038
  local path = { { y0 + 0.02, over + 0.045 }, { y0 - 0.06, over + 0.045 }, { y0 - 0.06 - over * 0.8, 0.075 }, { -drop + 0.22, 0.075 }, { -drop + 0.12, 0.17 } }
  for i = 1, #path - 1 do
    local p, q = path[i], path[i + 1]
    local dy, dz = q[1] - p[1], q[2] - p[2]
    local l = math.sqrt(dy * dy + dz * dz)
    local ny, nz = dz / l, -dy / l                     -- across the pipe, away from the wall
    local function at(s, c, k) return { x + s * r, c[1] + ny * r * k, c[2] + nz * r * k } end
    S.quad("trim", at(-1, p, 1), at(1, p, 1), at(1, q, 1), at(-1, q, 1), { 0, ny, nz }, G)
    S.quad("trim", at(-1, p, -1), at(1, p, -1), at(1, q, -1), at(-1, q, -1), { 0, -ny, -nz }, G)
    for _, s in ipairs{ -1, 1 } do S.quad("trim", at(s, p, -1), at(s, p, 1), at(s, q, 1), at(s, q, -1), { s, 0, 0 }, G) end
  end
  for y = -drop + 1.0, y0 - 1.0, 1.9 do S.slab("trim", x - 0.06, x + 0.06, y, y + 0.03, 0, 0.10, G) end   -- its straps
end
return S.model()
