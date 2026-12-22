-- A HOUSE'S FRONT PORCH (facade_kits.lua `porch`): what stands on its platform, `w` wide and `depth` out from the wall, the
-- platform's top at `plat`, the beam's top at `top`; the wall over it is clear up to `wall_top`. The door is at the middle:
-- the posts stand at the two ends and, on a wide porch, either side of the way in, never before it.
--   craftsman   tapered posts on brick piers     any other   slim square posts with a base and a cap
local F = require "facade_shapes"
local a = args or {}
local w, depth, plat, top = a.w or 4.6, a.depth or 1.9, a.plat or 0.28, a.top or 2.75
local TRIM, ROOF, style = a.trim or { 0.85, 0.84, 0.80 }, a.roof or { 0.40, 0.36, 0.34 }, a.style or "craftsman"
local S = F.maker()
local craftsman = style == "craftsman"
local r = craftsman and 0.20 or 0.065                 -- half a post's foot
local zc = depth - 0.24
local xs = { r + 0.04, w - r - 0.04 }
if w > 3.6 then xs = { r + 0.04, w / 2 - 0.95 - r, w / 2 + 0.95 + r, w - r - 0.04 } end
if w > 3.6 and xs[2] - xs[1] < 4 * r then xs = { xs[1], xs[4] } end
local under = top - 0.22
for _, x in ipairs(xs) do
  if craftsman then
    S.slab("brick", x - r, x + r, plat, plat + 0.72, zc - r, zc + r, { 0.36, 0.18, 0.13 })
    S.slab("trim", x - r - 0.03, x + r + 0.03, plat + 0.72, plat + 0.79, zc - r - 0.03, zc + r + 0.03, F.shade(TRIM, 0.85))
    local function ring(y, k) return { { x - k, y, zc - k }, { x + k, y, zc - k }, { x + k, y, zc + k }, { x - k, y, zc + k } } end
    S.put("trim", mesh.block(ring(plat + 0.79, 0.145), ring(under - 0.07, 0.095), TRIM))
    S.slab("trim", x - 0.13, x + 0.13, under - 0.07, under, zc - 0.13, zc + 0.13, TRIM)
  else
    S.slab("trim", x - r, x + r, plat, under, zc - r, zc + r, TRIM)
    S.slab("trim", x - r - 0.03, x + r + 0.03, plat, plat + 0.16, zc - r - 0.03, zc + r + 0.03, TRIM)
    S.slab("trim", x - r - 0.03, x + r + 0.03, under - 0.09, under, zc - r - 0.03, zc + r + 0.03, TRIM)
  end
end
-- the beams the posts carry, and the ceiling's boards
S.slab("trim", 0, w, under, top, zc - 0.09, zc + 0.09, TRIM)
for _, x in ipairs{ 0, w - 0.14 } do S.slab("trim", x, x + 0.14, under, top, 0, zc - 0.09, TRIM) end
S.quad("trim", { 0.14, top - 0.06, 0 }, { w - 0.14, top - 0.06, 0 }, { w - 0.14, top - 0.06, zc - 0.09 }, { 0.14, top - 0.06, zc - 0.09 }, { 0, -1, 0 }, F.shade(TRIM, 0.8))
-- the roof: a slope from the wall out past the posts, its two ends closed
local out, e = depth + 0.22, 0.22
local hi = math.min((a.wall_top or top + 0.8) - 0.10, top + 0.75)
local k = math.sqrt(out * out + (hi - top) ^ 2)
local t = 0.07
S.quad("shingle", { -e, top + t, out }, { w + e, top + t, out }, { w + e, hi + t, 0 }, { -e, hi + t, 0 }, { 0, out / k, (hi - top) / k }, ROOF)
S.quad("trim", { -e, top, out }, { w + e, top, out }, { w + e, hi, 0 }, { -e, hi, 0 }, { 0, -out / k, -(hi - top) / k }, F.shade(TRIM, 0.8))
S.quad("trim", { -e, top - 0.05, out }, { w + e, top - 0.05, out }, { w + e, top + t, out }, { -e, top + t, out }, { 0, 0, 1 }, TRIM)
S.quad("trim", { -e, top - 0.05, out }, { w + e, top - 0.05, out }, { w + e, top, out - 0.03 }, { -e, top, out - 0.03 }, { 0, -0.5, -0.866 }, TRIM)
for _, s in ipairs{ { -e, -1 }, { w + e, 1 } } do
  S.quad("trim", { s[1], top - 0.05, out }, { s[1], top + t, out }, { s[1], hi + t, 0 }, { s[1], hi - 0.05, 0 }, { s[2], 0, 0 }, TRIM)
end
for _, s in ipairs{ { 0, -1 }, { w, 1 } } do          -- the boarded triangle over each side beam
  S.put(a.wall or "siding", mesh.polygon({ { s[1], top, 0 }, { s[1], top, out * 0.86 }, { s[1], hi - 0.02, 0 } }, {}, { s[2], 0, 0 }, a.color or { 0.8, 0.8, 0.75 }))
end
-- the railing: between the posts either side of the way in, and back to the wall
local function rail(p, q)                             -- p, q: { x, z }
  local dx, dz = q[1] - p[1], q[2] - p[2]
  local l = math.sqrt(dx * dx + dz * dz)
  if l < 0.25 then return end
  local along = math.abs(dx) > math.abs(dz)
  local function board(y0, y1, half)
    if along then S.slab("trim", math.min(p[1], q[1]), math.max(p[1], q[1]), y0, y1, p[2] - half, p[2] + half, TRIM)
    else S.slab("trim", p[1] - half, p[1] + half, y0, y1, math.min(p[2], q[2]), math.max(p[2], q[2]), TRIM) end
  end
  board(plat + 0.10, plat + 0.16, 0.025); board(plat + 0.86, plat + 0.92, 0.04)
  local n = math.max(1, math.floor(l / 0.15))
  for i = 1, n - 1 do
    local x, z = p[1] + dx * i / n, p[2] + dz * i / n
    for _, f in ipairs{ { -1, 1, 1, 1, 0, 1 }, { 1, 1, 1, -1, 1, 0 }, { 1, -1, -1, -1, 0, -1 }, { -1, -1, -1, 1, -1, 0 } } do
      S.quad("trim", { x + f[1] * 0.017, plat + 0.16, z + f[2] * 0.017 }, { x + f[3] * 0.017, plat + 0.16, z + f[4] * 0.017 },
             { x + f[3] * 0.017, plat + 0.86, z + f[4] * 0.017 }, { x + f[1] * 0.017, plat + 0.86, z + f[2] * 0.017 }, { f[5], 0, f[6] }, TRIM)
    end
  end
end
if #xs == 4 then rail({ xs[1] + r, zc }, { xs[2] - r, zc }); rail({ xs[3] + r, zc }, { xs[4] - r, zc }) end
rail({ xs[1], 0 }, { xs[1], zc - r }); rail({ xs[#xs], 0 }, { xs[#xs], zc - r })
return S.model()
