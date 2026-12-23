-- ONE BAY OF THE BRICK LOFT (facade_kits.lua `brick_iron_loft`): the whole outside of one bay of one storey.
--
--   upstairs   a brick pier half each side, standing proud; between them the wall set back, a stone sill, a brick arch on
--              stone springers with a keystone, a timber sash window in three lights, corbelled brick over it; an iron
--              pattress plate on the pier at each floor, where a tie rod holds the beam
--   the street the cast-iron front: panelled pilasters with a base and a capital, a panelled stall riser, slim iron
--              colonnettes, a transom of small panes, the sign's fascia, and an iron cornice on blocks over it all
--
-- The grammar gives the bay's size and its opening (x0, x1, sill, head, rise) and draws the pane itself, `inset` back.
-- Sizes are common ones for warehouse fronts of about 1880 to 1910 [estimate, not taken from one building].
local F = require "facade_shapes"
local a = args or {}
local w, h = a.w or 4.2, a.h or 3.9
local kind = a.kind or "window"
local x0, x1 = a.x0 or 0.575, a.x1 or (w - 0.575)
local sill, head, rise = a.sill or 0.72, a.head or 3.16, a.rise or 0.4
local inset = a.inset or 0.24
local full = a.full ~= false
local BRICK, STONE = a.color or { 0.47, 0.205, 0.135 }, a.trim or { 0.60, 0.55, 0.47 }
do   -- one bay's bricks a shade off the next's: a kiln load is never one colour
  local k = 0.93 + 0.05 * (a.variant or 0)
  BRICK = { BRICK[1] * k, BRICK[2] * k * 1.01, BRICK[3] * k * 1.02 }
end
local ml, mr = a.left_end and (a.left or 0) or 0, a.right_end and (a.right or 0) or 0
local storey, storeys = a.storey or 1, a.storeys or 6
local IRON  = { 0.035, 0.062, 0.052 }          -- the front's paint: a black green
local IRONL = F.shade(IRON, 1.5)
local SASH  = { 0.040, 0.050, 0.048 }
local S = F.maker()
local shade, roll = F.shade, F.roll

-- the wall's face with the opening left out: a strip each side, the band under it and the wall over its head
local function wall(part, z, col, pts, lx, rx, y0, y1)
  local n = { 0, 0, 1 }
  S.quad(part, { 0 - ml * z, y0, z }, { lx, y0, z }, { lx, y1, z }, { 0 - ml * z, y1, z }, n, col)
  S.quad(part, { rx, y0, z }, { w + mr * z, y0, z }, { w + mr * z, y1, z }, { rx, y1, z }, n, col)
  if sill > y0 then S.quad(part, { lx, y0, z }, { rx, y0, z }, { rx, sill, z }, { lx, sill, z }, n, col) end
  for i = 1, #pts - 1 do
    local p, q = pts[i], pts[i + 1]
    S.quad(part, { p[1], p[2], z }, { q[1], q[2], z }, { q[1], y1, z }, { p[1], y1, z }, n, col)
  end
end

local function reveals(part, pts, cx, cy, col, z1)
  local spring = pts[1][2]
  z1 = z1 or 0
  S.quad(part, { x0, sill, -inset }, { x0, sill, z1 }, { x0, spring, z1 }, { x0, spring, -inset }, { 1, 0, 0 }, col)
  S.quad(part, { x1, sill, -inset }, { x1, sill, z1 }, { x1, spring, z1 }, { x1, spring, -inset }, { -1, 0, 0 }, col)
  S.quad(part, { x0, sill, -inset }, { x1, sill, -inset }, { x1, sill, z1 }, { x0, sill, z1 }, { 0, 1, 0 }, col)
  for i = 1, #pts - 1 do
    local p, q = pts[i], pts[i + 1]
    local nx, ny = cx - (p[1] + q[1]) / 2, cy - (p[2] + q[2]) / 2
    local l = math.sqrt(nx * nx + ny * ny)
    S.quad(part, { p[1], p[2], -inset }, { q[1], q[2], -inset }, { q[1], q[2], z1 }, { p[1], p[2], z1 }, { nx / l, ny / l, 0 }, col)
  end
end

if kind == "window" then
  local pts, cx, cy, R = F.arch(x0, x1, head, rise, full and 14 or 6)
  local spring = pts[1][2]
  local PROUD = 0.13
  if not full then
    wall("brick", 0, BRICK, pts, x0, x1, 0, h)
    for _, p in ipairs{ { 0, x0 - 0.14, ml, 0 }, { x1 + 0.14, w, 0, mr } } do S.slab("brick", p[1], p[2], 0, h, 0, PROUD, BRICK, p[3], p[4]) end
    S.slab("trim", x0 - 0.1, x1 + 0.1, sill - 0.17, sill, 0, 0.09, STONE)
    return S.model()
  end
  wall("brick", 0, BRICK, pts, x0, x1, 0, h)
  reveals("brick", pts, cx, cy, shade(BRICK, 0.86))
  -- the piers, proud of the wall
  local pl, pr = x0 - 0.14, x1 + 0.14
  S.slab("brick", 0, pl, 0, h, 0, PROUD, BRICK, ml, 0)
  S.slab("brick", pr, w, 0, h, 0, PROUD, BRICK, 0, mr)
  -- the iron pattress plate on the pier line at the floor above (half a plate would show at a bay's joint: each bay
  -- carries the one on its left, the last bay its right one too)
  local function pattress(x)
    local star = mesh.extrude(mesh.profile.star(5, 0.17, 0.075), 0.035, { bevel = 0.008, bevel_segs = 1, color = IRON })
    S.put("detail", mesh.translate(mesh.rotate_x(star, math.pi / 2), { x, h - 0.16, PROUD }))
    S.slab("detail", x - 0.03, x + 0.03, h - 0.19, h - 0.13, PROUD + 0.03, PROUD + 0.06, IRONL)
  end
  if storey < storeys - 1 then
    pattress(a.left_end and pl * 0.5 or 0)
    if a.right_end then pattress(w - pl * 0.5) end
  end
  -- the sill: a stone with a fall on its top, on a course of headers
  S.mould("trim", { { 0, sill - 0.17 }, { 0.10, sill - 0.17 }, { 0.115, sill - 0.15 }, { 0.115, sill - 0.035 }, { -inset, sill + 0.012 } },
          x0 - 0.12, x1 + 0.12, STONE, 0, 0, false)
  for _, e in ipairs{ { x0 - 0.12, -1 }, { x1 + 0.12, 1 } } do
    S.put("trim", mesh.polygon({ { e[1], sill - 0.17, 0 }, { e[1], sill - 0.17, 0.10 }, { e[1], sill - 0.15, 0.115 }, { e[1], sill - 0.035, 0.115 }, { e[1], sill, 0 } },
                               {}, { e[2], 0, 0 }, STONE))
  end
  -- (the sill's ends past the opening are closed on top by the slope above, which the wall covers behind z = 0)
  -- the arch: two rings of bricks on edge, each its own brick, a hair proud, with a stone springer each side and a keystone
  local ang = math.asin(math.min(1, (x1 - x0) / 2 / R))
  for ring = 0, 1 do
    local r0 = R + 0.006 + ring * 0.118
    local r1 = r0 + 0.108
    local n = math.floor(2 * ang * r0 / 0.077 + 0.5)
    local gap = 0.10 * 2 * ang / n
    for i = 0, n - 1 do
      local t0 = -ang + 2 * ang * i / n + gap / 2
      local t1 = -ang + 2 * ang * (i + 1) / n - gap / 2
      if math.abs(t0 + t1) / 2 * R > 0.12 then
        local k = 0.72 + 0.5 * roll(i + ring * 37, (a.variant or 0) + storey)
        local c = { BRICK[1] * k * 1.06, BRICK[2] * k, BRICK[3] * k }
        local function p(t, r, z) return { cx + r * math.sin(t), cy + r * math.cos(t), z } end
        local z = 0.030 + 0.012 * ring
        S.put("wall", mesh.block({ p(t0, r0, 0), p(t1, r0, 0), p(t1, r0, z), p(t0, r0, z) },
                                 { p(t0, r1, 0), p(t1, r1, 0), p(t1, r1, z), p(t0, r1, z) }, c))
      end
    end
  end
  local top = head + 0.30
  S.put("trim", mesh.block({ { cx - 0.10, head - 0.04, 0 }, { cx + 0.10, head - 0.04, 0 }, { cx + 0.10, head - 0.04, 0.085 }, { cx - 0.10, head - 0.04, 0.085 } },
                           { { cx - 0.15, top, 0 }, { cx + 0.15, top, 0 }, { cx + 0.15, top, 0.105 }, { cx - 0.15, top, 0.105 } }, STONE))
  S.slab("trim", pl - 0.02, x0, spring - 0.20, spring, 0, PROUD + 0.03, STONE)
  S.slab("trim", x1, pr + 0.02, spring - 0.20, spring, 0, PROUD + 0.03, STONE)
  -- corbelled brick at the storey's head: a row of little blocks under a stepped course, pier to pier
  local cb = h - 0.20
  local n = math.floor((pr - pl) / 0.24)
  local step = (pr - pl) / n
  for i = 0, n - 1 do
    local x = pl + (i + 0.5) * step
    S.slab("brick", x - 0.055, x + 0.055, cb - 0.02, cb + 0.09, 0, 0.055, shade(BRICK, 0.84 + 0.26 * roll(i, storey)))
  end
  S.slab("brick", pl, pr, cb + 0.09, h, 0, 0.075, BRICK)
  -- the window: a boxed frame, two mullions, a meeting rail, thin bars in the upper sashes; the arch's rail follows it
  local zb, zf = -inset - 0.03, -inset + 0.075
  local FR = 0.075
  S.slab("detail", x0, x0 + FR, sill, spring, zb, zf, SASH)
  S.slab("detail", x1 - FR, x1, sill, spring, zb, zf, SASH)
  S.slab("detail", x0 + FR, x1 - FR, sill + 0.01, sill + 0.11, zb, zf, SASH)
  for i = 1, #pts - 1 do
    local p, q = pts[i], pts[i + 1]
    local function inn(s) local dx, dy = cx - s[1], cy - s[2]; local l = math.sqrt(dx * dx + dy * dy); return { s[1] + dx / l * FR, s[2] + dy / l * FR } end
    local pi, qi = inn(p), inn(q)
    S.put("detail", mesh.block({ { pi[1], pi[2], zb }, { qi[1], qi[2], zb }, { qi[1], qi[2], zf }, { pi[1], pi[2], zf } },
                               { { p[1], p[2], zb }, { q[1], q[2], zb }, { q[1], q[2], zf }, { p[1], p[2], zf } }, SASH))
  end
  local function archY(x) local d = x - cx; return cy + math.sqrt(math.max(0, R * R - d * d)) end
  local lights = 3
  local mid = sill + (spring - sill) * 0.52
  local lw = (x1 - x0) / lights
  for i = 1, lights - 1 do
    local x = x0 + lw * i
    S.slab("detail", x - 0.055, x + 0.055, sill, archY(x) - 0.02, zb, zf - 0.005, SASH)
  end
  for i = 0, lights - 1 do
    local l, r = x0 + lw * i + 0.05, x0 + lw * (i + 1) - 0.05
    -- the lower sash behind, the upper one in front of it
    S.slab("detail", l, r, mid - 0.025, mid + 0.03, -inset - 0.02, -inset + 0.045, shade(SASH, 1.2))
    for _, x in ipairs{ l + 0.045, r - 0.045 } do
      S.slab("detail", x - 0.02, x + 0.02, sill + 0.10, archY(x) - 0.04, -inset - 0.015, -inset + 0.04, SASH)
    end
    -- a linen roller blind behind some lights, each pulled as far down as somebody left it (against
    -- the glass on the street side: a distant pane is opaque, and a blind behind it would never be seen)
    local pull = roll(i + (a.variant or 0) * 3.1, storey * 1.7)
    if pull > 0.72 then
      local yb = spring - (spring - sill) * (pull - 0.62) * 1.7
      S.slab("trim", l + 0.01, r - 0.01, yb, spring, -inset + 0.004, -inset + 0.008, { 0.47, 0.43, 0.35 })
      S.slab("trim", l + 0.01, r - 0.01, yb - 0.025, yb, -inset + 0.002, -inset + 0.02, { 0.36, 0.33, 0.27 })
    end
    local xm = (l + r) / 2
    S.slab("detail", xm - 0.012, xm + 0.012, mid, archY(xm) - 0.05, -inset - 0.01, -inset + 0.028, SASH)
    local ym = mid + (spring - mid) * 0.55
    S.slab("detail", l, r, ym - 0.012, ym + 0.012, -inset - 0.01, -inset + 0.028, SASH)
    S.slab("detail", l, r, sill + 0.11, sill + 0.17, -inset - 0.015, -inset + 0.04, SASH)
  end
  return S.model()
end

if kind == "blank" or kind == "back_door" then
  local pts = { { x0, head }, { x1, head } }
  if kind == "blank" then
    S.quad("brick", { -ml * 0, 0, 0 }, { w, 0, 0 }, { w, h, 0 }, { 0, h, 0 }, { 0, 0, 1 }, BRICK)
  else
    sill, inset = 0, a.depth or 0.55
    wall("brick", 0, BRICK, pts, x0, x1, 0, h)
    reveals("brick", pts, (x0 + x1) / 2, -1e6, shade(BRICK, 0.8))
    S.slab("trim", x0 - 0.15, x1 + 0.15, head, head + 0.24, 0, 0.05, STONE)
  end
  return S.model()
end

-- THE CAST-IRON FRONT ------------------------------------------------------------------------------------------------
local SIGN0, SIGN1 = 3.52, 4.18              -- where the shop's sign board stands (the grammar's fascia)
local OPEN = 3.45                            -- the front's glazing head
local door = kind == "door" or kind == "shop_door"
local p0, p1 = 0.36, w - 0.36                -- the pilasters' inner edges
local gl, gr = p0, p1                        -- the glazed width
if not full then
  if door then sill, inset = 0, 0.12 end
  wall("detail", 0, IRON, { { x0, head }, { x1, head } }, x0, x1, 0, h)
  S.slab("detail", 0, w, 4.22, h, 0, 0.30, IRON, ml, mr)
  for _, p in ipairs{ { 0, p0, ml, 0 }, { p1, w, 0, mr } } do S.slab("detail", p[1], p[2], 0, 4.22, 0, 0.12, IRON, p[3], p[4]) end
  return S.model()
end

-- the wall's face behind the iron, and the opening's sides
do
  local z = 0
  local revealTo = door and (a.depth or 0.55) or inset
  local keep = inset
  if door then sill = 0 end
  wall("detail", z, IRON, { { x0, head }, { x1, head } }, x0, x1, 0, h)
  inset = revealTo
  reveals("detail", { { x0, head }, { x1, head } }, (x0 + x1) / 2, -1e6, shade(IRON, 1.2))
  inset = keep
end

local function pilaster(xa, xb, l, r)
  local z = 0.11
  S.slab("detail", xa, xb, 0, SIGN0 - 0.02, 0, z, IRON, l, r)
  S.slab("trim", xa - (l > 0 and 0 or 0), xb, 0, 0.30, 0, z + 0.06, shade(STONE, 0.75), l, r)      -- a granite foot
  S.mould("detail", { { z, 0.30 }, { z + 0.05, 0.30 }, { z + 0.05, 0.36 }, { z + 0.02, 0.41 }, { z, 0.44 } }, xa, xb, IRONL, l, r)
  -- the capital: three steps out
  S.mould("detail", { { z, 3.12 }, { z + 0.02, 3.14 }, { z + 0.02, 3.18 }, { z, 3.20 }, { z, 3.32 }, { z + 0.035, 3.36 }, { z + 0.06, 3.42 }, { z + 0.06, 3.50 }, { z, 3.50 } },
          xa, xb, IRONL, l, r)
end
pilaster(0, p0, ml, 0)
pilaster(p1, w, 0, mr)
-- the panel on each pilaster (a raised bead round a sunk field)
for _, e in ipairs{ { a.left_end and 0.0 or -0.0, p0 }, { p1, w } } do
  local xa, xb = e[1] + 0.07, e[2] - 0.07
  local z = 0.11
  for _, b in ipairs{ { xa, xb, 0.60, 0.63 }, { xa, xb, 2.95, 2.98 }, { xa, xa + 0.03, 0.63, 2.95 }, { xb - 0.03, xb, 0.63, 2.95 } } do
    S.slab("detail", b[1], b[2], b[3], b[4], z, z + 0.022, IRONL)
  end
end
-- the entablature: the board behind the sign, the cornice over it on blocks, and a lead-grey weathering on top
S.slab("detail", 0, w, SIGN0 - 0.02, 4.30, 0, 0.08, IRON, ml, mr)
S.mould("detail", { { 0.08, 4.26 }, { 0.12, 4.26 }, { 0.12, 4.31 }, { 0.17, 4.36 }, { 0.17, 4.47 }, { 0.34, 4.47 }, { 0.34, 4.54 },
                    { 0.37, 4.57 }, { 0.41, 4.63 }, { 0.42, 4.68 }, { 0.42, 4.71 }, { 0.0, 4.80 } }, 0, w, IRONL, ml, mr)
do
  local n = math.floor(w / 0.30 + 0.5)
  for i = 0, n - 1 do
    local x = (i + 0.5) * w / n
    S.plate("detail", { { 0.17, 4.36 }, { 0.21, 4.36 }, { 0.29, 4.42 }, { 0.32, 4.47 }, { 0.17, 4.47 } }, x - 0.05, x + 0.05, IRONL)
  end
end

if door then
  -- a timber doorcase between the pilasters: panelled sides, a glazed light over the door, a stone step
  local TIM = { 0.055, 0.078, 0.066 }
  for _, e in ipairs{ { p0, x0 }, { x1, p1 } } do
    if e[2] - e[1] > 0.12 then
      local xa, xb = e[1], e[2]
      for _, y in ipairs{ { 0.12, 0.85 }, { 0.95, 2.62 } } do
        S.slab("detail", xa + 0.05, xb - 0.05, y[1], y[2], 0, 0.02, shade(TIM, 0.9))
        for _, b in ipairs{ { xa + 0.05, xb - 0.05, y[1], y[1] + 0.035 }, { xa + 0.05, xb - 0.05, y[2] - 0.035, y[2] },
                            { xa + 0.05, xa + 0.085, y[1], y[2] }, { xb - 0.085, xb - 0.05, y[1], y[2] } } do
          S.slab("detail", b[1], b[2], b[3], b[4], 0.02, 0.045, IRONL)
        end
      end
    end
  end
  S.mould("detail", { { 0, head + 0.02 }, { 0.09, head + 0.02 }, { 0.09, head + 0.08 }, { 0.05, head + 0.12 }, { 0, head + 0.12 } }, p0, p1, IRONL)
  S.slab("lit", p0 + 0.08, p1 - 0.08, head + 0.17, OPEN - 0.05, 0, 0.012, { 1.0, 0.80, 0.52 })
  local n = 6
  for i = 0, n do
    local x = p0 + 0.08 + (p1 - p0 - 0.16) * i / n
    S.slab("detail", x - 0.014, x + 0.014, head + 0.15, OPEN - 0.03, 0, 0.035, IRONL)
  end
  for _, y in ipairs{ head + 0.15, OPEN - 0.05 } do S.slab("detail", p0 + 0.06, p1 - 0.06, y, y + 0.03, 0, 0.04, IRONL) end
  for _, x in ipairs{ x0 - 0.07, x1 } do S.slab("detail", x, x + 0.07, 0, head + 0.02, 0, 0.06, IRONL) end
  S.slab("trim", x0 - 0.2, x1 + 0.2, 0, 0.035, -0.5, 0.10, shade(STONE, 0.8))
  return S.model()
end

-- a show window: the stall riser's panels, the glazing's frame, slim colonnettes, a transom of small panes
S.slab("detail", x0, x1, 0, sill, 0, 0.03, IRON)
do
  local n = 3
  local pw = (x1 - x0) / n
  for i = 0, n - 1 do
    local xa, xb = x0 + pw * i + 0.07, x0 + pw * (i + 1) - 0.07
    for _, b in ipairs{ { xa, xb, 0.09, 0.115 }, { xa, xb, sill - 0.09, sill - 0.065 }, { xa, xa + 0.025, 0.09, sill - 0.065 }, { xb - 0.025, xb, 0.09, sill - 0.065 } } do
      S.slab("detail", b[1], b[2], b[3], b[4], 0.03, 0.05, IRONL)
    end
  end
end
S.mould("detail", { { 0.03, sill - 0.05 }, { 0.09, sill - 0.04 }, { 0.09, sill + 0.01 }, { -inset, sill + 0.03 } }, x0, x1, IRONL)
local zb, zf = -inset - 0.02, -inset + 0.06
local bar = 2.72
S.slab("detail", x0, x0 + 0.06, sill, head, zb, zf, IRONL)
S.slab("detail", x1 - 0.06, x1, sill, head, zb, zf, IRONL)
S.slab("detail", x0, x1, head - 0.06, head, zb, zf, IRONL)
S.slab("detail", x0, x1, bar - 0.05, bar + 0.05, zb, zf + 0.02, IRONL)
for i = 1, 2 do
  local x = x0 + (x1 - x0) * i / 3
  local col = mesh.revolve(mesh.profile.open{ { 0.045, 0 }, { 0.045, 0.10 }, { 0.026, 0.14 }, { 0.022, 1.1 }, { 0.026, bar - sill - 0.22 }, { 0.045, bar - sill - 0.12 }, { 0.05, bar - sill - 0.05 } },
                           { segs = 10, color = IRONL })
  S.put("detail", mesh.translate(col, { x, sill + 0.02, -inset + 0.02 }))
end
do
  local n = 12
  for i = 1, n - 1 do
    local x = x0 + (x1 - x0) * i / n
    S.slab("detail", x - 0.012, x + 0.012, bar + 0.05, head - 0.06, zb, zf - 0.02, IRONL)
  end
  local y = (bar + head) / 2
  S.slab("detail", x0 + 0.06, x1 - 0.06, y - 0.012, y + 0.012, zb, zf - 0.02, IRONL)
end
return S.model()
