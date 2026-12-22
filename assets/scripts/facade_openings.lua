-- WHAT EVERY KIT CUTS IN A WALL AND PUTS IN THE HOLE (facade_kits.lua): the wall round an opening, its sides, a course,
-- corner stones, an arch's ring, sash windows, a pair of casements, louvred shutters, a door's leaf.
--
-- `local B = require("facade_openings")(S, o)`: S a maker (facade_shapes.lua), `o` the bay: w, h, x0, x1, sill, head, rise,
-- inset, wallMat, WALL, STONE, left_end, right_end, ml, mr, quoins, leaf. A door sets `o.sill = 0` before it cuts its wall.
local F = require "facade_shapes"
local shade, roll = F.shade, F.roll

return function(S, o)
local B = {}
local w, h, x0, x1, rise, inset = o.w, o.h, o.x0, o.x1, o.rise, o.inset
local wallMat, WALL, STONE, ml, mr = o.wallMat, o.WALL, o.STONE, o.ml, o.mr

-- the wall's face at `z` with the opening left out
function B.wall(part, col, pts, z, xa, xb, y0, y1)
  z, xa, xb, y0, y1 = z or 0, xa or 0, xb or w, y0 or 0, y1 or h
  local n = { 0, 0, 1 }
  local function q(l, r, b, t) if r - l > 1e-4 and t - b > 1e-4 then S.quad(part, { l, b, z }, { r, b, z }, { r, t, z }, { l, t, z }, n, col) end end
  q(xa, x0, y0, y1); q(x1, xb, y0, y1); q(x0, x1, y0, o.sill)
  for i = 1, #pts - 1 do
    local p, r = pts[i], pts[i + 1]
    S.quad(part, { p[1], p[2], z }, { r[1], r[2], z }, { r[1], y1, z }, { p[1], y1, z }, n, col)
  end
end
-- the opening's sides, `d` deep, from the wall's face at `z`
function B.reveals(part, col, pts, cx, cy, d, z)
  z = z or 0
  local spring = pts[1][2]
  S.quad(part, { x0, o.sill, -d }, { x0, o.sill, z }, { x0, spring, z }, { x0, spring, -d }, { 1, 0, 0 }, col)
  S.quad(part, { x1, o.sill, -d }, { x1, o.sill, z }, { x1, spring, z }, { x1, spring, -d }, { -1, 0, 0 }, col)
  S.quad(part, { x0, o.sill, -d }, { x1, o.sill, -d }, { x1, o.sill, z }, { x0, o.sill, z }, { 0, 1, 0 }, col)
  for i = 1, #pts - 1 do
    local p, q = pts[i], pts[i + 1]
    local nx, ny = cx - (p[1] + q[1]) / 2, cy - (p[2] + q[2]) / 2
    local l = math.sqrt(nx * nx + ny * ny)
    S.quad(part, { p[1], p[2], -d }, { q[1], q[2], -d }, { q[1], q[2], z }, { p[1], p[2], z }, { nx / l, ny / l, 0 }, col)
  end
end
-- a bar the street sees from the front and the sides only: its back is in the glass or the wall
function B.bar(part, xa, xb, y0, y1, zb, zf, col, noends)
  S.quad(part, { xa, y0, zf }, { xb, y0, zf }, { xb, y1, zf }, { xa, y1, zf }, { 0, 0, 1 }, col)
  S.quad(part, { xa, y1, zb }, { xb, y1, zb }, { xb, y1, zf }, { xa, y1, zf }, { 0, 1, 0 }, col)
  S.quad(part, { xa, y0, zb }, { xb, y0, zb }, { xb, y0, zf }, { xa, y0, zf }, { 0, -1, 0 }, col)
  if noends then return end
  S.quad(part, { xa, y0, zb }, { xa, y0, zf }, { xa, y1, zf }, { xa, y1, zb }, { -1, 0, 0 }, col)
  S.quad(part, { xb, y0, zb }, { xb, y0, zf }, { xb, y1, zf }, { xb, y1, zb }, { 1, 0, 0 }, col)
end
-- the building's corner: long and short stones by turns where it has them
function B.corner(y0, y1)
  if o.quoins then
    local n = math.max(2, math.floor((y1 - y0) / 0.4 + 0.5))
    local s = (y1 - y0) / n
    for i = 0, n - 1 do
      local len = i % 2 == 0 and 0.50 or 0.32
      local b, t = y0 + i * s + 0.012, y0 + (i + 1) * s - 0.012
      if o.left_end and ml > 0.2 then S.slab("trim", 0, len, b, t, 0, 0.045, STONE, ml, 0) end
      if o.right_end and mr > 0.2 then S.slab("trim", w - len, w, b, t, 0, 0.045, STONE, 0, mr) end
    end
  end
end

-- an arch's ring, `t` broad and `z` proud: bricks on edge (each its own shade) or smooth stone
function B.ring(pts, cx, cy, t, mat, col, bricks, look)
  local function out(p, r, z) local dx, dy = p[1] - cx, p[2] - cy; local l = math.sqrt(dx * dx + dy * dy); return { p[1] + dx / l * r, p[2] + dy / l * r, z } end
  for i = 1, #pts - 1 do
    local p, q, z = pts[i], pts[i + 1], 0.05
    local c = shade(col, bricks and (0.9 + 0.25 * roll(i, look)) or 1)
    S.quad(mat, out(p, 0, z), out(q, 0, z), out(q, t, z), out(p, t, z), { 0, 0, 1 }, c)
    local mx, my = (p[1] + q[1]) / 2 - cx, (p[2] + q[2]) / 2 - cy
    local l = math.sqrt(mx * mx + my * my)
    S.quad(mat, out(p, t, 0), out(q, t, 0), out(q, t, z), out(p, t, z), { mx / l, my / l, 0 }, c)
    S.quad(mat, out(p, 0, 0), out(q, 0, 0), out(q, 0, z), out(p, 0, z), { -mx / l, -my / l, 0 }, c)
  end
end
-- THE SASHES: a boxed frame, and in it one or two windows that slide; the upper sash stands in front of the lower
function B.sashes(pts, cy, SASH, panes, variant, storey, look)
  local cx, spring = (x0 + x1) / 2, pts[1][2]
  local zb, zf, fw = -inset, -inset * 0.35, 0.055
  B.bar("detail", x0, x0 + fw, o.sill, spring, zb, zf, SASH); B.bar("detail", x1 - fw, x1, o.sill, spring, zb, zf, SASH)
  B.bar("detail", x0 + fw, x1 - fw, o.sill, o.sill + 0.05, zb, zf, SASH, true)
  if rise > 0 then
    for i = 1, #pts - 1 do
      local p, q = pts[i], pts[i + 1]
      local function inn(s) local dx, dy = cx - s[1], cy - s[2]; local l = math.sqrt(dx * dx + dy * dy); return { s[1] + dx / l * fw, s[2] + dy / l * fw } end
      local pi, qi = inn(p), inn(q)
      S.quad("detail", { pi[1], pi[2], zf }, { qi[1], qi[2], zf }, { q[1], q[2], zf }, { p[1], p[2], zf }, { 0, 0, 1 }, SASH)
    end
    B.bar("detail", x0 + fw, x1 - fw, spring - 0.03, spring + 0.03, zb, zf, SASH, true)
  else
    B.bar("detail", x0 + fw, x1 - fw, o.head - fw, o.head, zb, zf, SASH, true)
  end
  local lights = x1 - x0 > 1.45 and 2 or 1
  if lights == 2 then
    B.bar("detail", cx - 0.06, cx + 0.06, o.sill + 0.05, spring - (rise > 0 and 0.03 or fw), zb, zf, SASH)
    if rise > 0 then B.bar("detail", cx - 0.02, cx + 0.02, spring + 0.03, o.head - fw, zb, zf - 0.02, SASH) end
  end
  local mid = o.sill + (spring - o.sill) * 0.5
  for i = 0, lights - 1 do
    local l = lights == 1 and x0 + fw or (i == 0 and x0 + fw or cx + 0.06)
    local r = lights == 1 and x1 - fw or (i == 0 and cx - 0.06 or x1 - fw)
    B.bar("detail", l, r, mid - 0.025, mid + 0.025, zb, zf - 0.015, SASH, true)
    B.bar("detail", l, r, o.sill + 0.05, o.sill + 0.12, zb, zf - 0.03, SASH, true)      -- the lower sash's rail
    if panes then   -- panes: one bar down the upper sash
      local m = (l + r) / 2
      B.bar("detail", m - 0.012, m + 0.012, mid + 0.025, spring - (rise > 0 and 0.03 or fw), zb, zf - 0.03, SASH)
    end
    -- a blind somebody pulled part way down, against the glass on the street side (a far pane is opaque)
    local pull = roll(i + variant * 3.1, storey * 1.7 + look)
    if pull > 0.70 then
      local yb = spring - (spring - o.sill) * (pull - 0.6) * 1.8
      S.quad("trim", { l, yb, zb + 0.004 }, { r, yb, zb + 0.004 }, { r, spring - 0.03, zb + 0.004 }, { l, spring - 0.03, zb + 0.004 }, { 0, 0, 1 }, { 0.56, 0.53, 0.46 })
    end
  end
end
function B.leaf(z, col)   -- a building nobody can go into still has its door
  if not o.leaf then return end
  S.quad("door", { x0, 0, z }, { x1, 0, z }, { x1, o.head, z }, { x0, o.head, z }, { 0, 0, 1 }, col)
  local m = (x0 + x1) / 2
  for _, s in ipairs{ { x0 + 0.12, m - 0.08 }, { m + 0.08, x1 - 0.12 } } do
    for _, y in ipairs{ { 0.25, 0.95 }, { 1.15, o.head - 0.2 } } do B.bar("door", s[1], s[2], y[1], y[2], z, z + 0.02, shade(col, 0.8)) end
  end
end
-- CASEMENTS: two leaves that open like doors, meeting in the middle, `rows` panes high; a fanlight in an arch
function B.casements(pts, cy, col, rows)
  local cx, spring = (x0 + x1) / 2, pts[1][2]
  local zb, zf, fw = -inset, -inset * 0.35, 0.05
  B.bar("detail", x0, x0 + fw, o.sill, spring, zb, zf, col); B.bar("detail", x1 - fw, x1, o.sill, spring, zb, zf, col)
  B.bar("detail", x0 + fw, x1 - fw, o.sill, o.sill + 0.09, zb, zf, col, true)
  local top = spring - fw
  if rise > 0 then
    for i = 1, #pts - 1 do
      local p, q = pts[i], pts[i + 1]
      local function inn(s) local dx, dy = cx - s[1], cy - s[2]; local l = math.sqrt(dx * dx + dy * dy); return { s[1] + dx / l * fw, s[2] + dy / l * fw } end
      local pi, qi = inn(p), inn(q)
      S.quad("detail", { pi[1], pi[2], zf }, { qi[1], qi[2], zf }, { q[1], q[2], zf }, { p[1], p[2], zf }, { 0, 0, 1 }, col)
    end
    B.bar("detail", cx - 0.015, cx + 0.015, spring, o.head - fw, zb, zf - 0.03, col)
    B.bar("detail", x0 + fw, x1 - fw, spring - fw, spring + 0.02, zb, zf, col, true)
  else
    B.bar("detail", x0 + fw, x1 - fw, spring - fw, spring, zb, zf, col, true)
  end
  B.bar("detail", cx - 0.05, cx + 0.05, o.sill + 0.09, top, zb, zf + 0.012, col)
  for r = 1, rows - 1 do
    local y = o.sill + 0.09 + (top - o.sill - 0.09) * r / rows
    B.bar("detail", x0 + fw, cx - 0.05, y - 0.012, y + 0.012, zb, zf - 0.03, col, true)
    B.bar("detail", cx + 0.05, x1 - fw, y - 0.012, y + 0.012, zb, zf - 0.03, col, true)
  end
end
-- A PAIR OF SHUTTERS folded back against the wall, each half the window wide: louvred, or boards on two battens
function B.shutters(top, col, louvred, gap)
  local sw = math.min((x1 - x0) / 2, x0 - (gap or 0.03) - 0.05)
  if sw < 0.25 then return end
  local b, dark = o.sill - 0.02, shade(col, 0.72)
  for _, l in ipairs{ x0 - (gap or 0.03) - sw, x1 + (gap or 0.03) } do
    local r = l + sw
    if louvred then
      local e, m = 0.06, (b + top) / 2
      B.bar("detail", l, l + e, b, top, 0.01, 0.055, col); B.bar("detail", r - e, r, b, top, 0.01, 0.055, col)
      for _, y in ipairs{ b, m - e / 2, top - e } do B.bar("detail", l + e, r - e, y, y + e, 0.01, 0.055, col, true) end
      for _, s in ipairs{ { b + e, m - e / 2 }, { m + e / 2, top - e } } do
        local n = math.max(3, math.floor((s[2] - s[1]) / 0.15 + 0.5))
        local d = (s[2] - s[1]) / n
        for i = 0, n - 1 do   -- each slat leans out at its foot
          local y = s[1] + d * i
          S.quad("detail", { l + e, y, 0.05 }, { r - e, y, 0.05 }, { r - e, y + d, 0.018 }, { l + e, y + d, 0.018 }, { 0, 0.032 / math.sqrt(d * d + 0.001024), d / math.sqrt(d * d + 0.001024) }, i % 2 == 0 and col or shade(col, 0.9))
        end
      end
    else
      B.bar("detail", l, r, b, top, 0.01, 0.045, col)
      for i = 1, 3 do   -- the joints of the boards
        local x = l + sw * i / 4
        S.quad("detail", { x - 0.005, b, 0.047 }, { x + 0.005, b, 0.047 }, { x + 0.005, top, 0.047 }, { x - 0.005, top, 0.047 }, { 0, 0, 1 }, shade(col, 0.4))
      end
      for _, y in ipairs{ b + 0.22, top - 0.32 } do B.bar("detail", l + 0.03, r - 0.03, y, y + 0.10, 0.045, 0.07, dark, true) end
    end
  end
end
-- AN IRON BALCONY as deep as a flower pot: a stone slab on consoles at floor level, a railing of bars, xa to xb
function B.balcony(xa, xb, depth, stone)
  local IRON, H = { 0.035, 0.037, 0.04 }, 1.0
  S.slab("trim", xa, xb, -0.13, 0.0, 0, depth, stone)
  S.slab("trim", xa + 0.03, xb - 0.03, -0.20, -0.13, 0, depth - 0.05, stone)
  for _, x in ipairs{ xa + 0.12, xb - 0.28 } do
    S.plate("trim", { { 0, -0.62 }, { 0.09, -0.56 }, { depth * 0.72, -0.27 }, { depth * 0.72, -0.20 }, { 0, -0.20 } }, x, x + 0.16, stone)
  end
  local zf = depth - 0.05
  for _, y in ipairs{ 0.08, H - 0.16, H } do
    local t = y == H and 0.035 or 0.02
    S.slab("detail", xa + 0.03, xb - 0.03, y, y + t, zf - t, zf, IRON)
    for _, x in ipairs{ xa + 0.03, xb - 0.03 - t } do S.slab("detail", x, x + t, y, y + t, 0, zf - t, IRON) end
  end
  local function upright(x, z)   -- a bar's four sides; its ends are in the rails
    local r = 0.007
    for _, f in ipairs{ { -r, r, r, r, 0, 1 }, { r, r, r, -r, 1, 0 }, { r, -r, -r, -r, 0, -1 }, { -r, -r, -r, r, -1, 0 } } do
      S.quad("detail", { x + f[1], 0, z + f[2] }, { x + f[3], 0, z + f[4] }, { x + f[3], H, z + f[4] }, { x + f[1], H, z + f[2] }, { f[5], 0, f[6] }, IRON)
    end
  end
  local n = math.floor((xb - xa - 0.1) / 0.14 + 0.5)
  for i = 0, n do
    local x = xa + 0.045 + (xb - xa - 0.09) * i / n
    upright(x, zf - 0.010)
  end
  for _, x in ipairs{ xa + 0.04, xb - 0.04 } do
    for i = 1, 2 do upright(x, zf * i / 3) end
  end
end
-- A FLOWER BOX on the sill of one window in a few (the dice `a`, `b` over `from`): a box of `col` and five tufts
function B.flowers(a, b, from, col, tone)
  if roll(a, b) <= from then return end
  local cx = (x0 + x1) / 2
  local yb, zb = o.sill - 0.012, 0.02
  B.bar("wood", x0 + 0.06, x1 - 0.06, yb, yb + 0.17, zb, 0.24, col)
  local n = 5
  for i = 0, n - 1 do
    local r = 0.09 + 0.045 * roll(i, b)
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

return B
end
