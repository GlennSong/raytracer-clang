-- FACADE SHAPES: the words a facade kit's pieces are made of (facade_kits.lua). A piece stands in the street's frame:
-- x left to right seen from outside, y up from the storey's floor, z out of the wall, whose face is z = 0.
--
-- MITRES. At a building's corner a course that stands `z` proud must run on past the end of its wall to meet the one
-- round the corner. `ml` and `mr` are how far it runs on at the left and the right end, per metre of z (the grammar
-- works them out from the corner's angle; 1 at a right angle, 0 inside a wall).
local M = {}

function M.shade(c, k) return { c[1] * k, c[2] * k, c[3] * k } end
-- a small steady difference from a number: the same brick is the same brick every time
function M.roll(a, b) local s = math.sin((a or 0) * 127.1 + (b or 0) * 311.7) * 43758.5453; return s - math.floor(s) end

function M.maker()
  local S = { lists = {}, order = {} }
  function S.put(part, m)
    if not S.lists[part] then S.lists[part] = {}; S.order[#S.order + 1] = part end
    local l = S.lists[part]; l[#l + 1] = m
  end
  -- a course from x0 to x1, y0 to y1, z0 (back) to z1 (front), mitred at its ends
  function S.slab(part, x0, x1, y0, y1, z0, z1, col, ml, mr)
    if x1 - x0 < 1e-4 or y1 - y0 < 1e-4 then return end
    ml, mr = ml or 0, mr or 0
    local function ring(y)
      return { { x0 - ml * z0, y, z0 }, { x1 + mr * z0, y, z0 }, { x1 + mr * z1, y, z1 }, { x0 - ml * z1, y, z1 } }
    end
    S.put(part, mesh.block(ring(y0), ring(y1), col))
  end
  -- a flat face looking along `n`
  function S.quad(part, a, b, c, d, n, col) S.put(part, mesh.quad(a, b, c, d, n, col)) end
  -- a moulding: the outline { {z, y}, ... } from its bottom to its top, run from x0 to x1 and mitred
  function S.mould(part, pts, x0, x1, col, ml, mr, close)
    ml, mr = ml or 0, mr or 0
    for i = 1, #pts - 1 do
      local p, q = pts[i], pts[i + 1]
      local dz, dy = q[1] - p[1], q[2] - p[2]
      local l = math.sqrt(dz * dz + dy * dy)
      if l > 1e-5 then
        S.quad(part, { x0 - ml * p[1], p[2], p[1] }, { x1 + mr * p[1], p[2], p[1] }, { x1 + mr * q[1], q[2], q[1] },
               { x0 - ml * q[1], q[2], q[1] }, { 0, -dz / l, dy / l }, col)
      end
    end
    if close then                                     -- the cut ends of a moulding that stops in the open
      for _, e in ipairs{ { x0, -1 }, { x1, 1 } } do
        local ring = {}
        for i, p in ipairs(pts) do ring[i] = { e[1], p[2], p[1] } end
        S.put(part, mesh.polygon(ring, {}, { e[2], 0, 0 }, col))
      end
    end
  end
  -- a flat shape { {z, y}, ... } (closed), x0 to x1 thick: a bracket's side
  function S.plate(part, pts, x0, x1, col)
    local closed = {}
    local area = 0
    for i, p in ipairs(pts) do local q = pts[i % #pts + 1]; area = area + p[1] * q[2] - q[1] * p[2]; closed[i] = p end
    local s = area > 0 and 1 or -1
    for i, p in ipairs(closed) do
      local q = closed[i % #closed + 1]
      local dz, dy = q[1] - p[1], q[2] - p[2]
      local l = math.sqrt(dz * dz + dy * dy)
      if l > 1e-5 then S.quad(part, { x0, p[2], p[1] }, { x1, p[2], p[1] }, { x1, q[2], q[1] }, { x0, q[2], q[1] }, { 0, -dz / l * s, dy / l * s }, col) end
    end
    for _, e in ipairs{ { x0, -1 }, { x1, 1 } } do
      local ring = {}
      for i, p in ipairs(closed) do ring[i] = { e[1], p[2], p[1] } end
      S.put(part, mesh.polygon(ring, {}, { e[2], 0, 0 }, col))
    end
  end
  function S.model()
    local m = model.new()
    for _, part in ipairs(S.order) do
      m:material(part, material.new{ roughness = 0.6 })
      m:add(mesh.merge(S.lists[part]), part)
    end
    return m
  end
  return S
end

-- THE ARCH over an opening x0..x1 that rises `rise` to its crown at `head` (rise 0: a flat head): n + 1 points, left to
-- right, and the circle's centre and radius
function M.arch(x0, x1, head, rise, n)
  local pts = {}
  if rise < 1e-4 then return { { x0, head }, { x1, head } }, (x0 + x1) / 2, -1e6, 1e6 end
  local half, cx = (x1 - x0) / 2, (x0 + x1) / 2
  local R = (rise * rise + half * half) / (2 * rise)
  local cy = head - R
  local a = math.asin(math.min(1, half / R))
  for i = 0, n do
    local t = -a + 2 * a * i / n
    pts[i + 1] = { cx + R * math.sin(t), cy + R * math.cos(t) }
  end
  return pts, cx, cy, R
end

return M
