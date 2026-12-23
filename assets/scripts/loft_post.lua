-- ONE POST of the loft's frame (facade_kits.lua `post`): heavy timber `w` square with its arrises chamfered between two
-- square ends, on an iron shoe, under an iron cap whose two wings carry the girder (along x). `h` from floor to girder.
local a = args or {}
local h, w, g = a.h or 2.9, a.w or 0.28, a.girder or 0.28
local c = a.color or { 0.44, 0.27, 0.145 }
local IRON = { 0.05, 0.052, 0.055 }
local r, ch = w / 2, 0.045
local parts, iron = {}, {}
local function ring(k) return { { r - k, r }, { -r + k, r }, { -r, r - k }, { -r, -r + k }, { -r + k, -r }, { r - k, -r }, { r, -r + k }, { r, r - k } } end
local levels = { { 0.03, 0.002 }, { 0.32, 0.002 }, { 0.38, ch }, { h - 0.50, ch }, { h - 0.44, 0.002 }, { h - 0.02, 0.002 } }
for i = 1, #levels - 1 do
  local A, B = ring(levels[i][2]), ring(levels[i + 1][2])
  local ya, yb = levels[i][1], levels[i + 1][1]
  local run = 0
  for k = 1, 8 do
    local n = k % 8 + 1
    local p, q, s, t = A[k], A[n], B[n], B[k]
    local mx, mz = (p[1] + q[1] + s[1] + t[1]) / 4, (p[2] + q[2] + s[2] + t[2]) / 4
    local ex, ez = q[1] - p[1] + s[1] - t[1], q[2] - p[2] + s[2] - t[2]
    local nx, nz = ez, -ex
    if nx * mx + nz * mz < 0 then nx, nz = -nx, -nz end
    local l = math.sqrt(nx * nx + nz * nz)
    parts[#parts + 1] = mesh.quad({ p[1], ya, p[2] }, { q[1], ya, q[2] }, { s[1], yb, s[2] }, { t[1], yb, t[2] }, { nx / l, 0, nz / l }, c,
                                  { { run, ya * 2 }, { run + l, ya * 2 }, { run + l, yb * 2 }, { run, yb * 2 } })
    run = run + l
  end
end
local function box(x, y, z, sx, sy, sz) iron[#iron + 1] = mesh.paint(mesh.translate(mesh.box{ sx, sy, sz }, { x, y, z }), IRON) end
box(0, 0.02, 0, w + 0.10, 0.04, w + 0.10)
box(0, 0.09, 0, w + 0.03, 0.10, w + 0.03)
box(0, h - 0.015, 0, 0.72, 0.03, g + 0.06)                -- the cap's plate under the girder
box(0, h - 0.10, 0, w + 0.03, 0.14, w + 0.03)
for _, sx in ipairs{ -1, 1 } do                            -- the wings' ribs
  local x0, x1 = sx * (r + 0.01), sx * 0.34
  for _, z in ipairs{ -0.09, 0.09 } do
    iron[#iron + 1] = mesh.block({ { x0, h - 0.22, z - 0.012 }, { x0 + sx * 0.03, h - 0.22, z - 0.012 }, { x0 + sx * 0.03, h - 0.22, z + 0.012 }, { x0, h - 0.22, z + 0.012 } },
                                 { { x0, h - 0.03, z - 0.012 }, { x1, h - 0.03, z - 0.012 }, { x1, h - 0.03, z + 0.012 }, { x0, h - 0.03, z + 0.012 } }, IRON)
  end
  for _, z in ipairs{ -g / 2 - 0.015, g / 2 + 0.015 } do   -- the cheeks, bolted through
    box(sx * 0.25, h + 0.07, z, 0.16, 0.16, 0.018)
    box(sx * 0.25, h + 0.07, z + (z > 0 and 0.015 or -0.015), 0.035, 0.035, 0.02)
  end
end
local m = model.new()
m:material("wood", material.new{ surface = "woodgrain", roughness = 0.6 })
m:material("detail", material.new{ roughness = 0.6 })
m:add(mesh.merge(parts), "wood")
m:add(mesh.merge(iron), "detail")
return m
