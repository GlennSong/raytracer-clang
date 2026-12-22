-- ONE BEAM of the loft's frame (facade_kits.lua `beam`): `len` long from the origin along +x, its TOP at y = 0, centred
-- on z = 0; "girder" or "joist". Old timber: the arrises rubbed off (girders), every beam its own tone, the grain along it.
local a = args or {}
local len, w, h = a.len or 5, a.w or 0.28, a.h or 0.34
local c = a.color or { 0.44, 0.27, 0.145 }
local s = math.sin(len * 91.7 + w * 13) * 43758.5453
local k = 0.86 + 0.26 * (s - math.floor(s))
local col = { c[1] * k, c[2] * k, c[3] * k }
local ch = a.kind == "girder" and 0.018 or 0
local ring = ch > 0 and { { -w / 2, 0 }, { -w / 2, -h + ch }, { -w / 2 + ch, -h }, { w / 2 - ch, -h }, { w / 2, -h + ch }, { w / 2, 0 } }
                     or { { -w / 2, 0 }, { -w / 2, -h }, { w / 2, -h }, { w / 2, 0 } }
local parts = {}
local run = 0
for i = 1, #ring - 1 do                     -- the two sides and the underside: the top is against the boards
  local p, q = ring[i], ring[i + 1]
  local dz, dy = q[1] - p[1], q[2] - p[2]
  local l = math.sqrt(dz * dz + dy * dy)
  parts[#parts + 1] = mesh.quad({ 0, p[2], p[1] }, { len, p[2], p[1] }, { len, q[2], q[1] }, { 0, q[2], q[1] }, { 0, -dz / l, dy / l }, col,
                                { { run * 2, k * 7 }, { run * 2, k * 7 + len * 2 }, { (run + l) * 2, k * 7 + len * 2 }, { (run + l) * 2, k * 7 } })
  run = run + l
end
for _, e in ipairs{ { 0, -1 }, { len, 1 } } do
  local face = {}
  for i, p in ipairs(ring) do face[i] = { e[1], p[2], p[1] } end
  parts[#parts + 1] = mesh.polygon(face, {}, { e[2], 0, 0 }, { col[1] * 0.8, col[2] * 0.8, col[3] * 0.8 })
end
local m = model.new()
m:material("wood", material.new{ surface = "woodgrain", roughness = 0.6 })
m:add(mesh.merge(parts), "wood")
return m
