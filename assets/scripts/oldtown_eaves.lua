-- UNDER THE EAVES OF A PITCHED ROOF (facade_kits.lua `eaves`), along one wall `w` long: y = 0 is the wall's top, and the
-- roof's underside comes down from it as it goes out, `pitch` a metre, for `over` metres.
--   timber, plaster   the rafters' feet, one every 60 cm      french, stone   a moulded cornice on small blocks
local F = require "facade_shapes"
local a = args or {}
local w, pitch, over = a.w or 10, a.pitch or 0.6, a.over or 0.45
local ml, mr = a.left or 1, a.right or 1
local STONE, OAK = a.trim or { 0.78, 0.74, 0.65 }, { 0.15, 0.10, 0.065 }
local style = a.style or "french"
local S = F.maker()
local function under(z) return 0.045 - z * pitch end
if style == "french" or style == "stone" then
  S.mould("trim", { { 0, -0.62 }, { 0.05, -0.60 }, { 0.05, -0.52 }, { 0.03, -0.50 }, { 0.03, -0.30 }, { 0.17, under(0.17) - 0.13 }, { 0.17, under(0.17) - 0.06 }, { 0.24, under(0.24) - 0.01 } }, 0, w, STONE, ml, mr)
  if a.full ~= false then
    local n = math.max(1, math.floor(w / 0.42 + 0.5))
    for i = 0, n - 1 do local x = (i + 0.5) * w / n; S.slab("trim", x - 0.085, x + 0.085, -0.44, -0.30, 0.03, 0.10, STONE) end
  end
elseif a.full ~= false then
  S.slab("wood", 0, w, -0.20, -0.03, 0, 0.05, OAK, ml, mr)
  local n, z1 = math.max(1, math.floor(w / 0.7 + 0.5)), over - 0.05
  for i = 0, n - 1 do
    local x = (i + 0.5) * w / n
    local col, l, r = F.shade(OAK, 0.85 + 0.3 * F.roll(i, w)), x - 0.05, x + 0.05   -- its two sides, its foot and its underside
    local b0, b1, t0, t1 = under(0) - 0.15, under(z1) - 0.11, under(0), under(z1)
    for _, e in ipairs{ { l, -1 }, { r, 1 } } do S.quad("wood", { e[1], b0, 0 }, { e[1], b1, z1 }, { e[1], t1, z1 }, { e[1], t0, 0 }, { e[2], 0, 0 }, col) end
    S.quad("wood", { l, b1, z1 }, { r, b1, z1 }, { r, t1, z1 }, { l, t1, z1 }, { 0, 0, 1 }, col)
    local k = math.sqrt(z1 * z1 + (b0 - b1) ^ 2)
    S.quad("wood", { l, b0, 0 }, { r, b0, 0 }, { r, b1, z1 }, { l, b1, z1 }, { 0, -z1 / k, -(b0 - b1) / k }, col)
  end
end
return S.model()
