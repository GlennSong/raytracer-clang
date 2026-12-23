-- THE BRICK LOFT'S CORNICE (facade_kits.lua `brick_iron_loft`), along one roof edge `w` long: y = 0 is the roof, the
-- parapet stands `parapet` over it. Pressed iron, painted the shopfront's green: an architrave bead, a panelled frieze,
-- a big scrolled bracket on every pier line with a finial block, small modillions between them, and the deep crown
-- moulding they carry. Mitred at the corners.
local F = require "facade_shapes"
local a = args or {}
local w, bay = a.w or 12.6, a.bay or 4.2
local ml, mr = a.left or 1, a.right or 1
local IRON, IRONL = { 0.035, 0.062, 0.052 }, { 0.052, 0.093, 0.078 }
local S = F.maker()
if a.full == false then
  S.slab("detail", 0, w, -0.55, 0.10, 0, 0.18, IRON, ml, mr)
  S.slab("detail", 0, w, 0.10, 0.52, 0, 0.72, IRONL, ml, mr)
  return S.model()
end
-- the architrave and the frieze's field
S.mould("detail", { { 0.13, -0.62 }, { 0.20, -0.60 }, { 0.20, -0.54 }, { 0.17, -0.50 }, { 0.15, -0.50 }, { 0.15, 0.06 } }, 0, w, IRON, ml, mr)
-- the soffit, and the crown: fascia, a cove, a round, the drip
local crown = { { 0.15, 0.06 }, { 0.24, 0.06 }, { 0.24, 0.12 }, { 0.66, 0.12 }, { 0.66, 0.24 }, { 0.68, 0.24 } }
for i = 0, 6 do local t = i / 6 * math.pi / 2; crown[#crown + 1] = { 0.68 + 0.13 * (1 - math.cos(t)), 0.25 + 0.17 * math.sin(t) } end
crown[#crown + 1] = { 0.84, 0.42 }
crown[#crown + 1] = { 0.84, 0.48 }
crown[#crown + 1] = { 0.0, 0.62 }
S.mould("detail", crown, 0, w, IRONL, ml, mr)
-- the brackets: a scroll drawn as its outline, swelling out from the frieze
local scroll = { { 0.15, -0.72 }, { 0.22, -0.78 }, { 0.29, -0.74 }, { 0.31, -0.66 }, { 0.28, -0.56 }, { 0.27, -0.44 }, { 0.31, -0.30 }, { 0.41, -0.17 },
                 { 0.52, -0.09 }, { 0.60, -0.02 }, { 0.62, 0.06 }, { 0.62, 0.12 }, { 0.15, 0.12 } }
local bays = math.max(1, math.floor(w / bay + 0.5))
local function bracket(x)
  S.plate("detail", scroll, x - 0.11, x + 0.11, IRONL)
  local rib = {}
  for i, p in ipairs(scroll) do rib[i] = { p[1] + (i > 1 and i < 12 and 0.022 or 0), p[2] } end
  S.plate("detail", rib, x - 0.035, x + 0.035, IRON)
end
for i = 0, bays do
  local x = math.min(math.max(i * bay, 0.24), w - 0.24)
  bracket(x)
  -- the frieze between two brackets: three sunk panels and the modillions over them
  if i < bays then
    local xa, xb = i * bay + (i == 0 and 0.42 or 0.18), (i + 1) * bay - (i == bays - 1 and 0.42 or 0.18)
    local n = 3
    local pw = (xb - xa) / n
    for k = 0, n - 1 do
      local l, r = xa + pw * k + 0.05, xa + pw * (k + 1) - 0.05
      for _, b in ipairs{ { l, r, -0.42, -0.385 }, { l, r, -0.115, -0.08 }, { l, l + 0.035, -0.385, -0.115 }, { r - 0.035, r, -0.385, -0.115 } } do
        S.slab("detail", b[1], b[2], b[3], b[4], 0.15, 0.175, IRONL)
      end
    end
    local m = math.floor((xb - xa) / 0.36 + 0.5)
    for k = 0, m - 1 do
      local xm = xa + (k + 0.5) * (xb - xa) / m
      S.plate("detail", { { 0.24, 0.0 }, { 0.30, -0.01 }, { 0.46, 0.05 }, { 0.54, 0.12 }, { 0.24, 0.12 } }, xm - 0.06, xm + 0.06, IRONL)
    end
  end
end
return S.model()
