-- AN ORDINARY TOWN BUILDING'S CORNICE (facade_kits.lua `town_masonry`), along one roof edge `w` long: y = 0 is the
-- roof, the parapet stands `parapet` over it. `look` is the building's (town_bay.lua): stone on a row of blocks, brick
-- stepped out course by course, a deep moulding on brackets, or a plain band where the piers end.
local F = require "facade_shapes"
local a = args or {}
local w, bay = a.w or 10.5, a.bay or 3.5
local ml, mr = a.left or 1, a.right or 1
local STONE, WALL = a.trim or { 0.8, 0.78, 0.72 }, a.color or { 0.55, 0.28, 0.2 }
local mat = a.wall or "brick"
local style = (a.look or 0) % 4
local S = F.maker()
if a.full == false then
  S.slab(style == 1 and mat or "trim", 0, w, -0.30, 0.10, 0, 0.26, style == 1 and WALL or STONE, ml, mr)
  return S.model()
end
local function row(step, half, y0, y1, z0, z1, part, col)
  local n = math.max(1, math.floor(w / step + 0.5))
  for i = 0, n - 1 do local x = (i + 0.5) * w / n; S.slab(part, x - half, x + half, y0, y1, z0, z1, col) end
end
if style == 1 then       -- brick: little blocks, then three courses each out over the last
  row(0.44, 0.10, -0.40, -0.22, 0, 0.07, mat, F.shade(WALL, 0.9))
  S.mould(mat, { { 0, -0.22 }, { 0.10, -0.22 }, { 0.10, -0.12 }, { 0.15, -0.12 }, { 0.15, -0.02 }, { 0.20, -0.02 }, { 0.20, 0.08 }, { 0, 0.08 } }, 0, w, WALL, ml, mr)
  S.mould("trim", { { 0, 0.08 }, { 0.24, 0.08 }, { 0.24, 0.14 }, { 0, 0.20 } }, 0, w, STONE, ml, mr)
elseif style == 2 then   -- a frieze, a bracket on every pier and one between, the crown they carry
  S.mould("trim", { { 0, -0.62 }, { 0.07, -0.60 }, { 0.07, -0.54 }, { 0.04, -0.52 }, { 0.04, 0.02 }, { 0.42, 0.02 }, { 0.42, 0.12 }, { 0.50, 0.24 }, { 0.50, 0.29 }, { 0, 0.40 } }, 0, w, STONE, ml, mr)
  local n = math.max(1, math.floor(w / bay + 0.5)) * 2
  for i = 0, n do
    local x = math.min(math.max(i * w / n, 0.14), w - 0.14)
    S.plate("trim", { { 0.04, -0.46 }, { 0.10, -0.46 }, { 0.16, -0.24 }, { 0.34, -0.08 }, { 0.36, 0.02 }, { 0.04, 0.02 } }, x - 0.07, x + 0.07, STONE)
  end
elseif style == 3 then   -- the piers end under a plain band and a thin coping
  S.slab(mat, 0, w, -0.34, 0.02, 0, 0.12, WALL, ml, mr)
  S.mould("trim", { { 0, 0.02 }, { 0.17, 0.02 }, { 0.17, 0.12 }, { 0, 0.17 } }, 0, w, STONE, ml, mr)
else                     -- stone: a bead, a row of small blocks, the crown
  S.mould("trim", { { 0, -0.36 }, { 0.06, -0.34 }, { 0.06, -0.26 }, { 0.04, -0.24 }, { 0.04, -0.06 }, { 0.20, -0.06 }, { 0.20, 0.02 }, { 0.29, 0.13 }, { 0.29, 0.18 }, { 0, 0.27 } }, 0, w, STONE, ml, mr)
  row(0.34, 0.075, -0.20, -0.06, 0.04, 0.15, "trim", STONE)
end
return S.model()
