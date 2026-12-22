-- THE TOP OF A MODERN OR A PREWAR FRONT (facade_kits.lua), along one roof edge `w` long: y = 0 is the roof.
--   prewar   a deep stone cornice on a row of blocks      any other   a plain band and a thin metal coping
local F = require "facade_shapes"
local a = args or {}
local w, ml, mr = a.w or 10.5, a.left or 1, a.right or 1
local STONE, WALL, mat, style = a.trim or { 0.7, 0.68, 0.62 }, a.color or { 0.7, 0.68, 0.62 }, a.wall or "concrete", a.style or "prewar"
local S = F.maker()
local out = style == "precast" and 0.26 or style == "brick" and 0.13 or 0.08
if style ~= "prewar" then
  S.slab(mat, 0, w, -0.14, 0.30, 0, out, WALL, ml, mr)
  S.slab("detail", 0, w, 0.30, 0.36, 0, out + 0.05, F.shade(STONE, 0.35), ml, mr)
  return S.model()
end
if a.full == false then S.slab("trim", 0, w, -0.45, 0.22, 0, 0.45, STONE, ml, mr); return S.model() end
S.mould("trim", { { 0, -0.95 }, { 0.24, -0.93 }, { 0.24, -0.84 }, { 0.21, -0.82 }, { 0.21, -0.12 }, { 0.52, -0.12 }, { 0.52, 0.02 }, { 0.64, 0.18 }, { 0.64, 0.25 }, { 0, 0.40 } }, 0, w, STONE, ml, mr)
local n = math.max(1, math.floor(w / 0.62 + 0.5))
for i = 0, n - 1 do local x = (i + 0.5) * w / n; S.slab("trim", x - 0.12, x + 0.12, -0.38, -0.12, 0.21, 0.46, STONE) end
return S.model()
