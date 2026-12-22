-- fleet_v2_gallery.lua -- every fleet v2 body (vehicle_kit.lua, on the poly.* kit) in a row, 5 m apart
-- along x, noses toward +z, for judging shape and materials. opts.level = subdivision level (default 0),
-- opts.levels = several, a row each 9 m behind the last (faceted against smooth, side by side), opts.only = a list
-- of spec names.

local kit = require "vehicle_kit"
local opts = args or {}
local level = opts.level or 0
local ORDER = opts.only or { "sedan", "taxi", "hatchback", "suv", "jeep", "convertible", "pickup",
                             "step_van", "small_truck", "semi", "semi_tanker" }

local m = model.new()
-- each finish as the kit names it (kit.FINISH, the one table)
local MATS = setmetatable({
  body  = material.new{ roughness = 0.30, metallic = 0.55 },
  glass = material.new{ roughness = 0.04, metallic = 0.0, opacity = 0.30, two_sided = true },
  sign     = material.new{ roughness = 0.30, metallic = 0.0, emission = { 0.9, 0.7, 0.1 } },
  lamp     = material.new{ roughness = 0.15, metallic = 0.0, emission = { 0.9, 0.88, 0.8 } },
  lamp_red = material.new{ roughness = 0.20, metallic = 0.0, emission = { 0.6, 0.02, 0.02 } },
}, { __index = function(t, mat)
  local f = kit.finish(mat)
  t[mat] = material.new{ roughness = f.inside and 0.9 or f.rough or 0.5, metallic = f.metal and 1.0 or 0.0 }
  return t[mat]
end })
local SPACING = 5.0
if #ORDER > 10 then SPACING = 5.0 end
local n = #ORDER
m:add(scope{ origin = { -6, -0.3, -24 }, size = { SPACING * n + 6, 0.3, 34 } }:box{ 0.30, 0.32, 0.34 })

-- opts.forms: each car's three drawn forms (vehicles.lua kit_forms) in rows 9 m apart -- near, mid-range, far -- in its
-- fleet colour, the way the city draws them
if opts.forms then
  local vehicle = require "vehicles"
  for i, name in ipairs(ORDER) do
    local x = (i - 1) * SPACING
    local P = kit.SPECS[name]()
    local f = vehicle.kit_forms(name, P.color or { 0.5, 0.5, 0.5 })
    for row, key in ipairs({ "near", "mid", "far" }) do
      if f[key] then
        local lift = 0
        local lo, hi = nil, nil
        mesh.move_by(f[key], function(_, p) if not lo or p[2] < lo then lo = p[2] end end)
        m:add(mesh.translate(f[key], { x, -(lo or 0), -(row - 1) * 9 }), MATS.body)
        print(string.format("[forms] %s %s %d tris", name, key, mesh.audit(f[key]).tris))
      end
    end
  end
  return m
end
for row, level in ipairs(opts.levels or { level }) do
for i, name in ipairs(ORDER) do
  local x = (i - 1) * SPACING
  local P = kit.SPECS[name]()
  local car = kit.build(P, level, { fine = level > 0 })
  local zoff = -(row - 1) * 9
  if name == "semi" or name == "semi_tanker" then zoff = zoff + car.length * 0.5 - 2.4 end   -- the tractor's nose in line with the others
  for part, mm in pairs(car.parts) do
    m:add(mesh.translate(mesh.paint(mm, kit.tint(P, part)), { x, car.lift, zoff }), MATS[part])
  end
  for part, mm in pairs(car.cabin or {}) do
    m:add(mesh.translate(mesh.paint(mm, kit.tint(P, part)), { x, car.lift, zoff }), MATS[part])
  end
  if car.saloon then m:add(mesh.translate(car.saloon, { x, car.lift, zoff }), MATS.seat) end
  if car.driver_seat and car.cabin then
    local ds = car.driver_seat
    m:add(mesh.translate(mesh.occupant{ back_angle = 22 }, { x + ds[1], ds[2] + car.lift, ds[3] + zoff }), MATS.seat)
  end
  local wheel = kit.wheel(P, level > 0 and 2 or 1)
  for _, w in ipairs(car.wheels) do
    local at = { x + w.pos[1], w.pos[2] + car.lift, w.pos[3] + zoff }
    for mat, mm in pairs(wheel) do
      local own = mesh.paint(w.pos[1] > 0 and mm or mesh.rotate_y(mm, math.pi), kit.tint(P, mat))
      m:add(mesh.translate(own, at), MATS[mat])
      if w.dual then   -- the inner tyre of a dual pair
        m:add(mesh.translate(own, { at[1] - (w.pos[1] > 0 and 1 or -1) * (w.width + 0.03), at[2], at[3] }), MATS[mat])
      end
    end
  end
  if car.spare then
    local sp = mesh.rotate_y(mesh.paint(wheel.tyre, kit.tint(P, "tyre")), math.pi * 0.5)
    m:add(mesh.translate(sp, { x + car.spare[1], car.spare[2] + car.lift, car.spare[3] + zoff }), MATS.tyre)
  end
end
end
return m
