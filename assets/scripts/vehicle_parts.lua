-- vehicle_parts.lua -- the pieces a car is fitted out with (ADR-0762): wheels, seats, a dashboard, a steering wheel,
-- mirrors, door handles, wipers. Each function returns a LIST of { mat = name, mesh = Mesh } in its own frame;
-- vehicle_kit.lua puts them on a body (kit.fit, kit.interior, kit.wheel) and vehicles.lua paints each material.
--
-- Axes as the kit's: x right (+x the driver's left), y up, z forward. Metres.

-- TWO GRADES of every piece: `fine` for the car the player drives and sits in, `street` for the traffic round it -- the
-- same shapes with plainer edges and without what only a driver sees. This file returns { fine = pieces, street = pieces }.

local PI = math.pi

local function make(fine)
local parts = {}
local function rb(size, round) return mesh.rounded_box(size, round, { segs = fine and 2 or 1 }) end
local function cyl(r, h) return mesh.cylinder(r, h, fine and 24 or 10) end

local function add(out, mat, m) out[#out + 1] = { mat = mat, mesh = m } end
local function append(out, more) for _, p in ipairs(more) do out[#out + 1] = p end end
-- every mesh of a list through fn
local function each(list, fn)
  local out = {}
  for i, p in ipairs(list) do out[i] = { mat = p.mat, mesh = fn(p.mesh), panel = p.panel } end
  return out
end
parts.each, parts.append = each, append
function parts.moved(list, at) return each(list, function(m) return mesh.translate(m, at) end) end
function parts.mirrored(list) return each(list, function(m) return mesh.mirror(m, { 1, 0, 0 }) end) end

-- A WHEEL: tyre, alloy, brake disc; its axle on x, its outer face toward +x.
--   r, width     the tyre's outer radius and its width
--   o.spokes     how many pairs (5), o.rim the rim's share of the radius (0.68)
-- In the street grade the tread's grooves are rings; in the fine one it is cut into blocks, and there are bolts, a valve.
-- Built round +y and turned at the end. A profile of { r, y } runs bottom to top up its outside.
function parts.wheel(r, width, o)
  o = o or {}
  local segs = fine and 64 or 24
  local hw = width * 0.5
  local rb = r * (o.rim or 0.68)            -- where the tyre's bead sits on the rim
  local out = {}
  local tall = r - rb
  -- the tyre: up the inner sidewall, across the tread, down the outer one. The sidewall bulges past the tread's edge,
  -- and a rib stands round the rim to guard it.
  local gd = 0.008                           -- the grooves' depth
  local top = fine and r - gd or r           -- (cut into blocks: the blocks stand on the carcass)
  local side = { { rb - 0.004, 0.80 }, { rb + 0.010, 0.92 }, { rb + 0.018, 0.93 }, { rb + 0.024, 0.90 },
                 { rb + tall * 0.42, 0.99 }, { rb + tall * 0.70, 0.97 }, { r - 0.016, 0.88 }, { top - 0.003, 0.79 } }
  if not fine then side = { side[1], side[4], side[5], side[7], side[8] } end
  local prof = {}
  for _, p in ipairs(side) do prof[#prof + 1] = { p[1], -p[2] * hw } end
  if not fine then
    local g = 0.055                          -- half a groove, as a share of the half width
    for _, at in ipairs({ -0.30, 0.30 }) do
      prof[#prof + 1] = { r, (at - g) * hw }
      prof[#prof + 1] = { r - gd, (at - g * 0.6) * hw }
      prof[#prof + 1] = { r - gd, (at + g * 0.6) * hw }
      prof[#prof + 1] = { r, (at + g) * hw }
    end
  end
  for i = #side, 1, -1 do prof[#prof + 1] = { side[i][1], side[i][2] * hw } end
  add(out, "tyre", mesh.revolve(prof, { segs = segs, crease = 38 }))
  if fine then
    -- THE TREAD: five rows of blocks round the carcass, each row a step on from the last, their edges slanted
    local n = 52
    local pitch = 2 * PI / n
    local rows = { { -0.66, 0.24, 0.5, 0.004 }, { -0.33, 0.27, 0.0, 0.012 }, { 0.0, 0.25, 0.5, 0.0 },
                   { 0.33, 0.27, 0.0, -0.012 }, { 0.66, 0.24, 0.5, -0.004 } }
    local blocks = {}
    for _, row in ipairs(rows) do
      local block = mesh.box({ row[2] * hw * 1.0, gd + 0.002, r * pitch * 0.80 })
      block = mesh.move_by(block, function(_, p)   -- slanted, and each block's top a little narrower than its foot
        local k = p[2] > 0 and 0.94 or 1.0
        return { p[1] * k, p[2], p[3] * k + p[1] / (row[2] * hw) * row[4] * 2 }
      end)
      for i = 0, n - 1 do
        local m = mesh.translate(block, { row[1] * hw, r - (gd + 0.002) * 0.5, 0 })
        blocks[#blocks + 1] = mesh.rotate_x(m, (i + row[3]) * pitch)
      end
    end
    -- (these are laid round the x axle already: turned back so the turn at the end is everyone's)
    add(out, "tyre", mesh.rotate_z(mesh.merge(blocks), PI * 0.5))
  end
  -- the rim: its polished lip, then the barrel running in behind the spokes
  local lip = rb + 0.002
  add(out, "rim", mesh.revolve({ { rb - 0.004, 0.74 * hw }, { lip + 0.004, 0.80 * hw }, { lip, 0.90 * hw }, { rb - 0.010, 0.90 * hw },
                                 { rb - 0.018, 0.80 * hw }, { rb - 0.026, 0.62 * hw } }, { segs = segs, crease = 50, }))
  -- (the barrel faces the axle: its profile runs top to bottom)
  add(out, "rim_dark", mesh.revolve({ { rb - 0.022, 0.74 * hw }, { rb - 0.030, 0.30 * hw }, { rb - 0.030, -0.80 * hw } },
                                    { segs = segs, crease = 40 }))
  -- the disc and its hat
  local rd = rb * 0.74
  add(out, "disc", mesh.revolve({ { rd, -0.22 * hw }, { rd * 0.5, -0.22 * hw }, { rd * 0.5, -0.02 * hw }, { 0, -0.02 * hw } },
                                { segs = segs, crease = 30 }) )
  add(out, "disc", mesh.revolve({ { rd, -0.40 * hw }, { rd, -0.22 * hw } }, { segs = segs, crease = 30 }))
  -- THE SPOKES: pairs splayed from the hub to the rim, dished in toward the hub
  local pairsN = o.spokes or 5
  local r0, r1 = 0.030, rb - 0.016
  local thick = 0.024
  local bev = fine and 0.005 or 0.0
  local spread = 0.40 * (2 * PI / pairsN) * 0.5
  local function spoke(a)                    -- its middle line leaves the hub along `a` / 3 and meets the rim at `a`
    local function rim(rad, ang) return { rad * math.cos(ang), rad * math.sin(ang) } end
    local h0, h1 = 0.018, 0.0105             -- half widths at the hub and the rim
    local p0, p1 = rim(r0, a * 0.2), rim(r1, a)
    local dx, dy = p1[1] - p0[1], p1[2] - p0[2]
    local l = math.sqrt(dx * dx + dy * dy)
    local nx, ny = -dy / l, dx / l
    return { { p0[1] + nx * h0, p0[2] + ny * h0 }, { p1[1] + nx * h1, p1[2] + ny * h1 },
             { p1[1] - nx * h1, p1[2] - ny * h1 }, { p0[1] - nx * h0, p0[2] - ny * h0 } }
  end
  local dish = 0.10 * width
  local y1 = 0.70 * hw - thick               -- the spokes' back at the rim
  local one = {}
  for _, s in ipairs({ -1, 1 }) do
    one[#one + 1] = mesh.extrude(spoke(s * spread), thick, bev > 0 and { bevel = bev, bevel_segs = 1 } or nil)
  end
  local pair = mesh.move_by(mesh.merge(one), function(_, p)
    local rad = math.sqrt(p[1] * p[1] + p[3] * p[3]) / r1
    return { p[1], p[2] + y1 - dish * math.max(0, 1 - rad) ^ 1.5, p[3] }
  end)
  add(out, "rim", mesh.array(pair, pairsN, { rotate_y = 2 * PI / pairsN }))
  -- the hub, its bolts, the centre cap
  local hy = y1 - dish * 0.72
  add(out, "rim", mesh.revolve({ { 0.064, hy - 0.02 }, { 0.064, hy + thick * 0.55 }, { 0.056, hy + thick * 0.9 }, { 0, hy + thick * 0.9 } },
                               { segs = fine and 32 or 16, crease = 35 }))
  add(out, "gloss", mesh.revolve({ { 0.029, hy + thick * 0.8 }, { 0.029, hy + thick * 1.15 }, { 0.024, hy + thick * 1.4 }, { 0, hy + thick * 1.5 } },
                                 { segs = fine and 24 or 12, crease = 35 }))
  if fine then
    local nut = mesh.translate(cyl(0.0085, 0.016), { 0.044, hy + thick * 0.95, 0 })
    add(out, "chrome", mesh.array(nut, 5, { rotate_y = 2 * PI / 5 }))
    add(out, "tyre", mesh.translate(cyl(0.004, 0.030), { rb - 0.030, 0.70 * hw, 0.02 }))
  end
  return each(out, function(m) return mesh.rotate_z(m, -PI * 0.5) end)   -- +y (outward) onto +x
end

-- THE FAR WHEEL: the same outline with nothing cut in it, for the mid-range car (its rim one dished plate)
function parts.plain_wheel(r, width)
  local hw, rb = width * 0.5, r * 0.68
  local out = {}
  add(out, "tyre", mesh.revolve({ { rb, -hw * 0.9 }, { r * 0.93, -hw * 0.95 }, { r, -hw * 0.72 }, { r, hw * 0.72 }, { r * 0.93, hw * 0.95 },
                                  { rb, hw * 0.9 } }, { segs = 16, crease = 30 }))
  add(out, "rim", mesh.revolve({ { rb, hw * 0.78 }, { rb * 0.86, hw * 0.55 }, { rb * 0.25, hw * 0.45 }, { 0, hw * 0.5 } },
                               { segs = 16, crease = 30 }))
  return each(out, function(m) return mesh.rotate_z(m, -PI * 0.5) end)
end

-- A FRONT SEAT, its hip point at the origin: a cushion between two bolsters, a back leaning `lean` degrees with its own
-- bolsters, a head restraint on two posts, a dark base on rails
function parts.seat(w, lean)
  local out = {}
  local bw = 0.075                                -- a bolster's width
  add(out, "seat", mesh.translate(rb({ w - bw * 1.5, 0.12, 0.50 }, 0.040), { 0, -0.055, 0.08 }))
  for _, sx in ipairs({ 1, -1 }) do
    add(out, "seat", mesh.translate(mesh.rotate_z(rb({ bw, 0.15, 0.48 }, 0.034), sx * 0.20), { sx * (w - bw) * 0.5, -0.035, 0.08 }))
  end
  local back = {}
  add(back, "seat", mesh.translate(rb({ w - bw * 1.5, 0.60, 0.10 }, 0.040), { 0, 0.30, 0 }))
  for _, sx in ipairs({ 1, -1 }) do
    add(back, "seat", mesh.translate(mesh.rotate_y(rb({ bw, 0.50, 0.14 }, 0.034), sx * 0.25), { sx * (w - bw) * 0.5, 0.26, 0.018 }))
  end
  -- the stitched panel down the middle, standing 6 mm proud
  add(back, "seat_insert", mesh.translate(rb({ w * 0.46, 0.44, 0.02 }, 0.009), { 0, 0.29, 0.047 }))
  add(back, "seat", mesh.translate(rb({ w * 0.50, 0.17, 0.085 }, 0.036), { 0, 0.70, 0.015 }))
  for _, sx in ipairs(fine and { 1, -1 } or {}) do
    add(back, "metal_in", mesh.translate(cyl(0.006, 0.10), { sx * 0.06, 0.61, 0 }))
  end
  append(out, each(back, function(m) return mesh.translate(mesh.rotate_x(m, -math.rad(lean)), { 0, 0, -0.18 }) end))
  if fine then add(out, "seat_insert", mesh.translate(rb({ w * 0.46, 0.02, 0.38 }, 0.009), { 0, 0.001, 0.10 })) end
  add(out, "carpet", mesh.translate(mesh.box({ w * 0.72, 0.10, 0.40 }), { 0, -0.16, 0.06 }))
  return out
end

-- THE BACK BENCH, its middle hip point at the origin: one cushion, a back in three, three head restraints
function parts.bench(w, lean)
  local out = {}
  add(out, "seat", mesh.translate(rb({ w, 0.13, 0.48 }, 0.040), { 0, -0.055, 0.06 }))
  local back = {}
  for i, share in ipairs({ 0.36, 0.24, 0.36 }) do
    local x = (i - 2) * w * 0.315
    add(back, "seat", mesh.translate(rb({ w * share, 0.56, 0.11 }, 0.040), { x, 0.27, 0 }))
    if fine then add(back, "seat_insert", mesh.translate(rb({ w * share * 0.6, 0.40, 0.02 }, 0.009), { x, 0.27, 0.052 })) end
    add(back, "seat", mesh.translate(rb({ i == 2 and 0.18 or 0.24, 0.12, 0.075 }, 0.030), { x, 0.60, 0.0 }))
  end
  append(out, each(back, function(m) return mesh.translate(mesh.rotate_x(m, -math.rad(lean)), { 0, 0, -0.18 }) end))
  return out
end

-- THE STEERING WHEEL, centred at the origin, its face toward -z (the driver) before it is leaned by whoever places it:
-- a padded rim, three spokes, the airbag pad, two stalks and the column behind
function parts.steering()
  local out = {}
  local R = 0.183
  add(out, "steer", mesh.sweep(mesh.profile.circle(0.0145, fine and 8 or 5), mesh.path.circle({ 0, 0, 0 }, R, { 0, 0, 1 }, fine and 28 or 16)))
  add(out, "steer", mesh.translate(rb({ 0.15, 0.11, 0.045 }, 0.020), { 0, -0.005, 0.012 }))
  for _, s in ipairs({ { 1, 0.02 }, { -1, 0.02 } }) do
    add(out, "metal_in", mesh.translate(rb({ 0.115, 0.030, 0.016 }, 0.006), { s[1] * 0.120, s[2], 0.012 }))
  end
  add(out, "metal_in", mesh.translate(rb({ 0.034, 0.115, 0.016 }, 0.006), { 0, -0.115, 0.012 }))
  if not fine then return out end
  add(out, "metal_in", mesh.translate(mesh.rotate_x(cyl(0.014, 0.006), PI * 0.5), { 0, 0.0, -0.012 }))
  for _, sx in ipairs({ 1, -1 }) do
    add(out, "dash", mesh.translate(mesh.rotate_z(rb({ 0.13, 0.014, 0.018 }, 0.006), sx * 0.12), { sx * 0.10, 0.015, 0.060 }))
  end
  add(out, "dash", mesh.translate(rb({ 0.095, 0.095, 0.26 }, 0.030), { 0, -0.01, 0.16 }))
  return out
end

-- THE DASHBOARD: `w` wide, its top edge at y = 0, its rear face (toward the seats) at z = 0, `deep` forward to the
-- windscreen's foot; the driver at x = dx. A pad over a lower face, a strip of metal between them, vents, a hood over
-- lit dials, a screen in the middle and the glovebox's line.
function parts.dash(w, deep, dx)
  local out = {}
  add(out, "dash", mesh.translate(rb({ w, 0.085, deep }, 0.032), { 0, -0.042, deep * 0.5 }))
  add(out, "dash_low", mesh.translate(mesh.rotate_x(rb({ w - 0.02, 0.21, 0.12 }, 0.030), 0.16), { 0, -0.185, 0.088 }))
  add(out, "metal_in", mesh.translate(rb({ w - 0.05, 0.014, 0.012 }, 0.004), { 0, -0.095, 0.004 }))
  -- vents: a dark mouth with three blades in a bright surround
  local function vent(x, vw)
    add(out, "metal_in", mesh.translate(rb({ vw, 0.052, 0.012 }, 0.005), { x, -0.050, -0.001 }))
    add(out, "screen", mesh.translate(mesh.box({ vw - 0.012, 0.040, 0.012 }), { x, -0.050, -0.003 }))
    for i = -1, fine and 1 or -2 do add(out, "dash", mesh.translate(mesh.box({ vw - 0.012, 0.0035, 0.012 }), { x, -0.050 + i * 0.012, -0.005 })) end
  end
  vent(w * 0.5 - 0.13, 0.14); vent(-w * 0.5 + 0.13, 0.14); vent(0.085, 0.13); vent(-0.085, 0.13)
  -- the dials under their hood, before the driver
  add(out, "dash", mesh.translate(rb({ 0.36, 0.030, 0.17 }, 0.013), { dx, 0.082, 0.075 }))
  for _, sx in ipairs({ 1, -1 }) do add(out, "dash", mesh.translate(rb({ 0.026, 0.10, 0.16 }, 0.012), { dx + sx * 0.170, 0.036, 0.080 })) end
  add(out, "screen", mesh.translate(mesh.rotate_x(mesh.box({ 0.32, 0.085, 0.010 }), 0.20), { dx, 0.030, 0.085 }))
  for _, sx in ipairs({ 1, -1 }) do
    local face = mesh.rotate_x(cyl(0.036, 0.004), -PI * 0.5 + 0.20)
    add(out, "dial", mesh.translate(face, { dx + sx * 0.085, 0.032, 0.078 }))
    add(out, "needle", mesh.translate(mesh.rotate_x(mesh.rotate_z(mesh.box({ 0.003, 0.030, 0.003 }), sx * 0.9), 0.20), { dx + sx * 0.085, 0.040, 0.0745 }))
  end
  -- the middle screen, standing on the pad
  add(out, "gloss_in", mesh.translate(mesh.rotate_x(rb({ 0.27, 0.165, 0.016 }, 0.006), 0.14), { 0, 0.075, 0.035 }))
  add(out, "map", mesh.translate(mesh.rotate_x(mesh.box({ 0.245, 0.140, 0.003 }), 0.14), { 0, 0.074, 0.0255 }))
  if not fine then return out end
  -- the heater's knobs, the glovebox before the passenger
  for i = -1, 1 do
    add(out, "metal_in", mesh.translate(mesh.rotate_x(cyl(0.017, 0.022), PI * 0.5), { i * 0.062, -0.150, 0.012 }))
  end
  add(out, "dash", mesh.translate(mesh.rotate_x(rb({ 0.38, 0.125, 0.012 }, 0.005), 0.16), { -dx, -0.190, 0.022 }))
  return out
end

-- THE CONSOLE between the front seats: `len` long from its front end at z = 0 back to -len, its top at y = 0; a tray,
-- two cups, the gear lever in its gaiter, the handbrake, an armrest at the back
function parts.console(len, h)
  local out = {}
  add(out, "dash_low", mesh.translate(rb({ 0.20, h, len }, 0.030), { 0, -h * 0.5, -len * 0.5 }))
  if fine then add(out, "gloss_in", mesh.translate(rb({ 0.135, 0.008, len * 0.50 }, 0.003), { 0, 0.002, -len * 0.30 })) end
  add(out, "dash", mesh.translate(mesh.taper(cyl(0.042, 0.055), 0.45, 0.055), { 0, 0.028, -len * 0.20 }))
  add(out, "metal_in", mesh.translate(cyl(0.006, 0.09), { 0, 0.085, -len * 0.20 }))
  add(out, "steer", mesh.translate(rb({ 0.042, 0.052, 0.042 }, 0.018), { 0, 0.140, -len * 0.20 }))
  for _, sx in ipairs(fine and { 1, -1 } or {}) do   -- the cups
    add(out, "metal_in", mesh.translate(cyl(0.037, 0.006), { 0, 0.006, -len * 0.42 - (sx + 1) * 0.045 }))
    add(out, "screen", mesh.translate(cyl(0.032, 0.007), { 0, 0.0065, -len * 0.42 - (sx + 1) * 0.045 }))
  end
  add(out, "seat", mesh.translate(rb({ 0.175, 0.065, len * 0.32 }, 0.026), { 0, 0.035, -len * 0.83 }))
  return out
end

-- A DOOR's inside, on the driver's left (+x; mirror for the other): its middle at the origin, `len` along z. The card,
-- an armrest with its pull, the handle, a speaker, a pocket.
function parts.door_card(len)
  local out = {}
  add(out, "dash_low", mesh.translate(rb({ 0.075, 0.060, len * 0.62 }, 0.024), { -0.035, 0.0, -0.02 }))
  add(out, "seat", mesh.translate(rb({ 0.028, 0.150, len * 0.70 }, 0.012), { -0.008, 0.095, 0 }))
  add(out, "metal_in", mesh.translate(rb({ 0.014, 0.024, 0.11 }, 0.005), { -0.026, 0.115, len * 0.24 }))
  if not fine then return out end
  add(out, "screen", mesh.translate(mesh.rotate_z(cyl(0.070, 0.012), PI * 0.5), { -0.006, -0.20, len * 0.26 }))
  add(out, "dash_low", mesh.translate(rb({ 0.055, 0.11, len * 0.48 }, 0.018), { -0.020, -0.24, -len * 0.10 }))
  return out
end

-- A WING MIRROR on the driver's left (+x; mirror for the other), its foot on the door at the origin: a stalk, a painted
-- shell with a dark lower half, its glass facing back, a repeater along its edge. `coarse`: the shell and glass alone
function parts.wing_mirror(coarse)
  local out = {}
  local function shape(m)                 -- fuller at the door, drawn in and swept back at the tip
    return mesh.move_by(m, function(_, p)
      local t = (p[1] + 0.105) / 0.21
      return { p[1], p[2] * (1.0 - 0.22 * t), p[3] * (1.0 - 0.15 * t) - 0.035 * t * t }
    end)
  end
  local c = { 0.165, 0.055, -0.015 }
  add(out, "body", mesh.translate(shape(coarse and mesh.box({ 0.21, 0.130, 0.105 }) or rb({ 0.21, 0.130, 0.105 }, 0.044)), c))
  add(out, "mirror", mesh.translate(shape(coarse and mesh.box({ 0.168, 0.098, 0.010 }) or rb({ 0.168, 0.098, 0.010 }, 0.004)), { c[1], c[2], c[3] - 0.055 }))
  if not coarse then
    add(out, "gloss", mesh.translate(shape(rb({ 0.200, 0.050, 0.098 }, 0.022)), { c[1], c[2] - 0.048, c[3] }))
    add(out, "gloss", mesh.translate(rb({ 0.110, 0.030, 0.050 }, 0.013), { 0.040, 0.008, -0.005 }))
    add(out, "lamp_amber", mesh.translate(shape(rb({ 0.120, 0.010, 0.012 }, 0.004)), { c[1] + 0.02, c[2] - 0.020, c[3] + 0.052 }))
  end
  return out
end

-- WHAT STANDS UNDER THE HOOD, its floor's middle at the origin, in a bay `w` wide between the arches and `len` long, `h`
-- under the hood: the engine under its cover, a battery, the filter box and its trunking, two bottles, the radiator
function parts.engine(w, len, h)
  local out = {}
  add(out, "gasket", mesh.translate(mesh.box({ w, 0.02, len }), { 0, 0, 0 }))
  add(out, "trim", mesh.translate(rb({ w * 0.62, h * 0.70, len * 0.46 }, 0.030), { 0.02, h * 0.37, -len * 0.10 }))
  add(out, "gloss", mesh.translate(rb({ w * 0.50, 0.05, len * 0.38 }, 0.020), { 0.02, h * 0.74, -len * 0.10 }))
  for i = -2, 2 do add(out, "trim", mesh.translate(rb({ 0.012, 0.014, len * 0.32 }, 0.004), { 0.02 + i * w * 0.085, h * 0.74 + 0.028, -len * 0.10 })) end
  add(out, "chrome", mesh.translate(cyl(0.030, 0.022), { w * 0.18, h * 0.74 + 0.034, len * 0.03 }))
  add(out, "trim", mesh.translate(rb({ 0.22, h * 0.62, 0.17 }, 0.010), { -w * 0.5 + 0.10, h * 0.40, -len * 0.5 + 0.16 }))   -- the battery
  for _, x in ipairs({ -0.07, 0.07 }) do add(out, "chrome", mesh.translate(cyl(0.010, 0.022), { -w * 0.5 + 0.10 + x, h * 0.72, -len * 0.5 + 0.16 })) end
  add(out, "trim", mesh.translate(rb({ 0.24, h * 0.60, 0.24 }, 0.030), { w * 0.5 - 0.11, h * 0.38, len * 0.10 }))         -- the filter
  add(out, "gasket", mesh.translate(mesh.rotate_z(cyl(0.036, 0.20), PI * 0.5), { w * 0.5 - 0.30, h * 0.60, len * 0.12 }))
  add(out, "reverse", mesh.translate(rb({ 0.13, h * 0.52, 0.12 }, 0.025), { w * 0.5 - 0.06, h * 0.36, -len * 0.5 + 0.14 }))  -- the bottles
  add(out, "cap", mesh.translate(cyl(0.026, 0.024), { w * 0.5 - 0.06, h * 0.64, -len * 0.5 + 0.14 }))
  add(out, "rim_dark", mesh.translate(mesh.box({ w * 0.86, h * 0.72, 0.045 }), { 0, h * 0.38, len * 0.5 - 0.09 }))            -- the radiator
  add(out, "trim", mesh.translate(rb({ w * 0.90, 0.035, 0.11 }, 0.012), { 0, h * 0.78, len * 0.5 - 0.09 }))
  return out
end

-- A DOOR HANDLE on the driver's left (+x), its middle on the skin at the origin: the bar standing off on two feet
function parts.door_handle()
  local out = {}
  add(out, "body", mesh.translate(rb({ 0.016, 0.026, 0.185 }, 0.007), { 0.026, 0, 0 }))
  for _, z in ipairs({ -0.072, 0.072 }) do add(out, "body", mesh.translate(rb({ 0.028, 0.022, 0.030 }, 0.006), { 0.012, 0, z })) end
  if fine then add(out, "chrome", mesh.translate(rb({ 0.004, 0.007, 0.150 }, 0.0015), { 0.0345, 0, 0 })) end
  return out
end

return parts
end

return { fine = make(true), street = make(false) }
