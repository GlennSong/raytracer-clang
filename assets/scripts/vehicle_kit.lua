-- vehicle_kit.lua -- fleet v2 bodies built on the poly.* kit (ADR-0139).
--
-- A car body is ONE LOFT of cross-sections from tail to nose. Every section has the same ten-corner
-- outline -- bottom, rocker bulge, shoulder, glass base and roof edge, on each side -- rounded by
-- per-corner fillets, so sections correspond point for point and the loft is a clean quad cage. What
-- makes a sedan a sedan (or a hatch, an SUV, a pickup cab) is the PROFILE CURVES along the car: the hood
-- and deck line, the beltline, the windshield and backlight, roof width, plan-view taper, and the arches
-- over the axles. Then the kit does what a modeller would: glass assigned and pushed in behind a trim
-- reveal, lamps and grille set into the nose and tail, creases where the eye expects an edge, and
-- Catmull-Clark subdivision (level 1 for traffic, 2 for the hero car).
--
-- Axes: x right, y up, z forward (+z is the nose). The body's y = 0 is the GROUND; the city's recipes
-- shift to the body-centre origin at the end.

-- the pieces a car is fitted out with (wheels, seats, dash, mirrors), in two grades: FIT.fine the driven car's, FIT.street
local FIT = require "vehicle_parts"
local kit = {}

-- THE FINISHES (ADR-0762): what each material the kit names IS -- its colour, its roughness, whether it is metal, and
-- whether it belongs to the cabin (drawn matte, apart from the shell). The one table: the fleet, the drivable cars, the
-- gallery and the rig lab all paint from it. `body` is the car's own paint and has no row; a `lens` is lit by its role.
kit.FINISH = {
  glass     = { color = { 0.16, 0.20, 0.24 }, rough = 0.06 },
  trim      = { color = { 0.04, 0.04, 0.045 }, rough = 0.70 },
  gasket    = { color = { 0.025, 0.025, 0.028 }, rough = 0.80 },
  gloss     = { color = { 0.012, 0.012, 0.014 }, rough = 0.12 },    -- black glass and piano-black plastic
  grille    = { color = { 0.022, 0.022, 0.024 }, rough = 0.45 },
  chrome    = { color = { 0.72, 0.73, 0.75 }, rough = 0.14, metal = true },
  mirror    = { color = { 0.80, 0.82, 0.84 }, rough = 0.05, metal = true },
  lamp      = { color = { 0.95, 0.95, 0.90 } }, lamp_red = { color = { 0.75, 0.06, 0.05 } },
  lamp_amber = { color = { 0.85, 0.42, 0.05 } }, lamp_marker = { color = { 0.85, 0.42, 0.05 } },
  reverse   = { color = { 0.82, 0.82, 0.82 }, rough = 0.15 },       -- a clear lens no lamp state lights
  reflector = { color = { 0.45, 0.03, 0.03 }, rough = 0.20 },
  plate     = { color = { 0.86, 0.86, 0.84 }, rough = 0.40 }, plate_rear = { color = { 0.85, 0.66, 0.08 }, rough = 0.40 },
  cap       = { color = { 0.05, 0.20, 0.55 }, rough = 0.40 },       -- (a washer bottle's)
  -- the wheels
  tyre      = { color = { 0.035, 0.035, 0.037 }, rough = 0.92 },
  tread     = { color = { 0.040, 0.040, 0.042 }, rough = 0.92, tread = true },   -- (its uv is its pattern's)
  rim       = { color = { 0.40, 0.41, 0.43 }, rough = 0.26 },       -- (an alloy is silver paint under lacquer)
  rim_dark  = { color = { 0.10, 0.10, 0.105 }, rough = 0.45, metal = true },
  disc      = { color = { 0.30, 0.29, 0.28 }, rough = 0.42 },
  -- bodies of work
  bed       = { color = { 0.08, 0.08, 0.09 }, rough = 0.80 }, box = { color = { 0.90, 0.90, 0.88 }, rough = 0.55 },
  chassis   = { color = { 0.07, 0.07, 0.08 }, rough = 0.70 }, door = { color = { 0.80, 0.81, 0.82 }, rough = 0.50 },
  tank      = { color = { 0.78, 0.79, 0.80 }, rough = 0.25, metal = true }, trailer = { color = { 0.86, 0.87, 0.88 }, rough = 0.45 },
  sign      = { color = { 1.0, 0.85, 0.2 }, rough = 0.30 }, beacon = { color = { 0.80, 0.06, 0.05 }, rough = 0.20 },
  -- the cabin
  interior  = { color = { 0.35, 0.26, 0.18 }, inside = true }, liner = { color = { 0.45, 0.43, 0.40 }, inside = true },
  carpet    = { color = { 0.10, 0.10, 0.11 }, inside = true }, seat = { color = { 0.18, 0.17, 0.16 }, inside = true },
  seat_insert = { color = { 0.23, 0.22, 0.21 }, inside = true },
  dash      = { color = { 0.055, 0.055, 0.06 }, inside = true }, dash_low = { color = { 0.10, 0.10, 0.105 }, inside = true },
  steer     = { color = { 0.05, 0.05, 0.05 }, inside = true }, metal_in = { color = { 0.52, 0.53, 0.55 }, inside = true },
  gloss_in  = { color = { 0.02, 0.02, 0.022 }, inside = true }, screen = { color = { 0.015, 0.016, 0.02 }, inside = true },
  dial      = { color = { 0.60, 0.62, 0.64 }, inside = true }, needle = { color = { 0.80, 0.10, 0.06 }, inside = true },
  map       = { color = { 0.10, 0.22, 0.30 }, inside = true },
}
-- a material's row; a car's own colours for its cabin (P.cabin = { seat = {r, g, b} }) come first
function kit.finish(mat) return kit.FINISH[mat] or kit.FINISH.trim end
function kit.tint(P, mat)
  if mat == "body" then return P and P.color or { 0.5, 0.5, 0.5 } end
  return P and P.cabin and P.cabin[mat] or kit.finish(mat).color
end

local function lerp(a, b, t) return a + (b - a) * t end
local function clamp01(t) return math.max(0, math.min(1, t)) end
local function smooth(t) t = clamp01(t); return t * t * (3 - 2 * t) end
-- piecewise-smooth curve through keys { {z, v}, ... } (ascending z)
local function curve(keys, z)
  if z <= keys[1][1] then return keys[1][2] end
  for i = 1, #keys - 1 do
    local a, b = keys[i], keys[i + 1]
    if z <= b[1] then return lerp(a[2], b[2], smooth((z - a[1]) / (b[1] - a[1]))) end
  end
  return keys[#keys][2]
end

-- The corner layout of every section (CCW seen from +z, i.e. from the nose looking back... x right, y up):
--   1 bottom-left   2 bottom-right   3 side-right (widest)   4 shoulder-right   5 glass-base-right
--   6 roof-right    7 roof-left      8 glass-base-left       9 shoulder-left    10 side-left
local CORNERS = 10
-- which corner-to-corner run a face belongs to
local RUN = { bottom = { 1, 2 }, side_r = { 2, 4 }, glass_r = { 5, 6 }, roof = { 6, 7 }, glass_l = { 7, 8 }, side_l = { 9, 1 } }
-- (side_l is side_r's mirror: corners 4, 3, 2 mirror to 9, 10, 1, so it runs past the section's last point and back
-- to its first. It was { 8, 10 } once: the ledge and the upper flank, with no sill, and the two flanks' creases
-- differed, so a subdivided body came out different from left to right.)
-- FILLET STEPS BY RADIUS: a sharp corner is one point, a small radius two, a big one four. A tiny radius
-- stepped four times left millimetre strips down the whole body (the fleet test's slivers). The radii are
-- the same at every station, so every section still has the same count.
local function segsFor(r) if r <= 0.025 then return 0 elseif r <= 0.07 then return 1 else return 3 end end

-- One section at station z, from the profile `P` (all heights from the ground, metres).
local function section(P, z)
  local hw = P.half_width(z)                    -- body half-width here (plan view)
  local y0 = P.bottom(z)                        -- underside (lifted over the arches)
  local ys = lerp(y0, P.belt(z), 0.45)          -- widest point of the flank
  local belt = P.belt(z)                        -- the shoulder / window sill
  local roof = math.max(P.roof(z), belt + 0.012)
  local inCabin = (roof - belt) > 0.05
  local glassBase = inCabin and (belt + 0.02) or (belt + 0.004)
  local rw = inCabin and hw * P.roof_width(z) or hw * 0.86   -- roof edge (or the hood's crown edge)
  local gw = inCabin and hw * P.glass_width or hw * 0.90     -- glass base (tumblehome above it)
  local sill = P.sill and P.sill(z) or 0.90             -- how far out the underside's edge stands
  local side = hw + (P.flare and P.flare(z) or 0)       -- the flank's widest, swelling over the wheels
  local corners = {
    { -hw * sill, y0 }, { hw * sill, y0 },
    { side, ys }, { hw * 0.975, belt },
    { gw, glassBase }, { rw, roof },
    { -rw, roof }, { -gw, glassBase },
    { -hw * 0.975, belt }, { -side, ys },
  }
  local r = P.radii
  local radii = { r.bottom, r.bottom, r.side, r.shoulder, r.glass, r.roof, r.roof, r.glass, r.shoulder, r.side }
  local segs = {}
  for i, rr in ipairs(radii) do segs[i] = segsFor(rr) end
  return poly.section(corners, radii, segs), inCabin
end

-- Build a body from profile `P`. Returns the (unsubdivided) poly and a few facts the recipe needs.
function kit.body(P)
  local stations = {}
  local zs = P.stations
  for i = 1, #zs do stations[i] = zs[i] end
  local sections, cabin = {}, {}
  for i, z in ipairs(stations) do sections[i], cabin[i] = section(P, z) end
  local n = #sections[1]
  for i = 2, #sections do
    assert(#sections[i] == n, "section " .. i .. " has " .. #sections[i] .. " points, not " .. n)
  end
  local B = poly.loft{ sections = sections, stations = stations, cap_start = true, cap_end = true,
                       cap_crease = P.cap_crease or 1.4 }

  local wraps = B:face_count() >= (#stations - 1) * n   -- the section's last quad (point n back to 1) is a face
  -- face index of the quad from ring k (1-based) point i (1-based): (k-1)*n + (i-1), 0-based
  local function face(k, i) return (k - 1) * n + (i - 1) end
  -- the quads of a run between two corners: quad i joins section points i and i+1 (1-based). `straight`
  -- takes only the flat stretch between the two corners' fillets (the glass, not the pillar edges);
  -- otherwise the fillets are included
  -- where each corner's points start (1-based), from the per-corner fillet counts
  local rr = P.radii
  local radiiList = { rr.bottom, rr.bottom, rr.side, rr.shoulder, rr.glass, rr.roof, rr.roof, rr.glass, rr.shoulder, rr.side }
  local first, last = {}, {}
  local at = 1
  for c = 1, CORNERS do
    first[c] = at
    at = at + segsFor(radiiList[c]) + 1
    last[c] = at - 1
  end
  local function run(name, straight)
    local a, b = RUN[name][1], RUN[name][2]
    local out = {}
    local i0, i1 = straight and last[a] or first[a], straight and first[b] - 1 or last[b] - 1
    if b < a then i1 = i1 + n end                       -- a run that passes the section's last point
    for i = i0, i1 do out[#out + 1] = (i - 1) % n + 1 end
    return out
  end
  -- `pred(zm, k, z0, z1)`: zm the row's middle, z0/z1 its two stations
  local function faces(runName, pred, straight)
    local sel = {}
    for k = 1, #stations - 1 do
      local zm = 0.5 * (stations[k] + stations[k + 1])
      if pred(zm, k, stations[k], stations[k + 1]) then
        for _, i in ipairs(run(runName, straight)) do
          if i < n or wraps then sel[#sel + 1] = face(k, i) end
        end
      end
    end
    return sel
  end

  local G = P.glass
  -- WINDSHIELD and BACKLIGHT: the roof run between the cowl and the A-pillar top, and between the
  -- C-pillar top and the deck
  -- a glass row counts only when BOTH its stations lie inside the window's span: a row straddling the
  -- cowl has one end where the greenhouse has collapsed to nothing, and insetting it folds it over
  local function inside(z0, z1, lo, hi) return z0 >= lo - 1e-6 and z1 <= hi + 1e-6 end
  local windshield = faces("roof", function(_, _, z0, z1) return inside(z0, z1, G.a_top, G.cowl) end, true)
  local backlight = faces("roof", function(_, _, z0, z1) return inside(z0, z1, G.deck, G.c_top) end, true)
  -- SIDE GLASS: the glass runs between the A and C pillars, less the B-pillar band
  local function sideOK(z, _, z0, z1)
    if not inside(z0, z1, G.c_side, G.a_side) then return false end
    for _, pz in ipairs(G.pillars or {}) do if math.abs(z - pz) < (G.pillar_half or 0.09) then return false end end
    return true
  end
  local sideR = faces("glass_r", sideOK, true)
  local sideL = faces("glass_l", sideOK, true)
  -- each window its own group (so it can be found again after subdivision) and the glass material; its
  -- SHAPE is set here on the cage -- the outline creased and its corners as square as the spec asks --
  -- and its DETAIL (gasket, reveal) after subdivision, in kit.detail. The WINDOW SHAPE CONTROL is per
  -- window type (P.windows.windshield / side / back = { edge =, corner =, gasket =, depth = }):
  --   edge    crease of the window outline (1 soft .. 3 crisp)
  --   corner  vertex sharpness where the outline turns (0 round, 1 slightly eased, 3+ square)
  local W = P.windows or {}
  local function window(sel, group, spec)
    if #sel == 0 then return end
    spec = spec or {}
    B:assign(sel, { mat = "glass", group = group })
    B:crease_border(sel, spec.edge or 2.0)
    if (spec.corner or 0) > 0 then B:crease_corners(sel, 35, spec.corner) end
  end
  if not P.open_top then   -- an open car's windshield is a separate frame; it has no roof glass
    window(windshield, "win_front", W.windshield)
    window(backlight, "win_back", W.back)
  end
  window(sideR, "win_side_r", W.side)
  window(sideL, "win_side_l", W.side)

  -- A REAR WINDOW in the tail (a boxy vehicle's back glass is on its vertical tail, not the roof run):
  -- the tail cap's ladder rungs within P.rear_window = { y0, y1 }
  -- A FRONT WINDOW in the nose (a bus's flat face: its windscreen is the nose cap's rungs within P.front_window)
  if P.front_window then
    local fw = P.front_window
    local front = B:select{ group = "cap_end", where = function(c) return c[2] > fw[1] and c[2] < fw[2] end }
    window(front, "win_front", W.windshield)
  end
  if P.rear_window then
    local rw = P.rear_window
    local rear = B:select{ group = "cap_start", where = function(c) return c[2] > rw[1] and c[2] < rw[2] end }
    window(rear, "win_rear", W.back)
  end

  -- the underside and the arches: dark
  local under = faces("bottom", function() return true end, true)
  B:assign(under, { mat = "trim", group = "underbody" })

  -- CHARACTER LINES (Glenn, 2026-11-06: "Let's try smoother bodies"): the edges a subdivided body must keep or it
  -- reads as a bar of soap -- the shoulder and the sill (the flank's two long edges), the hood's and the deck's
  -- edges (the roof run ahead of the cowl and behind the deck), the arches (the underbody's outline). A faceted body
  -- (level 0) never subdivides, so these change nothing there. P.lines = { flank, panel, arch } sharpness, or false.
  if P.lines ~= false then
    local ln = P.lines or {}
    local all = function() return true end
    B:crease_border(faces("side_r", all), ln.flank or 1.6)
    B:crease_border(faces("side_l", all), ln.flank or 1.6)
    local panel = faces("roof", function(zm) return zm > G.cowl or zm < G.deck end)
    if #panel > 0 then B:crease_border(panel, ln.panel or 1.2) end
    B:crease_border(under, ln.arch or 2.5)
  end

  -- THE MOVING PANELS (kit.panel_plan): each door's rows on its side (the flank up to the belt corner, then the ledge
  -- and the glass column, each between its own seams), the hood and trunk across the top between the two belt
  -- corners. A panel's outline is creased so it reads as a panel line, not a cut.
  local plan = kit.panel_plan(P)
  if plan then
    local function rows(lo, hi, i0, i1)
      local sel = {}
      for k = 1, #stations - 1 do
        if stations[k] >= lo - 1e-6 and stations[k + 1] <= hi + 1e-6 then
          for i = i0, i1 do if i < n or wraps then sel[#sel + 1] = face(k, i) end end
        end
      end
      return sel
    end
    local function tag(sel, name, crease)
      if #sel == 0 then return end
      B:assign(sel, { panel = name })
      B:crease_border(sel, crease or 1.8)
    end
    -- x > 0 ("_l": the driver's left, the city drives on the left) is corners 2 -> 6, x < 0 corners 7 -> 1
    local sides = { { tag = "l", low = { last[2], first[4] - 1 }, up = { first[4], first[6] - 1 } },
                    { tag = "r", low = { last[9], n }, up = { last[7], last[9] - 1 } } }
    for _, d in ipairs(plan.doors) do
      for _, sd in ipairs(sides) do
        local sel = rows(d.lo_low or d.lo, d.hi_low, sd.low[1], sd.low[2])
        for _, f in ipairs(rows(d.lo_up or d.lo, d.hi_up, sd.up[1], sd.up[2])) do sel[#sel + 1] = f end
        tag(sel, "door_" .. d.name .. "_" .. sd.tag)
      end
    end
    for _, d in ipairs(plan.bus or {}) do   -- a bus's doors: the kerb side's flank, ledge and glass between the seams
      local sel = rows(d.lo, d.hi, sides[1].low[1], sides[1].low[2])
      for _, f in ipairs(rows(d.lo, d.hi, sides[1].up[1], sides[1].up[2])) do sel[#sel + 1] = f end
      tag(sel, d.name)
    end
    -- across the top from the left belt corner to the right one, BOTH corners' rounding included: the mirror of
    -- first[4] is last[9] (the section runs one way round, so a corner's points come in the other order on the far
    -- side). It stopped at first[9] once, and the hood and the trunk lid took the left wing's shoulder but not the right's.
    if plan.hood then tag(rows(plan.hood.lo, plan.hood.hi, first[4], last[9] - 1), "hood") end
    -- the tail above `y0`: every face at the back that faces back -- the cap and its window, and on a box whose
    -- roof meets the tail square (a van: its back wall above the belt is the roof run falling sheer) those rows too
    local tailZ = -P.length * 0.5 + 0.10
    local function tail(y0)
      return B:select{ normal = { 0, 0, -1 }, min_dot = 0.5, where = function(c) return c[3] < tailZ and c[2] > y0 end }
    end
    if plan.trunk and plan.trunk.kind == "tailgate" then
      tag(tail(P.belt(-P.length * 0.5) - plan.trunk.bed), "tailgate")
    elseif plan.trunk and plan.trunk.kind == "gate" then
      tag(tail(plan.trunk.y0 or (P.tail_y[2] + 0.05)), "hatch")
    elseif plan.trunk then
      local sel = rows(plan.trunk.lo, plan.trunk.hi, first[4], last[9] - 1)
      tag(sel, plan.trunk.kind == "hatch" and "hatch" or "trunk")
    end
  end

  -- the recipe's own operations (a convertible's cockpit, a pickup's bed, a van's rear door)
  if P.post then P.post(B, { faces = faces, P = P }) end
  return B, { n = n, stations = stations }
end

-- THE MOVING PANELS (ADR-0352; Glenn, 2026-11-06: "separate doors trunks hoods and add articulation points"): which
-- rows of the cage each door, the hood and the trunk take, and where they hinge. `P.panels` (the recipe's `panels`):
-- false for none (a bus's saloon has its own doors), else { doors = 1 | 2 per side, hood = false, trunk = "lid" |
-- "hatch" | false }; by default a body without a saloon gets doors (two a side when it has a B-pillar and a cabin
-- long enough behind it), a hood, and a trunk lid -- or a hatch when the deck is at the tail.
-- A door's seam steps the way a real one does: below the belt it runs just clear of the wheel arch, above it at the
-- pillar (the glass keys), so the window stays whole on the door.
function kit.panel_plan(P)
  local spec = P.panels
  if spec == false then return nil end
  -- A BUS's DOORS (ADR-0356; Glenn: "the bus should open its doors when I stop"): its saloon's two doorways on the
  -- kerb side (x > 0) -- the front one beside the driver's partition, the middle one where the seats leave its
  -- stretch of wall clear -- at the places car_interior.cpp's bus layout puts them (a test holds the two together).
  -- A bus has no car doors, hood or trunk.
  if spec == nil and P.saloon then
    local half = P.length * 0.5
    local sp = P.saloon
    local frontZ = half - (sp.front or 0.35)
    local len = frontZ - (-half + (sp.rear or 0.30))
    local d0 = len * 0.46
    return { doors = {}, bus = { { name = "bus_door_1", lo = frontZ - 1.65, hi = frontZ - 0.45 },
                                 { name = "bus_door_2", lo = frontZ - d0 - 1.25, hi = frontZ - d0 } } }
  end
  spec = type(spec) == "table" and spec or {}
  local G, half = P.glass, P.length * 0.5
  local ra = P.wheel_r + 0.075
  local front, rear = P.axles[#P.axles], P.axles[1]
  local pillar = (G.pillars or {})[1]
  local plan = { doors = {} }
  local nd = spec.doors or ((pillar and pillar - G.c_side > 0.45) and 2 or 1)
  local frontLow = front - ra - 0.08                      -- behind the front arch
  if nd >= 1 then
    local back = nd >= 2 and pillar or (pillar or G.c_side)
    plan.doors[#plan.doors + 1] = { name = "front", hi_low = frontLow, hi_up = G.a_side - 0.03, lo = back, hinge = "front" }
  end
  if nd >= 2 then
    local rearLow = math.max(rear + ra + 0.08, G.c_side + 0.03)   -- clear of the rear arch, never past the C-pillar
    plan.doors[#plan.doors + 1] = { name = "rear", hi_low = pillar, hi_up = pillar, lo_low = rearLow, lo_up = G.c_side + 0.03,
                                    hinge = "front" }
  end
  if spec.hood ~= false and G.cowl + 0.03 < half - 0.30 then plan.hood = { lo = G.cowl + 0.03, hi = half - 0.12 } end
  local trunk = spec.trunk
  if trunk == nil then trunk = (P.rear_window or G.deck + half <= 0.35) and "hatch" or "lid" end
  if trunk == "lid" and G.deck - 0.03 > -half + 0.30 then plan.trunk = { kind = "lid", lo = -half + 0.12, hi = G.deck - 0.03 }
  elseif trunk == "tailgate" then
    -- a pickup's (Glenn: "The back flap should open downward on the truck"): the tail from the bed floor up, hinged
    -- at its foot -- the bed's depth (the recipe's `bed`) below the rail
    plan.trunk = { kind = "tailgate", bed = spec.bed or 0.48 }   -- (P.belt is not drawn yet when the seams are)
  elseif trunk == "hatch" and P.rear_window then
    -- a boxy tail (its back glass in the tail cap, P.rear_window): the gate is the tail above the bumper
    plan.trunk = { kind = "gate", y0 = P.rear_window[1] - 0.40 }
  elseif trunk == "hatch" and G.c_top - 0.03 > -half + 0.15 then plan.trunk = { kind = "hatch", lo = -half + 0.12, hi = G.c_top - 0.03 }
  elseif trunk == "hatch" then
    -- the roof runs to a flat tail (a van's box): the gate is the tail above its lamps
    plan.trunk = { kind = "gate" }
  end
  return plan
end

-- how far back door `d` of the plan reaches at every height (its low and its high back edges may differ)
local function backOf(d) return math.max(d.lo_low or d.lo, d.lo_up or d.lo) end

-- the z of every seam the plan needs (kit.profile makes each a station)
function kit.seams(P)
  local plan = kit.panel_plan(P)
  local out = {}
  if not plan then return out end
  local function add(z) if z then out[#out + 1] = z end end
  for _, d in ipairs(plan.doors) do add(d.hi_low); add(d.hi_up); add(d.lo); add(d.lo_low); add(d.lo_up) end
  for _, d in ipairs(plan.bus or {}) do add(d.lo); add(d.hi) end
  if plan.hood then add(plan.hood.lo); add(plan.hood.hi) end
  if plan.trunk and plan.trunk.lo then add(plan.trunk.lo); add(plan.trunk.hi) end
  return out
end

-- ONE PARAMETRIC BODY. `o` (all metres, z from the car's centre, + toward the nose; heights from the ground):
--   L W H clear r fo ro         length, width, height, ground clearance, wheel radius, overhangs
--   axles                       optional z list (default: from the overhangs)
--   glass = { cowl, a_top, c_top, deck, a_side, c_side, pillars = {z...}, pillar_half }
--   belt  = { {t, y}, ... }     the shoulder line, t in -1 (tail) .. 1 (nose)
--   roof_drop = {front, rear}   roof below H at the windshield top / backlight top; roof_arch the crown
--   ws_exp, bl_exp              windshield / backlight curvature (1 straight, < 1 fuller)
--   roof_w = {rear, front}      roof edge as a share of the body half-width; glass_w the glass base's
--   taper = {nose, tail, len}   plan-view rounding at the ends; tuck the lift of the underside there
--   radii = {bottom, side, shoulder, glass, roof}; lamp_y, grille_y, tail_y bands; open_top (no roof)
--   post(B, ctx), extras(car)   recipe hooks: kit operations after the loft, extra parts after the build
function kit.profile(o)
  local L, W, H = o.L, o.W, o.H
  local half = L * 0.5
  local r = o.r
  local P = { name = o.name, lines = o.lines, post = o.post, extras = o.extras, color = o.color, cap_crease = o.cap_crease,
              windows = o.windows, lens = o.lens, lamps = o.lamps, grille = o.grille, grille_margin = o.grille_margin,
              rear_window = o.rear_window, front_window = o.front_window, saloon = o.saloon, sign = o.sign, signs = o.signs,
              level = o.level, grille_w = o.grille_w, open_top = o.open_top,
              cabin_back = o.cabin_back, rear_seat = o.rear_seat, truck_seating = o.truck_seating, cargo = o.cargo,
              hip_back = o.hip_back, interior = o.interior, panels = o.panels, glass_opacity = o.glass_opacity }
  P.axles = o.axles or { -(half - o.ro), half - o.fo }
  P.wheel_r = r
  P.clear = o.clear   -- the drawn ground clearance (vehicles.lua: the collision floor)
  P.wheel_w = o.wheel_w or 0.21
  P.glass = o.glass
  P.glass_width = o.glass_w or 0.93
  P.length, P.width, P.height = L, W, H
  P.fit, P.cabin, P.wheel = o.fit, o.cabin, o.wheel   -- its fittings (kit.fit), its cabin's colours, its wheel's style
  -- THE FLANK OVER THE WHEELS: `flare` (m) swells the side out round each arch, and `sill_w` { between the wheels, over
  -- them } is how far out the lower edge stands -- out at the skin over a wheel, so the arch's lip is the body's edge
  -- and not a step cut in under it
  local function nearArch(z)
    local k = 0
    for _, zc in ipairs(P.axles) do k = math.max(k, 1 - smooth((math.abs(z - zc) - r * 0.6) / (r * 1.1))) end
    return k
  end
  if o.flare then P.flare = function(z) return o.flare * nearArch(z) end end
  if o.sill_w then P.sill = function(z) return lerp(o.sill_w[1], o.sill_w[2], nearArch(z)) end end
  -- stations: the ends, the arches, the glass keys (each bracketed so a glass edge is a sharp step)
  local zs = {}
  local function add(z) if z >= -half and z <= half then zs[#zs + 1] = z end end
  for _, d in ipairs({ 0, 0.04, 0.12, 0.25, 0.45 }) do add(-half + d); add(half - d) end
  -- ARCHES: stations evenly round each arch's semicircle (every 15 degrees), so a faceted body's wheel
  -- arch reads as a curve rather than a six-sided box; plus one either side where the arch meets the sill. A body
  -- that is always subdivided asks for fewer (`arch_step`, degrees): it is rounded anyway, and every station is a ring
  -- of faces right over the hood
  local ra = r + (o.arch_gap or 0.075)
  for _, zc in ipairs(P.axles) do
    for deg = -90, 90, o.arch_step or 15 do add(zc + ra * math.sin(math.rad(deg))) end
    add(zc - ra - 0.08); add(zc + ra + 0.08)
  end
  local g = o.glass
  for _, z in ipairs({ g.cowl, g.a_top, g.c_top, g.deck, g.a_side, g.c_side }) do add(z - 0.03); add(z + 0.03) end
  for _, pz in ipairs(g.pillars or {}) do add(pz - (g.pillar_half or 0.09) - 0.02); add(pz + (g.pillar_half or 0.09) + 0.02) end
  local step = o.step or 0.35
  for z = -half + 0.45, half - 0.45, step do add(z) end
  table.sort(zs)
  local dedup = {}
  for _, z in ipairs(zs) do if #dedup == 0 or z - dedup[#dedup] > (o.min_station or 0.045) then dedup[#dedup + 1] = z end end
  P.stations = dedup
  -- THE PANEL SEAMS (ADR-0352) must be stations: a door's edge is a ring of the cage, so its faces are whole rows
  P.seams = kit.seams(P)
  for _, z in ipairs(P.seams) do
    local best, bi = math.huge, nil
    for i, s in ipairs(P.stations) do if math.abs(s - z) < best then best, bi = math.abs(s - z), i end end
    if bi and best < (o.min_station or 0.045) then P.stations[bi] = z
    elseif z > -half and z < half then P.stations[#P.stations + 1] = z; table.sort(P.stations) end
  end

  local tp = o.taper or { 0.16, 0.12, 0.55 }
  function P.half_width(z)
    local e = math.max(0, math.abs(z) - (half - tp[3])) / tp[3]
    local k = z > 0 and tp[1] or tp[2]
    return W * 0.5 * (1 - k * e * e) * (1 - (z > 0 and 0.35 or 0.25) * k / 0.14 * e ^ 4)
  end
  local archGap = o.arch_gap or 0.075
  local tuck = o.tuck or 0.20
  local tuckIn = o.tuck_in or 0.30             -- over how much of each end the underside lifts
  function P.bottom(z)
    local y = o.clear
    for _, zc in ipairs(P.axles) do
      local ra = r + archGap
      local d = math.abs(z - zc)
      if d < ra then y = math.max(y, r + math.sqrt(ra * ra - d * d) * 0.97) end
    end
    local e = math.max(0, math.abs(z) - (half - tuckIn)) / tuckIn
    return y + tuck * e * e
  end
  local beltKeys = {}
  for i, k in ipairs(o.belt) do beltKeys[i] = { k[1] * half, k[2] } end
  function P.belt(z) return curve(beltKeys, z) end
  local rd = o.roof_drop or { 0.03, 0.05 }
  local arch = o.roof_arch or 0.03
  function P.roof(z)
    if z >= g.cowl or z <= g.deck then return 0 end
    if o.open_top then return 0 end   -- a convertible's windshield is its own part (a frame and glass)
    if o.roof_keys and z <= g.a_top then   -- an explicit roof line behind the windshield (a truck's sleeper)
      local keys = {}
      for i, k in ipairs(o.roof_keys) do keys[i] = { k[1], k[2] } end
      return curve(keys, z)
    end
    if z > g.a_top then return lerp(P.belt(g.cowl) + 0.02, H - rd[1], smooth((g.cowl - z) / (g.cowl - g.a_top)) ^ (o.ws_exp or 0.8)) end
    if z < g.c_top then return lerp(P.belt(g.deck) + 0.02, H - rd[2], smooth((z - g.deck) / (g.c_top - g.deck)) ^ (o.bl_exp or 0.85)) end
    local t = (z - g.c_top) / (g.a_top - g.c_top)
    return lerp(H - rd[2], H - rd[1], t) + arch * math.sin(math.pi * t) ^ 0.7
  end
  local rw = o.roof_w or { 0.70, 0.78 }
  function P.roof_width(z) return lerp(rw[1], rw[2], smooth((z - g.deck) / (g.a_top - g.deck))) end
  P.radii = o.radii or { bottom = 0.10, side = 0.45, shoulder = 0.11, glass = 0.035, roof = 0.18 }
  P.lamp_y, P.grille_y, P.tail_y = o.lamp_y or { 0.62, 0.78 }, o.grille_y or { 0.40, 0.62 }, o.tail_y or { 0.78, 0.95 }
  return P
end

-- helpers for recipes' post hooks
local function concat(...)   -- a union: each face once
  local out, seen = {}, {}
  for _, t in ipairs({ ... }) do for _, v in ipairs(t) do if not seen[v] then seen[v] = true; out[#out + 1] = v end end end
  return out
end
-- sink the top of the body between z0 and z1 into a tub (a cockpit, a bed) `depth` deep, lined with `mat`
local function tub(B, ctx, z0, z1, depth, mat)
  local sel = concat(ctx.faces("glass_r", function(z) return z > z0 and z < z1 end),
                     ctx.faces("roof", function(z) return z > z0 and z < z1 end),
                     ctx.faces("glass_l", function(z) return z > z0 and z < z1 end))
  if #sel == 0 then return end
  local before = B:face_count()
  B:extrude(sel, depth, { 0, -1, 0 })
  local walls = {}
  for f = before, B:face_count() - 1 do walls[#walls + 1] = f end
  B:assign(sel, { mat = mat })
  B:assign(walls, { mat = mat })
  B:crease_border(sel, 1.5)
end
kit.tub = tub

-- A PANEL SHAPED TO THE FINISHED BODY (Glenn, 2026-11-06: "can they actually be integrated into the model ... on the
-- actual surface of the car"): a lens, a grille, a badge. Its outline (a rounded rectangle `size` {w, h}, corners
-- `r`; r = h/2 a pill, r = min/2 round) is laid on a plane at rule.from square to rule.dir and cast onto S point by
-- point, so it follows the surface wherever it lands -- `proud` (m) off it, its middle domed `dome` more, its edge
-- sunk `sink` into the body (no gap shows at a grazing view, and it can never float off or bury itself, which the
-- placed boxes did). Returns the part and the hit at its centre (the lamp marker), or nil when the centre misses.
function kit.patch(S, rule)
  local d = rule.dir
  local dl = math.sqrt(d[1] ^ 2 + d[2] ^ 2 + d[3] ^ 2)
  d = { d[1] / dl, d[2] / dl, d[3] / dl }
  local out = { -d[1], -d[2], -d[3] }
  local upw = math.abs(out[2]) > 0.9 and { 0, 0, 1 } or { 0, 1, 0 }
  local function cross(a, b) return { a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1] } end
  local function unit(a) local l = math.sqrt(a[1] ^ 2 + a[2] ^ 2 + a[3] ^ 2); return { a[1] / l, a[2] / l, a[3] / l } end
  local right = unit(cross(upw, out))             -- right x up = out: the loft's faces come out facing out
  local up = cross(out, right)
  local o = rule.from
  local hit0, _, face0 = S:raycast(o, d)
  if not hit0 then return nil end
  local t0 = (hit0[1] - o[1]) * d[1] + (hit0[2] - o[2]) * d[2] + (hit0[3] - o[3]) * d[3]
  local w, h = rule.size[1] * 0.5, rule.size[2] * 0.5
  local r = math.min(rule.r or 0.02, w * 0.999, h * 0.999)
  -- the outline evenly spaced, then rings shrinking toward the middle: the patch has points inside its outline to
  -- follow a curved surface (an outline and one cap spanned a lamp wrapping over the nose's edge with a flat
  -- polygon, which cut into the body)
  local ring = poly.resample(poly.section({ { -w, -h }, { w, -h }, { w, h }, { -w, h } }, r, rule.segs or 3),
                             rule.points or (rule.coarse and 12 or 24))
  -- (a coarse patch -- the mid-range body's -- has half the outline's points and one inner ring; `rings = 1` that alone)
  local SCALE = (rule.coarse or rule.rings == 1) and { 1, 1, 0.45 } or { 1, 1, 0.72, 0.45, 0.18 }
  local secs = {}
  for k, s in ipairs(SCALE) do
    local q = {}
    for i, p in ipairs(ring) do q[i] = { p[1] * s, p[2] * s } end
    secs[k] = q
  end
  local st = {}
  for k = 1, #SCALE do st[k] = k - 1 end
  local L = poly.loft{ sections = secs, stations = st, cap_start = false, cap_end = true, cap_crease = 0 }
  -- (on the panel it was cast onto: a tail lamp on a hatch rides the hatch up -- Glenn: "they should be anchored onto
  -- the hatch and move with it and not float separately")
  L:assign(L:select{}, { mat = rule.mat or "lamp", panel = rule.panel or S:panel_of(face0) })
  local proud, dome, sink = rule.proud or 0.003, rule.dome or 0.004, rule.sink or 0.012
  L:map(function(x, y, z)
    local ro = { o[1] + right[1] * x + up[1] * y, o[2] + right[2] * x + up[2] * y, o[3] + right[3] * x + up[3] * y }
    local p, n = S:raycast(ro, d)
    -- past the body's edge (a lens running off the side of a rounded nose): drawn in toward the middle until it lands,
    -- so the outline hugs the body's silhouette (a point left on a flat plane there made the ragged edge)
    local k = 1.0
    while not p and k > 0.35 do
      k = k - 0.08
      p, n = S:raycast({ o[1] + (right[1] * x + up[1] * y) * k, o[2] + (right[2] * x + up[2] * y) * k,
                         o[3] + (right[3] * x + up[3] * y) * k }, d)
    end
    if not p then p, n = { ro[1] + d[1] * t0, ro[2] + d[2] * t0, ro[3] + d[3] * t0 }, out end
    -- off the surface along its own normal, turned toward the cast where it faces away (a hit near the silhouette):
    -- along the cast alone, a lens lying over the hood's rounded edge barely cleared the paint and the paint showed
    -- through it; the patch's inner rings keep neighbouring normals close, so the outline no longer tears
    local nd = n[1] * out[1] + n[2] * out[2] + n[3] * out[3]
    if nd < 0.3 then
      local m = { n[1] + out[1] * (0.3 - nd), n[2] + out[2] * (0.3 - nd), n[3] + out[3] * (0.3 - nd) }
      local ml = math.sqrt(m[1] ^ 2 + m[2] ^ 2 + m[3] ^ 2)
      n = { m[1] / ml, m[2] / ml, m[3] / ml }
    end
    -- the ring k's share of the dome by its scale
    local s = SCALE[math.floor(z + 0.5) + 1]
    local off = z < 0.5 and -sink or proud + dome * (1 - s * s)
    return p[1] + n[1] * off, p[2] + n[2] * off, p[3] + n[3] * off
  end)
  return L, hit0
end

-- LAMP LENSES AND THE GRILLE, shaped to the finished body (kit.patch). P.lamps = false for none.
function kit.lamps(P, car, S)
  if P.lamps == false or not S then return end
  local coarse = car.coarse or false
  local half = P.length * 0.5
  car.markers = car.markers or {}
  local lens = P.lens or {}
  -- THE GRILLE: a dark panel on the nose within the grille band, a chrome bar across it every 6 cm
  if P.grille ~= false then
    local gy = P.grille_y
    local gw = (P.grille_w or 0.62) * P.half_width(half)
    local gh = gy[2] - gy[1]
    local cy = 0.5 * (gy[1] + gy[2])
    local g = kit.patch(S, { from = { 0, cy, half + 1.0 }, dir = { 0, 0, -1 }, size = { gw * 2, gh }, r = 0.02,
                             proud = 0.002, dome = 0, mat = "grille", coarse = coarse })
    if g then
      car.polys[#car.polys + 1] = g
      local bars = P.grille_bars or math.max(2, math.floor(gh / 0.06))
      for i = 1, bars - 1 do
        local y = gy[1] + gh * i / bars
        local b = kit.patch(S, { from = { 0, y, half + 1.0 }, dir = { 0, 0, -1 }, size = { gw * 2 - 0.05, 0.012 },
                                 r = 0.005, segs = 1, proud = 0.006, dome = 0, sink = 0.004, mat = P.grille_mat or "chrome",
                                 coarse = coarse })
        if b then car.polys[#car.polys + 1] = b end
      end
    end
  end
  if lens.units then return kit.lamp_units(P, car, S, coarse, car.fine) end
  local hy, ty = P.lamp_y, P.tail_y
  local hx = (lens.head_x or 0.70) * P.half_width(half - 0.25)
  local hwid, hhei = lens.head_w or 0.34, math.min(hy[2] - hy[1], 0.12)
  -- SIDE NAMES ARE PHYSICAL (car_mesh.cpp): forward +Z, up +Y, the driver's LEFT is +X. These were swapped (+X
  -- tagged "_r"), so every kit body blinked the opposite indicator (Glenn, 2026-10-20: "It uses the opposite light").
  for _, sx in ipairs({ 1, -1 }) do
    -- (centred in the band: a smooth body's nose rounds down into the band's top)
    local part, at = kit.patch(S, { from = { sx * hx, 0.5 * (hy[1] + hy[2]), half + 1.0 }, dir = { 0, 0, -1 },
                                    size = { hwid, hhei }, r = lens.head_r or hhei * 0.35, mat = "lamp", coarse = coarse })
    if part then
      car.polys[#car.polys + 1] = part
      car.markers[#car.markers + 1] = { name = sx > 0 and "headlight_l" or "headlight_r", pos = at }
    end
  end
  if ty[1] < P.height then
    local tx = (lens.tail_x or 0.72) * P.half_width(-half + 0.25)
    local twid, thei = lens.tail_w or 0.36, math.min(ty[2] - ty[1], 0.14)
    for _, sx in ipairs({ 1, -1 }) do
      local part, at = kit.patch(S, { from = { sx * tx, 0.5 * (ty[1] + ty[2]), -half - 1.0 }, dir = { 0, 0, 1 },
                                      size = { twid, thei }, r = lens.tail_r or thei * 0.25, mat = "lamp_red", coarse = coarse })
      if part then
        car.polys[#car.polys + 1] = part
        car.markers[#car.markers + 1] = { name = sx > 0 and "taillight_l" or "taillight_r", pos = at }
      end
    end
  end
end

-- LAMP UNITS (P.lens.units, ADR-0762): a modern car's lamps, wrapped round its corners. Each end's unit is a dark housing
-- laid on the skin with its lenses standing in it: ahead a pair of round lamps over a thin light bar; behind a red ring
-- of light, a clear reversing lens inside it. `yaw` (degrees) turns the unit toward its side.
--   units = { head = { x, y, w, h, yaw }, tail = { x, y, w, h, yaw } }: the middle, measured from the car's
function kit.lamp_units(P, car, S, coarse, fine)
  local half = P.length * 0.5
  local u = P.lens.units
  for _, sx in ipairs({ 1, -1 }) do
    for _, ahead in ipairs({ true, false }) do
      local c = ahead and u.head or u.tail
      local fz = ahead and 1 or -1
      local a = math.rad(c.yaw or 0)
      local dir = { -sx * math.sin(a), 0, -fz * math.cos(a) }
      local rx, rz = -dir[3], dir[1]                -- along the unit, on the level
      -- a patch `du` along the unit from its middle, toward the car's side when it is positive
      local out = (rx * sx > 0) and 1 or -1
      local z0 = fz * (half - (c.back or 0.10))
      local function lay(du, dv, w, h, r, mat, proud, dome)
        local px, pz = sx * c.x + rx * out * du, z0 + rz * out * du
        local part, at = kit.patch(S, { from = { px - dir[1], c.y + dv, pz - dir[3] }, dir = dir, size = { w, h }, r = r, mat = mat,
                                        proud = proud, dome = dome or 0.002, coarse = coarse, points = not coarse and (fine and 28 or 20) or nil, segs = fine and 4 or 3,
                                        rings = not fine and 1 or nil })   -- (a driven car's keep their inner rings: they wrap a corner)
        if part then car.polys[#car.polys + 1] = part end
        return at
      end
      lay(0, 0, c.w, c.h, c.h * 0.32, "gloss", 0.002, 0.002)
      local at
      if ahead then
        local d = c.h * 0.56
        at = lay(-c.w * 0.05, c.h * 0.10, d, d, d * 0.5, "lamp", 0.004, 0.004)
        if not coarse then lay(-c.w * 0.05 - d * 1.35, c.h * 0.10, d, d, d * 0.5, "lamp", 0.004, 0.004) end
        lay(c.w * 0.02, -c.h * 0.33, c.w * 0.82, c.h * 0.11, c.h * 0.05, "lamp", 0.006, 0.001)
        if not coarse then lay(c.w * 0.36, c.h * 0.10, c.w * 0.13, c.h * 0.34, 0.010, "lamp_amber", 0.005, 0.001) end
      else
        at = lay(0, c.h * 0.24, c.w * 0.90, c.h * 0.26, c.h * 0.12, "lamp_red", 0.006, 0.002)
        lay(c.w * 0.18, -c.h * 0.22, c.w * 0.52, c.h * 0.30, c.h * 0.10, "lamp_red", 0.006, 0.002)
        if not coarse then lay(-c.w * 0.27, -c.h * 0.22, c.w * 0.30, c.h * 0.30, c.h * 0.10, "reverse", 0.006, 0.002) end
      end
      if at then
        car.markers[#car.markers + 1] = { name = (ahead and "headlight" or "taillight") .. (sx > 0 and "_l" or "_r"), pos = at }
      end
    end
  end
end

-- THE FITTINGS (ADR-0762): what is fixed to a finished body -- wing mirrors, door handles, wipers, plates, the lower
-- grille, the badge, exhausts, an aerial. A spec asks for them in its `fit` table; each is cast onto the skin, so it
-- sits on whatever shape the body came out, and it rides the panel it landed on. Polys go in car.polys (they are the
-- skin's), solid pieces are returned: { mat, mesh, panel }, in the body's ground space.
--   fit = { shut = m, mirrors = true, handles = true, wipers = true, plates = { front = y, rear = y },
--           intake = { y, w, h }, corners = { x, y, w, h }, diffuser = { y, w, h }, skirts = { y, h }, badge = { front = y, rear = y },
--           exhausts = { x, y }, aerial = z }
function kit.fit(P, car, S, coarse, fine)
  local fit = fine and FIT.fine or FIT.street
  local out = {}
  local F = P.fit
  if not F then return out end
  local half = P.length * 0.5
  local function put(list, face)
    for _, p in ipairs(list) do out[#out + 1] = { mat = p.mat, mesh = p.mesh, panel = face and S:panel_of(face) or "body" } end
  end
  local function lay(rule)
    rule.coarse = coarse
    if not (fine and rule.wraps) then rule.rings = 1 end   -- (`wraps`: it goes round a corner, and up close needs the points inside)
    if not fine then rule.points = rule.points and rule.points * 0.5 or 16 end
    local part = kit.patch(S, rule)
    if part then car.polys[#car.polys + 1] = part end
  end
  local plan = kit.panel_plan(P)
  local G = P.glass
  if F.arches and not coarse then
    -- THE WHEEL ARCHES' LININGS: a black half drum over each wheel and the wall at its inner end -- through the gap round
    -- a tyre one sees a lined arch, and from the seats no wheel. Clear of a front wheel at full lock.
    local r = P.wheel_r + 0.075
    for i, zc in ipairs(P.axles) do
      local x1 = P.width * 0.5 - 0.075
      local x0 = P.width * 0.5 - P.wheel_w - (i == #P.axles and 0.26 or 0.10)
      local y0, plan2 = P.wheel_r - 0.10, {}
      local a0 = math.asin((P.wheel_r - y0) / r)
      local n = fine and 14 or 10
      for k = 0, n do
        local a = math.pi + a0 - (math.pi + 2 * a0) * k / n
        plan2[#plan2 + 1] = { r * math.cos(a), r * math.sin(a) }
      end
      local drum = {}
      for k = 1, #plan2 do             -- (kept under the hood and the shoulder, where they come down over it)
        local z = zc + plan2[k][1]
        plan2[k][2] = math.min(plan2[k][2], P.belt(z) - 0.075 - P.wheel_r)
        drum[k] = { 0, P.wheel_r + plan2[k][2], z }
      end
      for _, sx in ipairs({ 1, -1 }) do
        local band = mesh.sweep(mesh.profile.rect(0.008, x1 - x0), drum, { up = { 1, 0, 0 } })
        put({ { mat = "trim", mesh = mesh.translate(band, { sx * 0.5 * (x0 + x1), 0, 0 }) } })
        -- (a plan is x, z: stood on its edge, its thickness across the car)
        local wall = mesh.rotate_y(mesh.rotate_x(mesh.extrude(plan2, 0.008), -math.pi * 0.5), math.pi * 0.5)
        put({ { mat = "trim", mesh = mesh.translate(wall, { sx * x0, P.wheel_r, zc }) } })
      end
    end
  end
  if fine and plan and plan.hood and F.arches then
    local z0, z1 = G.cowl - 0.02, half - 0.22
    local y0 = P.bottom(0) + 0.10            -- (the sill's height: over an axle the underside is the arch)
    -- (the hood's lowest is over its front end, a few centimetres of its own thickness under the skin)
    local h = P.belt(z1) - 0.09 - y0
    put(fit.moved(fit.engine(P.width - 2 * P.wheel_w - 0.54, z1 - z0, h), { 0, y0, 0.5 * (z0 + z1) }))
  end
  if F.seams and fine then       -- where a bumper meets the body: a dark line across, round the corners
    for _, s in ipairs({ { F.seams.front, 1 }, { F.seams.rear, -1 } }) do
      if s[1] then
        lay{ from = { 0, s[1], s[2] * (half + 1) }, dir = { 0, 0, -s[2] }, size = { P.width * 0.94, 0.006 }, r = 0.0029, segs = 1, mat = "gasket",
             proud = 0.0012, dome = 0, points = 72 }
      end
    end
  end
  for _, sx in ipairs({ 1, -1 }) do
    local function sided(list) return sx > 0 and list or fit.mirrored(list) end
    if F.mirrors then
      -- at the foot of the side glass's front corner
      local z = G.a_side - 0.13
      local hit, _, face = S:raycast({ sx * 3, P.belt(z) - 0.015, z }, { -sx, 0, 0 })
      if hit then put(fit.moved(sided(fit.wing_mirror(coarse)), { hit[1] - sx * 0.02, hit[2], hit[3] }), face) end
    end
    if F.handles and plan and not coarse then
      for _, d in ipairs(plan.doors) do
        -- near the door's back edge, under the shoulder
        local z = backOf(d) + 0.17
        local y = P.belt(z) - 0.115
        local hit, _, face = S:raycast({ sx * 3, y, z }, { -sx, 0, 0 })
        if hit then
          lay{ from = { sx * 3, y, z }, dir = { -sx, 0, 0 }, size = { 0.150, 0.052 }, r = 0.022, mat = "gasket", proud = 0.0015, dome = 0 }
          put(fit.moved(sided(fit.door_handle()), hit), face)
        end
      end
    end
    if F.skirts and not coarse then
      local a, b = P.axles[1] + P.wheel_r + 0.16, P.axles[#P.axles] - P.wheel_r - 0.16
      lay{ from = { sx * 3, F.skirts[1], 0.5 * (a + b) }, dir = { -sx, 0, 0 }, size = { b - a, F.skirts[2] }, r = 0.012, mat = "trim",
           proud = 0.003, dome = 0, points = 48, panel = "body" }   -- (the sill's: the doors open over it)
    end
    if F.corners and not coarse then     -- the bumper's dark corners, a lamp's worth of nothing in each
      local c = F.corners
      local x = sx * (c[1] + 0.25)       -- (cast in at a slant from a metre off: it lands that much nearer the middle)
      lay{ wraps = true, from = { x, c[2], half + 1 }, dir = { -sx * 0.25, 0, -1 }, size = { c[3], c[4] }, r = 0.02, mat = "gloss", proud = 0.002, dome = 0 }
      lay{ from = { x, c[2] + c[4] * 0.34, half + 1 }, dir = { -sx * 0.25, 0, -1 }, size = { c[3] * 0.8, 0.010 }, r = 0.004, mat = "chrome",
           proud = 0.006, dome = 0, segs = 1 }
      lay{ from = { x, c[2] + 0.12, -half - 1 }, dir = { -sx * 0.25, 0, 1 }, size = { 0.20, 0.028 }, r = 0.010, mat = "reflector", proud = 0.003, dome = 0.001 }
    end
    if F.exhausts and not coarse then
      local pipe = mesh.rotate_x(mesh.revolve({ { 0.030, -0.09 }, { 0.036, -0.09 }, { 0.036, 0.0 }, { 0.029, 0.0 }, { 0.028, -0.07 }, { 0, -0.07 } },
                                              { segs = 20, crease = 40 }), -math.pi * 0.5)
      put({ { mat = "gasket", mesh = mesh.translate(mesh.rotate_x(mesh.cylinder(0.028, 0.004, 12), math.pi * 0.5), { sx * F.exhausts[1], F.exhausts[2], -half + 0.01 }) } })
      put({ { mat = "chrome", mesh = mesh.translate(mesh.scale(pipe, { 1.5, 0.9, 1 }), { sx * F.exhausts[1], F.exhausts[2], -half - 0.020 }) } })
    end
  end
  if F.intake then
    lay{ from = { 0, F.intake[1], half + 1 }, dir = { 0, 0, -1 }, size = { F.intake[2], F.intake[3] }, r = 0.035, mat = "trim", proud = 0.002, dome = 0 }
  end
  if F.chin and not coarse then        -- the lip under the nose
    lay{ from = { 0, F.chin[1], half + 1 }, dir = { 0, 0, -1 }, size = { F.chin[2], F.chin[3] }, r = 0.012, mat = "trim", proud = 0.010, dome = 0, points = 48 }
  end
  if F.diffuser then
    lay{ from = { 0, F.diffuser[1], -half - 1 }, dir = { 0, 0, 1 }, size = { F.diffuser[2], F.diffuser[3] }, r = 0.030, mat = "trim", proud = 0.003, dome = 0 }
  end
  if coarse then return out end
  if F.plates then
    lay{ from = { 0, F.plates.front, half + 1 }, dir = { 0, 0, -1 }, size = { 0.52, 0.111 }, r = 0.008, mat = "plate", proud = 0.012, dome = 0, sink = 0.004 }
    lay{ from = { 0, F.plates.rear, -half - 1 }, dir = { 0, 0, 1 }, size = { 0.52, 0.111 }, r = 0.008, mat = "plate_rear", proud = 0.008, dome = 0, sink = 0.004 }
  end
  if F.badge then
    lay{ from = { 0, F.badge.front, half + 1 }, dir = { 0, 0, -1 }, size = { 0.105, 0.052 }, r = 0.026, mat = "chrome", proud = 0.008, dome = 0.005 }
    lay{ from = { 0, F.badge.rear, -half - 1 }, dir = { 0, 0, 1 }, size = { 0.105, 0.052 }, r = 0.026, mat = "chrome", proud = 0.006, dome = 0.005 }
  end
  if F.wipers then
    -- parked along the screen's foot: each blade a dark strip following the glass, its arm from the cowl
    local y0 = P.belt(G.cowl) + 0.065
    for _, w in ipairs({ { -0.64, -0.06 }, { 0.02, 0.60 } }) do
      local blade, arm = {}, {}
      for i = 0, 6 do
        local x = lerp(w[1], w[2], i / 6)
        local hit, n = S:raycast({ x, y0 + 0.012 * i / 6, half + 1 }, { 0, 0, -1 })
        if hit then
          blade[#blade + 1] = { hit[1] + n[1] * 0.012, hit[2] + n[2] * 0.012, hit[3] + n[3] * 0.012 }
          if i >= 3 then arm[#arm + 1] = { hit[1] + n[1] * 0.026, hit[2] + n[2] * 0.026 - 0.016 * (i - 3) / 3, hit[3] + n[3] * 0.026 } end
        end
      end
      if #blade > 2 then put({ { mat = "tyre", mesh = mesh.sweep(mesh.profile.rect(0.008, 0.020), blade) } }) end
      if #arm > 1 then
        local foot = arm[#arm]
        arm[#arm + 1] = { foot[1] + 0.05, foot[2] - 0.055, foot[3] + 0.045 }
        put({ { mat = "trim", mesh = mesh.sweep(mesh.profile.rect(0.014, 0.008), arm) } })
      end
    end
  end
  if F.aerial then
    local hit, _, face = S:raycast({ 0, P.height + 1, F.aerial }, { 0, -1, 0 })
    if hit then
      local fin = mesh.move_by(mesh.rounded_box({ 0.046, 0.060, 0.150 }, 0.018), function(_, p)
        local t = (p[2] + 0.03) / 0.06
        return { p[1] * (1 - 0.65 * t), p[2], p[3] * (1 - 0.45 * t) - 0.045 * t }
      end)
      put({ { mat = "gloss", mesh = mesh.translate(fin, { 0, hit[2] + 0.022, hit[3] }) } }, face)
    end
  end
  return out
end

-- a box part whose local +z faces `normal` (its local +y kept as near world up as it can be), centred at `at`
function kit.oriented_box(size, at, normal, mat)
  local B = poly.box(size)
  B:crease_faces(B:select{}, 3)
  B:assign(B:select{}, { mat = mat or "trim" })
  local nl = math.sqrt(normal[1] ^ 2 + normal[2] ^ 2 + normal[3] ^ 2)
  local n = { normal[1] / nl, normal[2] / nl, normal[3] / nl }
  -- right = up x n, then up' = n x right
  local rt = { 1 * n[3] - 0 * n[2], 0 * n[1] - 0 * n[3], 0 * n[2] - 1 * n[1] }
  local rl = math.sqrt(rt[1] ^ 2 + rt[2] ^ 2 + rt[3] ^ 2)
  if rl < 1e-6 then rt = { 1, 0, 0 } else rt = { rt[1] / rl, rt[2] / rl, rt[3] / rl } end
  local up = { n[2] * rt[3] - n[3] * rt[2], n[3] * rt[1] - n[1] * rt[3], n[1] * rt[2] - n[2] * rt[1] }
  B:map(function(x, y, z)
    return at[1] + x * rt[1] + y * up[1] + z * n[1],
           at[2] + x * rt[2] + y * up[2] + z * n[2],
           at[3] + x * rt[3] + y * up[3] + z * n[3]
  end)
  return B
end

-- THE PLACEMENT GRAMMAR. A rule sets a part ON a finished surface: cast from `from` along `dir`; on a miss
-- step the origin by `step` (default 2 cm down) up to `tries` times; at the hit, orient the part to the
-- surface normal and sink it `embed` into the surface (the rest stands proud). Returns the part and its
-- centre, or nil when nothing was hit. Lamps use it; mirrors, handles, badges and grilles can.
function kit.attach(S, rule)
  local o = { rule.from[1], rule.from[2], rule.from[3] }
  local step = rule.step or { 0, -0.02, 0 }
  for _ = 1, rule.tries or 12 do
    local hit, nrm = S:raycast(o, rule.dir)
    if hit then
      local d = rule.size[3]
      local e = rule.embed or 0.01
      local at = { hit[1] + nrm[1] * (d * 0.5 - e), hit[2] + nrm[2] * (d * 0.5 - e), hit[3] + nrm[3] * (d * 0.5 - e) }
      return kit.oriented_box(rule.size, at, nrm, rule.mat), at, nrm
    end
    o = { o[1] + step[1], o[2] + step[2], o[3] + step[3] }
  end
  return nil
end

-- a separate rounded box part (truck boxes, trailers, signs): poly parts in ground space. `bevel` is the
-- edge crease: 1 soft, 2.5 a crisp panel edge with a small radius
function kit.box_part(size, at, bevel, mat, level)
  local P = poly.box(size)
  P:crease_faces(P:select{ all = true }, bevel or 2.5)
  local all = P:select{ where = function() return true end }
  P:assign(all, { mat = mat or "body" })
  local S = (level or 0) > 0 and P:subdivide(level) or P   -- faceted parts are plain boxes
  S:translate(at)
  return S
end

-- a CYLINDER part: `sides`-gon rings along its axis ("x", "y" or "z"), capped, centred at `at`; the
-- polygon is symmetric so its caps close as clean quad ladders
function kit.cylinder_part(radius, length, sides, at, axis, mat)
  local n = sides or 12
  local ring = {}
  for i = 0, n - 1 do
    local a = -math.pi * 0.5 + (i + 0.5) * 2 * math.pi / n
    ring[#ring + 1] = { radius * math.cos(a), radius * math.sin(a) }
  end
  local C = poly.loft{ sections = { ring, ring }, stations = { -length * 0.5, length * 0.5 }, cap_start = true, cap_end = true,
                       cap_crease = 3 }
  C:assign(C:select{}, { mat = mat or "trim" })
  if axis == "x" then C:map(function(x, y, z) return z, y, -x end)
  elseif axis == "y" then C:map(function(x, y, z) return x, z, -y end) end
  C:translate(at)
  return C
end

-- a box part tilted `rake` degrees about x (top leaning back toward -z), centred at `at`
function kit.tilted_box(size, at, rake, mat)
  local P = poly.box(size)
  P:crease_faces(P:select{}, 3)
  P:assign(P:select{}, { mat = mat or "body" })
  local a = math.rad(rake or 0)
  local c, sn = math.cos(a), math.sin(a)
  P:map(function(x, y, z) return x, y * c - z * sn, y * sn + z * c end)
  P:translate(at)
  return P
end

-- A CONVERTIBLE'S WINDSHIELD: a raked frame (two A-posts and a header rail) round a glass pane, standing
-- on the cowl. `w` wide, `h` tall along its rake, at station z (its foot), belt height y.
function kit.windshield_frame(car, w, h, z, y, rake)
  local a = math.rad(rake)
  local up, back = math.cos(a), math.sin(a)          -- the frame's own up, in (y, -z)
  local function at(u)                                -- a point u along the frame's height, centred
    return { 0, y + u * up, z - u * back }
  end
  local mid = at(h * 0.5)
  car.polys[#car.polys + 1] = kit.tilted_box({ w - 0.08, h - 0.06, 0.012 }, mid, -rake, "glass")
  local post = 0.045
  for _, sx in ipairs({ 1, -1 }) do
    car.polys[#car.polys + 1] = kit.tilted_box({ post, h, 0.05 }, { sx * (w * 0.5 - post * 0.5), mid[2], mid[3] }, -rake, "trim")
  end
  local top = at(h - 0.02)
  car.polys[#car.polys + 1] = kit.tilted_box({ w, 0.045, 0.05 }, top, -rake, "trim")
end

-- THE FLEET. Each spec is a plain table; kit.SPECS[name]() builds its profile.
kit.SPECS = {}
local S = kit.SPECS

-- THE SEDAN (redrawn in ADR-0762): a mid-size saloon of today. The cabin sits forward over a long wheelbase with a real
-- back bench, the shoulder rises to a high short deck, the ends are full and square-shouldered, and the skin swells over
-- each wheel. Sizes are typical ones, not a particular car's.
S.sedan = function() return kit.profile{
  name = "sedan", L = 4.70, W = 1.84, H = 1.45, clear = 0.15, r = 0.335, wheel_w = 0.225, axles = { -1.38, 1.40 },
  glass = { cowl = 0.78, a_top = 0.02, c_top = -1.10, deck = -1.74, a_side = 0.60, c_side = -1.42, pillars = { -0.38 }, pillar_half = 0.055 },
  belt = { { -1, 0.93 }, { -0.955, 1.03 }, { -0.74, 1.035 }, { -0.3, 0.985 }, { 0.12, 0.955 }, { 0.33, 0.93 }, { 0.75, 0.83 }, { 0.94, 0.74 }, { 1, 0.64 } },
  roof_drop = { 0.025, 0.055 }, roof_arch = 0.028, ws_exp = 0.86, bl_exp = 0.88, roof_w = { 0.66, 0.74 }, glass_w = 0.925,
  radii = { bottom = 0.05, side = 0.34, shoulder = 0.055, glass = 0.025, roof = 0.17 },
  taper = { 0.075, 0.060, 0.62 }, tuck = 0.07, tuck_in = 0.45, arch_gap = 0.042, flare = 0.022, sill_w = { 0.93, 0.985 },
  hip_back = 1.12, cabin_back = -1.74, wheel = { spokes = 5, rim = 0.70 },
  lines = { flank = 1.3, panel = 1.0, arch = 3 }, arch_step = 30,
  windows = { side = { edge = 1.4, corner = 1.0, mat = "chrome", gasket = 0.016 },
              windshield = { edge = 1.2, corner = 0.7, mat = "gloss", gasket = 0.034 },
              back = { edge = 1.2, corner = 0.7, mat = "gloss", gasket = 0.030 } },
  grille_y = { 0.50, 0.655 }, grille_w = 0.50, grille_bars = 4, grille_mat = "chrome",
  lens = { units = { head = { x = 0.66, y = 0.640, w = 0.44, h = 0.125, yaw = 34, back = 0.12 },
                     tail = { x = 0.66, y = 0.845, w = 0.46, h = 0.150, yaw = 30, back = 0.10 } } },
  fit = { shut = 0.005, mirrors = true, handles = true, wipers = true, plates = { front = 0.43, rear = 0.66 },
          intake = { 0.300, 0.92, 0.120 }, corners = { 0.615, 0.335, 0.20, 0.120 }, diffuser = { 0.320, 1.36, 0.17 }, arches = true,
          seams = { rear = 0.565 }, chin = { 0.205, 1.32, 0.035 },
          skirts = { 0.200, 0.050 }, badge = { front = 0.70, rear = 0.86 }, exhausts = { 0.50, 0.30 }, aerial = -0.98 },
  cabin = { seat = { 0.30, 0.185, 0.105 }, seat_insert = { 0.36, 0.23, 0.14 } },
  color = { 0.62, 0.06, 0.07 } } end

S.taxi = function()
  local P = S.sedan()
  P.name = "taxi"
  P.color = { 0.95, 0.72, 0.05 }
  P.extras = function(car)
    car.polys[#car.polys + 1] = kit.box_part({ 0.62, 0.16, 0.26 }, { 0, car.height + 0.07, -0.35 }, 1.0, "sign")
  end
  return P
end

S.hatchback = function() return kit.profile{
  name = "hatchback", L = 4.05, W = 1.78, H = 1.48, clear = 0.15, r = 0.31, fo = 0.82, ro = 0.62,
  glass = { cowl = 0.62, a_top = 0.05, c_top = -1.55, deck = -1.98, a_side = 0.52, c_side = -1.45, pillars = { -0.35 } },
  belt = { { -1, 0.82 }, { -0.9, 0.97 }, { -0.5, 0.97 }, { 0.3, 0.93 }, { 0.8, 0.84 }, { 1, 0.64 } },
  roof_drop = { 0.03, 0.06 }, bl_exp = 0.6, roof_w = { 0.74, 0.78 },
  windows = { side = { edge = 1.2, corner = 1.0 }, windshield = { edge = 1.0, corner = 0.6 }, back = { edge = 1.2, corner = 1.0 } },
  color = { 0.10, 0.36, 0.68 } } end

S.suv = function() return kit.profile{
  name = "suv", L = 4.75, W = 1.92, H = 1.78, clear = 0.21, r = 0.37, fo = 0.92, ro = 0.95,
  glass = { cowl = 0.72, a_top = 0.05, c_top = -2.05, deck = -2.33, a_side = 0.62, c_side = -2.0, pillars = { -0.3, -1.35 } },
  belt = { { -1, 1.02 }, { -0.9, 1.12 }, { -0.4, 1.13 }, { 0.3, 1.10 }, { 0.8, 1.02 }, { 1, 0.86 } },
  roof_drop = { 0.03, 0.04 }, roof_arch = 0.015, bl_exp = 0.5, roof_w = { 0.80, 0.82 },
  radii = { bottom = 0.10, side = 0.35, shoulder = 0.10, glass = 0.035, roof = 0.14 },
  lamp_y = { 0.80, 0.95 }, grille_y = { 0.52, 0.80 }, tail_y = { 0.98, 1.12 },
  windows = { side = { edge = 1.5, corner = 1.5 }, windshield = { edge = 1.2, corner = 1.0 }, back = { edge = 1.5, corner = 1.5 } },
  color = { 0.18, 0.20, 0.23 } } end

S.jeep = function() return kit.profile{
  name = "jeep", L = 4.25, W = 1.90, H = 1.86, clear = 0.27, r = 0.40, fo = 0.72, ro = 0.72,
  -- the roof runs flat to the tail (c_top / deck past it): a boxy tail is a tall panel with the rear
  -- window in it (rear_window), not a sloped backlight
  glass = { cowl = 0.55, a_top = 0.38, c_top = -2.40, deck = -2.50, a_side = 0.36, c_side = -1.85, pillars = { -0.45 } },
  belt = { { -1, 1.15 }, { -0.92, 1.18 }, { 0.2, 1.18 }, { 0.9, 1.12 }, { 1, 1.00 } },
  roof_drop = { 0.02, 0.02 }, roof_arch = 0.0, ws_exp = 1.0, bl_exp = 1.0, roof_w = { 0.86, 0.86 }, glass_w = 0.95,
  taper = { 0.05, 0.03, 0.3 }, tuck = 0.10, arch_gap = 0.09,
  radii = { bottom = 0.05, side = 0.08, shoulder = 0.04, glass = 0.02, roof = 0.06 },
  lamp_y = { 0.95, 1.10 }, grille_y = { 0.62, 1.02 }, tail_y = { 1.0, 1.15 },
  cap_crease = 1.0, color = { 0.24, 0.30, 0.18 }, rear_window = { 1.25, 1.78 },
  windows = { side = { edge = 2.5, corner = 3 }, windshield = { edge = 2.5, corner = 3 }, back = { edge = 2.5, corner = 3 } },
  extras = function(car)   -- the spare wheel on the tailgate
    car.spare = { 0, 1.05, -(4.25 * 0.5) - 0.12 }
  end } end

-- THE OFF-ROADER (#41, Glenn: "a 4x4 truck: bigger, wider wheels and long-travel suspension"): a jeep's
-- boxy cabin lifted on 0.96 m tyres, short overhangs for approach and departure angles, a roof rack
S.offroad = function() return kit.profile{
  name = "offroad", L = 4.60, W = 2.05, H = 2.10, clear = 0.42, r = 0.48, fo = 0.70, ro = 0.72,
  glass = { cowl = 0.60, a_top = 0.40, c_top = -2.55, deck = -2.65, a_side = 0.38, c_side = -1.95, pillars = { -0.55 } },
  belt = { { -1, 1.42 }, { -0.92, 1.45 }, { 0.2, 1.45 }, { 0.9, 1.38 }, { 1, 1.25 } },
  roof_drop = { 0.02, 0.02 }, roof_arch = 0.0, ws_exp = 1.0, bl_exp = 1.0, roof_w = { 0.86, 0.86 }, glass_w = 0.95,
  taper = { 0.05, 0.03, 0.3 }, tuck = 0.10, arch_gap = 0.14,
  radii = { bottom = 0.05, side = 0.08, shoulder = 0.04, glass = 0.02, roof = 0.06 },
  lamp_y = { 1.18, 1.32 }, grille_y = { 0.80, 1.28 }, tail_y = { 1.20, 1.36 },
  cap_crease = 1.0, color = { 0.85, 0.42, 0.08 }, rear_window = { 1.55, 2.02 },
  truck_seating = true, rear_seat = true,
  windows = { side = { edge = 2.5, corner = 3 }, windshield = { edge = 2.5, corner = 3 }, back = { edge = 2.5, corner = 3 } },
  extras = function(car)
    car.spare = { 0, 1.35, -(4.60 * 0.5) - 0.14 }
    -- a roof rack: two rails and three bars
    for _, sx in ipairs({ 1, -1 }) do
      car.polys[#car.polys + 1] = kit.box_part({ 0.05, 0.05, 1.9 }, { sx * 0.78, 2.14, -0.95 }, 3, "chassis")
    end
    for _, z in ipairs({ -1.8, -0.95, -0.1 }) do
      car.polys[#car.polys + 1] = kit.box_part({ 1.60, 0.04, 0.05 }, { 0, 2.17, z }, 3, "chassis")
    end
    -- a skid plate and tow hooks at the nose
    car.polys[#car.polys + 1] = kit.box_part({ 1.2, 0.05, 0.8 }, { 0, 0.40, 1.8 }, 3, "chassis")
    -- STEEL BUMPERS standing proud of the body at each end, as a trail truck's do: the nose's is what meets a ledge's
    -- edge first and rides the front up it (the collision hull is cut to the approach angle from the car's own length;
    -- without them a 0.5 m step, taller than the wheel, caught the bodywork -- the lamp boxes had been doing it)
    car.polys[#car.polys + 1] = kit.box_part({ 1.86, 0.16, 0.12 }, { 0, 0.74, 4.60 * 0.5 + 0.05 }, 3, "chassis")
    car.polys[#car.polys + 1] = kit.box_part({ 1.80, 0.14, 0.10 }, { 0, 0.76, -(4.60 * 0.5) - 0.04 }, 3, "chassis")
    for _, sx in ipairs({ 1, -1 }) do   -- the tow hooks
      car.polys[#car.polys + 1] = kit.box_part({ 0.05, 0.08, 0.10 }, { sx * 0.55, 0.64, 4.60 * 0.5 + 0.10 }, 3, "chrome")
    end
  end } end

S.convertible = function() return kit.profile{
  name = "convertible", L = 4.45, W = 1.82, H = 1.30, clear = 0.13, r = 0.33, fo = 0.88, ro = 0.95,
  glass = { cowl = 0.45, a_top = 0.10, c_top = -1.0, deck = -1.30, a_side = 0.0, c_side = 0.0, pillars = {} },
  belt = { { -1, 0.80 }, { -0.85, 0.88 }, { -0.4, 0.90 }, { 0.2, 0.87 }, { 0.8, 0.80 }, { 1, 0.62 } },
  open_top = true, roof_drop = { 0.05, 0.1 },
  color = { 0.88, 0.88, 0.86 },
  post = function(B, ctx) kit.tub(B, ctx, -1.25, 0.05, 0.42, "interior") end,
  extras = function(car) kit.windshield_frame(car, 1.50, 0.46, 0.30, 0.87, 58) end } end

S.pickup = function() return kit.profile{
  name = "pickup", panels = { trunk = "tailgate" }, L = 5.60, W = 2.00, H = 1.90, clear = 0.24, r = 0.40, fo = 0.95, ro = 1.10,
  glass = { cowl = 1.05, a_top = 0.50, c_top = -0.55, deck = -0.66, a_side = 0.95, c_side = -0.50, pillars = { 0.0 } },
  belt = { { -1, 1.12 }, { -0.95, 1.14 }, { -0.2, 1.14 }, { 0.5, 1.10 }, { 0.9, 1.04 }, { 1, 0.90 } },
  roof_drop = { 0.02, 0.02 }, roof_arch = 0.01, bl_exp = 1.0, roof_w = { 0.84, 0.82 },
  taper = { 0.10, 0.03, 0.45 }, tuck = 0.12,
  radii = { bottom = 0.08, side = 0.25, shoulder = 0.07, glass = 0.03, roof = 0.10 },
  lamp_y = { 0.88, 1.02 }, grille_y = { 0.55, 0.88 }, tail_y = { 0.85, 1.05 },
  color = { 0.14, 0.30, 0.20 },
  windows = { side = { edge = 1.5, corner = 1.5 }, windshield = { edge = 1.2, corner = 1.0 }, back = { edge = 2, corner = 2 } },
  post = function(B, ctx) kit.tub(B, ctx, -2.70, -0.74, 0.48, "bed") end } end

-- THE CITY BUS (Glenn likes the classic one: "I do like how the city bus's low poly style looks"): its box, its flat
-- face with the windscreen in it, the long run of side panes between pillars, the destination sign over the
-- windscreen, and the saloon -- the cab, the seat pairs either side of the aisle, the doors, the stanchions -- seen
-- through clear glass.
S.bus = function()
  local L = 11.40
  local half = L * 0.5
  local pillars = {}
  for z = half - 1.55, -half + 0.9, -1.30 do pillars[#pillars + 1] = z end
  return kit.profile{
    name = "bus", L = L, W = 2.55, H = 3.20, clear = 0.30, r = 0.50, fo = 2.60, ro = 3.10, wheel_w = 0.30,
    glass = { cowl = half + 0.2, a_top = half + 0.1, c_top = -half - 0.1, deck = -half - 0.2,
              a_side = half - 0.30, c_side = -half + 0.45, pillars = pillars, pillar_half = 0.06 },
    belt = { { -1, 1.05 }, { 1, 1.05 } }, roof_drop = { 0.0, 0.0 }, roof_arch = 0.02, roof_w = { 0.92, 0.92 },
    glass_w = 0.98, taper = { 0.02, 0.02, 0.25 }, tuck = 0.04, arch_gap = 0.06, step = 0.5,
    radii = { bottom = 0.04, side = 0.05, shoulder = 0.04, glass = 0.03, roof = 0.14 },
    lamp_y = { 0.48, 0.62 }, tail_y = { 0.55, 0.85 }, grille = false, cap_crease = 2.0,
    lens = { head_x = 0.72, head_w = 0.28, tail_x = 0.80, tail_w = 0.22 },
    front_window = { 0.95, 2.85 }, rear_window = { 1.70, 2.85 },
    windows = { side = { edge = 2.5, corner = 3, gasket = 0.03 }, windshield = { edge = 2.5, corner = 3, gasket = 0.04 },
                back = { edge = 2.5, corner = 3 } },
    interior = false, truck_seating = true,
    -- TINTED saloon glass (Glenn, 2026-11-08: "tint the bus windows a bit darker ... you can see straight through"):
    -- ~60% of the view through, against a car's ~90% (mesh.frag's glass filter: 1 - 0.4 x opacity)
    glass_opacity = 0.95,
    saloon = { floor_y = 0.36, seat_color = { 0.12, 0.18, 0.42 }, trim_color = { 0.55, 0.55, 0.52 } },
    sign = { 0, 2.98, half + 0.03 },
    -- (Glenn, 2026-11-06: "an exterior facing display that shows it and an interior facing display that shows the
    -- stop that you're heading towards next"): over the back window, in the kerb-side pane behind the front door
    -- (x > 0, the driver's left: the city drives on the left), and hung from the ceiling behind the cab
    signs = { { "dest_sign_rear", { 0, 2.98, -half - 0.03 } },
              { "dest_sign_side", { 1.17, 2.55, half - 3.5 } },
              { "stop_display", { 0, 2.78, half - 1.05 } } },
    color = { 0.86, 0.62, 0.08 },
    -- the housings behind the next-stop board and the side one (each board is lit both ways; its back would read
    -- mirrored through the windscreen, or from the saloon)
    extras = function(car)
      car.polys[#car.polys + 1] = kit.tilted_box({ 1.08, 0.26, 0.06 }, { 0, 2.78, half - 1.05 + 0.036 }, 0, "dash")
      car.polys[#car.polys + 1] = kit.tilted_box({ 0.06, 0.26, 1.08 }, { 1.17 - 0.036, 2.55, half - 3.5 }, 0, "dash")
      -- ...and behind the front and rear boards (Glenn: "the exterior facing sign is visible backwards from the
      -- inside"): a backing between each board and the glass
      car.polys[#car.polys + 1] = kit.tilted_box({ 2.06, 0.24, 0.02 }, { 0, 2.98, half + 0.015 }, 0, "dash")
      car.polys[#car.polys + 1] = kit.tilted_box({ 2.06, 0.24, 0.02 }, { 0, 2.98, -half - 0.015 }, 0, "dash")
    end,
  } end

-- THE STANDING-ROOM BUS (Glenn, 2026-11-06: "one where it's all seats and one where they're standing room similar to
-- what you have done for the local train"): the same bus, benches along the walls and the aisle to stand in
S.bus_standing = function()
  local P = S.bus()
  P.saloon.layout = "standing"
  return P
end

S.step_van = function() return kit.profile{
  name = "step_van", cabin_back = 1.25, rear_seat = false, truck_seating = true, cargo = true, hip_back = 0.95, L = 6.30, W = 2.30, H = 2.85, clear = 0.30, r = 0.42, fo = 0.85, ro = 1.35,
  glass = { cowl = 2.70, a_top = 2.45, c_top = -3.12, deck = -3.14, a_side = 2.45, c_side = 1.55, pillars = {} },
  belt = { { -1, 1.30 }, { -0.97, 1.40 }, { 0.6, 1.40 }, { 0.85, 1.38 }, { 1, 1.25 } },
  roof_drop = { 0.02, 0.02 }, roof_arch = 0.0, ws_exp = 1.0, bl_exp = 1.0, roof_w = { 0.95, 0.95 }, glass_w = 0.985,
  taper = { 0.04, 0.01, 0.25 }, tuck = 0.05, arch_gap = 0.06,
  radii = { bottom = 0.04, side = 0.05, shoulder = 0.03, glass = 0.02, roof = 0.08 },
  lamp_y = { 1.02, 1.18 }, grille_y = { 0.55, 1.0 }, tail_y = { 0.9, 1.2 },
  cap_crease = 1.5, color = { 0.36, 0.22, 0.10 }, grille = false,
  windows = { side = { edge = 2.5, corner = 3 }, windshield = { edge = 2.5, corner = 2.5 }, back = { edge = 2.5, corner = 3 } },
  extras = function(car)   -- a flat van's grille is a panel on its nose, not a recess
    car.polys[#car.polys + 1] = kit.box_part({ 1.30, 0.42, 0.05 }, { 0, 0.78, 3.15 + 0.01 }, 2.5, "grille")
  end } end

-- the cab of a truck whose body is a separate part (small box truck, semi tractor)
local function truck_cab(o)
  return kit.profile{
    name = o.name, L = o.L, W = o.W, H = o.H, clear = o.clear, r = o.r, fo = o.fo, ro = o.ro, axles = o.axles,
    glass = o.glass, belt = o.belt, roof_drop = { 0.03, 0.03 }, roof_arch = 0.01, ws_exp = 0.9, bl_exp = 1.0,
    roof_w = { 0.90, 0.90 }, glass_w = 0.97, taper = { 0.10, 0.02, 0.35 }, tuck = 0.06, arch_gap = 0.08,
    radii = { bottom = 0.05, side = 0.12, shoulder = 0.06, glass = 0.03, roof = 0.12 },
    lamp_y = o.lamp_y, grille_y = o.grille_y, tail_y = { 9, 9 }, cap_crease = 1.0, color = o.color,
    truck_seating = true, rear_seat = false, hip_back = 0.95,
    windows = { side = { edge = 2.5, corner = 3 }, windshield = { edge = 2, corner = 2.5 }, back = { edge = 2.5, corner = 3 } },
    extras = o.extras }
end

S.small_truck = function()
  local boxL, boxH = 4.2, 2.3
  return truck_cab{
    name = "small_truck", L = 2.3, W = 2.10, H = 2.55, clear = 0.35, r = 0.42, fo = 0.55, ro = 0.0,
    axles = { -3.7, 0.60 },
    glass = { cowl = 1.10, a_top = 0.72, c_top = -1.05, deck = -1.12, a_side = 0.70, c_side = -0.30, pillars = {} },
    belt = { { -1, 1.45 }, { 0.3, 1.45 }, { 0.8, 1.35 }, { 1, 1.15 } },
    lamp_y = { 0.75, 0.92 }, grille_y = { 0.50, 1.10 }, color = { 0.90, 0.90, 0.88 },
    extras = function(car)
      local boxBack = -1.15 - boxL - 0.1
      car.polys[#car.polys + 1] = kit.box_part({ 2.25, boxH, boxL }, { 0, 0.95 + boxH * 0.5, -1.15 - boxL * 0.5 - 0.1 }, 1.0, "box")
      -- tail lamps on the box's rear sill
      car.markers = car.markers or {}
      for _, sx in ipairs({ 1, -1 }) do
        car.polys[#car.polys + 1] = kit.box_part({ 0.22, 0.14, 0.05 }, { sx * 0.90, 1.05, boxBack + 0.005 }, 2.5, "lamp_red")
        car.markers[#car.markers + 1] = { name = sx > 0 and "taillight_l" or "taillight_r", pos = { sx * 0.90, 1.05, boxBack + 0.01 } }
      end
      car.polys[#car.polys + 1] = kit.box_part({ 1.0, 0.25, boxL + 1.2 }, { 0, 0.72, -1.15 - boxL * 0.5 + 0.4 }, 1.0, "trim")
    end }
end

-- THE FIRE ENGINE (Glenn, 2026-10-13: "a fire truck should be an actual truck"): a pumper on a custom chassis,
-- ~9.4 x 2.5 x 3.3 m (references: a US Type 1 engine, ~9-10 m long, 2.5 m wide, a 2.9-3.1 m crew cab). A tall crew
-- cab over the front axle; behind it the red body of equipment COMPARTMENTS, each shut by a chrome roller door, a
-- white stripe down the side; a ladder racked on top; a red light bar on the cab's roof; dual rear wheels.
S.fire_engine = function()
  local bodyL, bodyH, bodyY = 5.85, 2.05, 0.95      -- the body: length, height, its floor above the road
  local zB0 = -1.55                                 -- the body's front, just behind the cab
  local zB1 = zB0 - bodyL                           -- ...and its back
  local zR = -4.85                                  -- the rear axle (duals)
  local P = truck_cab{
    name = "fire_engine", L = 3.1, W = 2.48, H = 3.05, clear = 0.40, r = 0.50, fo = 0.75, ro = 0.0,
    axles = { zR, 0.80 },
    glass = { cowl = 1.45, a_top = 1.05, c_top = -1.40, deck = -1.47, a_side = 1.00, c_side = -1.20, pillars = { 0.05 } },
    belt = { { -1, 1.80 }, { 0.3, 1.80 }, { 0.8, 1.62 }, { 1, 1.38 } },
    lamp_y = { 0.82, 1.00 }, grille_y = { 0.55, 1.25 }, color = { 0.70, 0.05, 0.05 },
    extras = function(car)
      local add = function(x) car.polys[#car.polys + 1] = x end
      local zc = (zB0 + zB1) * 0.5
      add(kit.box_part({ 2.46, bodyH, bodyL }, { 0, bodyY + bodyH * 0.5, zc }, 1.0, "body"))
      -- the COMPARTMENTS: three a side, each a chrome roller door, the stripe below them
      for _, sx in ipairs({ 1, -1 }) do
        for i = 0, 2 do
          local z = zB0 - 0.25 - 1.7 * i - 0.75
          if i == 1 then z = z - 0.25 end            -- (the middle one stands clear of the rear wheels)
          add(kit.box_part({ 0.03, 1.30, 1.45 }, { sx * 1.235, bodyY + 1.25, z }, 3, "chrome"))
        end
        add(kit.box_part({ 0.03, 0.14, bodyL - 0.1 }, { sx * 1.236, bodyY + 0.40, zc }, 3, "box"))   -- the stripe
        add(kit.box_part({ 0.03, 0.14, 2.6 }, { sx * 1.245, 1.25, 0.0 }, 3, "box"))                   -- ...on the cab
        add(kit.box_part({ 0.50, 0.55, 0.02 }, { sx * 0.95, 0.58, zR - 0.70 }, 3, "trim"))            -- mudflap
        add(kit.box_part({ 0.22, 0.05, 0.45 }, { sx * 1.12, 0.62, 0.15 }, 3, "chrome"))               -- cab step
      end
      -- the LADDER racked on the body's roof: two rails and their rungs, forward over the cab's back
      local lz0, lz1 = zB1 + 0.2, -0.3
      for _, sx in ipairs({ 1, -1 }) do
        add(kit.box_part({ 0.06, 0.10, lz1 - lz0 }, { sx * 0.42, bodyY + bodyH + 0.16, (lz0 + lz1) * 0.5 }, 3, "chrome"))
        add(kit.box_part({ 0.08, 0.12, 0.08 }, { sx * 0.42, bodyY + bodyH + 0.06, lz0 + 0.6 }, 3, "chassis"))   -- its brackets
        add(kit.box_part({ 0.08, 0.12, 0.08 }, { sx * 0.42, bodyY + bodyH + 0.06, lz1 - 1.6 }, 3, "chassis"))
      end
      local n = math.floor((lz1 - lz0) / 0.36)
      for i = 1, n - 1 do
        add(kit.box_part({ 0.80, 0.04, 0.04 }, { 0, bodyY + bodyH + 0.16, lz0 + i * (lz1 - lz0) / n }, 3, "chrome"))
      end
      -- the LIGHT BAR on the cab roof, the front bumper and the pump panel's gauges behind the cab
      add(kit.box_part({ 1.70, 0.13, 0.30 }, { 0, 3.10, 0.75 }, 2.5, "beacon"))   -- (not a tail lamp: unlit for now)
      add(kit.box_part({ 2.44, 0.32, 0.22 }, { 0, 0.62, 1.55 + 0.11 }, 3, "chrome"))
      -- the rear: tail lamps on the body's back, the chassis rails under it
      car.markers = car.markers or {}
      for _, sx in ipairs({ 1, -1 }) do
        add(kit.box_part({ 0.22, 0.16, 0.05 }, { sx * 0.95, bodyY + 0.30, zB1 - 0.005 }, 2.5, "lamp_red"))
        car.markers[#car.markers + 1] = { name = sx > 0 and "taillight_l" or "taillight_r", pos = { sx * 0.95, bodyY + 0.30, zB1 - 0.01 } }
        add(kit.box_part({ 0.10, 0.26, bodyL + 0.6 }, { sx * 0.45, 0.80, zc + 0.3 }, 3, "chassis"))
      end
      add(kit.box_part({ 2.30, 0.14, 0.12 }, { 0, 0.62, zB1 + 0.10 }, 3, "chrome"))   -- rear step
      -- the LADDER UP THE BACK (the LadderSystem's: you climb it to the top, engine/ladder.h): two rails off the
      -- body's back on stand-offs, a rung every 0.3 m, from the step to over the roof
      local top = bodyY + bodyH + 0.35
      for _, sx in ipairs({ 1, -1 }) do
        add(kit.box_part({ 0.05, top - 0.55, 0.05 }, { sx * 0.22, 0.55 + (top - 0.55) * 0.5, zB1 - 0.10 }, 3, "chrome"))
        add(kit.box_part({ 0.04, 0.04, 0.10 }, { sx * 0.22, bodyY + 0.6, zB1 - 0.05 }, 3, "chrome"))
        add(kit.box_part({ 0.04, 0.04, 0.10 }, { sx * 0.22, bodyY + bodyH - 0.2, zB1 - 0.05 }, 3, "chrome"))
      end
      for y = 0.85, top - 0.1, 0.3 do
        add(kit.box_part({ 0.44, 0.03, 0.03 }, { 0, y, zB1 - 0.10 }, 3, "chrome"))
      end
      car.duals = { [zR] = true }
    end }
  P.wheel_w = 0.30
  P.track_half = 0.98
  return P
end

-- THE SEMI (Class 8 conventional sleeper; references: ~4.1 m tall, 2.6 m wide, a 53 ft / 16.15 m trailer,
-- fifth wheel ~1.2 m high, tandem drive axles on duals, fuel tanks under the cab, stacks behind it).
-- The tractor body is a loft from the front bumper (z = +2.2) to the back of the sleeper (z = -2.2); the
-- chassis runs on behind it to the drive axles and the fifth wheel. `trailer` = "box" | "tanker".
local function semi(trailer)
  local L, W = 4.4, 2.50
  local r = 0.52
  local zF = 1.05                        -- front axle (body space)
  local zD1, zD2 = -3.35, -4.65          -- tandem drive axles
  local frameEnd = -5.35
  local fifthZ = (zD1 + zD2) * 0.5 + 0.3
  local P = kit.profile{
    name = "semi", panels = false, L = L, W = W, H = 3.95,   -- (its doors wait on the articulated rig, #189)
    clear = 0.45, r = r, fo = 2.2 - zF, ro = 0.0, axles = { zF },
    glass = { cowl = 0.05, a_top = -0.40, c_top = -3.0, deck = -3.1, a_side = -0.45, c_side = -1.25, pillars = {} },
    belt = { { -1, 1.95 }, { -0.1, 1.95 }, { 0.02, 1.92 }, { 0.3, 1.78 }, { 0.9, 1.62 }, { 1, 1.40 } },
    roof_keys = { { -2.2, 3.90 }, { -1.3, 3.92 }, { -0.95, 3.35 }, { -0.60, 2.95 }, { -0.40, 2.92 } },
    roof_drop = { 0.02, 0.02 }, ws_exp = 1.0, roof_w = { 0.92, 0.88 }, glass_w = 0.97,
    taper = { 0.12, 0.02, 0.6 }, tuck = 0.05, arch_gap = 0.10,
    radii = { bottom = 0.03, side = 0.10, shoulder = 0.06, glass = 0.03, roof = 0.12 },
    lamp_y = { 1.05, 1.22 }, grille_y = { 0.75, 1.62 }, grille_w = 0.72, tail_y = { 9, 9 },
    cap_crease = 2.0, color = { 0.55, 0.06, 0.06 }, truck_seating = true, rear_seat = false, hip_back = 1.0,
    cabin_back = -1.4,
    windows = { side = { edge = 3, corner = 3 }, windshield = { edge = 3, corner = 2.5 }, back = { edge = 3, corner = 3 } },
    extras = function(car)
      local add = function(x) car.polys[#car.polys + 1] = x end
      -- CHASSIS: two frame rails from under the cab to the tail, a rear crossmember and bumper
      for _, sx in ipairs({ 1, -1 }) do
        add(kit.box_part({ 0.10, 0.28, 2.0 - frameEnd }, { sx * 0.45, 0.95, (2.0 + frameEnd) * 0.5 }, 3, "chassis"))
      end
      add(kit.box_part({ 1.10, 0.20, 0.12 }, { 0, 0.90, frameEnd + 0.06 }, 3, "chassis"))
      -- FIFTH WHEEL: a tilted plate over the drive axles, on its mounting
      add(kit.box_part({ 0.95, 0.10, 0.95 }, { 0, 1.18, fifthZ }, 3, "chassis"))
      add(kit.box_part({ 1.10, 0.12, 0.40 }, { 0, 1.08, fifthZ }, 3, "chassis"))
      -- DECK PLATE behind the sleeper and the steps' tanks: two cylindrical fuel tanks under the doors
      add(kit.box_part({ 1.40, 0.04, 0.55 }, { 0, 1.12, -2.5 }, 3, "chrome"))
      for _, sx in ipairs({ 1, -1 }) do
        add(kit.cylinder_part(0.33, 1.35, 12, { sx * 1.00, 0.72, -1.55 }, "z", "chrome"))
        add(kit.box_part({ 0.26, 0.05, 0.40 }, { sx * 1.18, 0.62, -0.62 }, 3, "chassis"))   -- a cab step
        -- EXHAUST STACKS: up behind the cab's corners, past the roof
        add(kit.cylinder_part(0.075, 2.9, 10, { sx * 1.02, 2.70, -2.30 }, "y", "chrome"))
        -- battery / tool box behind the tank
        add(kit.box_part({ 0.45, 0.45, 0.60 }, { sx * 0.95, 0.80, -2.60 }, 3, "chassis"))
        -- MUDFLAPS behind the rear drive axle, and quarter fenders over the drive wheels
        add(kit.box_part({ 0.62, 0.62, 0.02 }, { sx * 1.02, 0.55, zD2 - 0.62 }, 3, "trim"))
        add(kit.box_part({ 0.66, 0.04, 0.70 }, { sx * 1.02, 1.12, zD1 + 0.35 }, 3, "chassis"))
        add(kit.box_part({ 0.66, 0.04, 0.70 }, { sx * 1.02, 1.12, zD2 - 0.35 }, 3, "chassis"))
      end
      -- a front bumper
      add(kit.box_part({ W - 0.04, 0.34, 0.18 }, { 0, 0.62, 2.2 + 0.02 }, 3, "chrome"))
      car.duals = { [zD1] = true, [zD2] = true }
      car.extra_axles = { zD1, zD2 }
      -- THE TRAILER, hitched over the fifth wheel (drawn straight; articulation is the sim's, phase 5)
      local kingpin = fifthZ
      local trL, trW = 16.15, 2.59
      local tFront = kingpin + 0.90                   -- the kingpin sits 0.9 m back from the trailer's nose
      local tBack = tFront - trL
      local tz = (tFront + tBack) * 0.5
      local floorY = 1.25
      local tA1, tA2 = tBack + 1.70, tBack + 2.95     -- the rear tandem
      if trailer == "tanker" then
        -- a tank on a frame: the shell, domed ends, a walkway on top, the frame beneath
        local tr = 1.05
        local shellL = trL - 0.8
        add(kit.cylinder_part(tr, shellL, 16, { 0, floorY + tr + 0.10, tz }, "z", "tank"))
        add(kit.cylinder_part(tr * 0.85, 0.35, 16, { 0, floorY + tr + 0.10, tz + shellL * 0.5 + 0.12 }, "z", "tank"))
        add(kit.cylinder_part(tr * 0.85, 0.35, 16, { 0, floorY + tr + 0.10, tz - shellL * 0.5 - 0.12 }, "z", "tank"))
        add(kit.box_part({ 0.50, 0.05, shellL * 0.8 }, { 0, floorY + 2 * tr + 0.14, tz }, 3, "chassis"))
        for _, sx in ipairs({ 1, -1 }) do add(kit.box_part({ 0.12, 0.22, trL - 1.0 }, { sx * 0.50, floorY - 0.02, tz }, 3, "chassis")) end
      else
        -- a 53 ft box: the body, a floor frame and bottom rails, rear doors, corner posts
        local H = 4.11 - floorY
        add(kit.box_part({ trW, H, trL }, { 0, floorY + H * 0.5, tz }, 3, "trailer"))
        for _, sx in ipairs({ 1, -1 }) do
          add(kit.box_part({ 0.06, 0.16, trL }, { sx * (trW * 0.5 + 0.01), floorY + 0.06, tz }, 3, "chassis"))
          add(kit.box_part({ 0.08, H, 0.08 }, { sx * (trW * 0.5 - 0.02), floorY + H * 0.5, tBack + 0.02 }, 3, "chassis"))
          add(kit.box_part({ trW * 0.5 - 0.10, H - 0.30, 0.02 }, { sx * trW * 0.25, floorY + H * 0.5, tBack - 0.01 }, 3, "door"))
        end
        add(kit.box_part({ trW - 0.2, 0.10, trL - 0.4 }, { 0, floorY - 0.07, tz }, 3, "chassis"))
      end
      -- LANDING GEAR (two legs and a crank) ahead of the trailer's middle, and the rear bogie's rails
      for _, sx in ipairs({ 1, -1 }) do
        add(kit.box_part({ 0.10, floorY - 0.10, 0.10 }, { sx * 0.60, (floorY - 0.10) * 0.5 + 0.08, tFront - 3.5 }, 3, "chassis"))
        add(kit.box_part({ 0.24, 0.05, 0.24 }, { sx * 0.60, 0.06, tFront - 3.5 }, 3, "chassis"))
        add(kit.box_part({ 0.12, 0.22, 3.2 }, { sx * 0.48, floorY - 0.24, (tA1 + tA2) * 0.5 }, 3, "chassis"))
        add(kit.box_part({ 0.62, 0.62, 0.02 }, { sx * 1.02, 0.55, tA1 - 0.62 }, 3, "trim"))   -- mudflaps
      end
      -- THE TRAILER'S LAMPS (#186; FMVSS 108's set for a trailer over 2 m wide): on the tail, a stop/tail lamp and an
      -- amber turn lamp a side; amber side markers at the front and the middle and red ones at the back, low along
      -- each side; clearance lamps at the top corners (amber ahead, red behind). All lit from the tractor's lamps.
      car.markers = car.markers or {}
      local topY = trailer == "tanker" and floorY + 0.25 or 4.11 - 0.10
      for _, sx in ipairs({ 1, -1 }) do
        local side = sx * (trW * 0.5 + 0.015)
        add(kit.box_part({ 0.24, 0.14, 0.04 }, { sx * 0.95, 1.05, tBack - 0.02 }, 2.5, "lamp_red"))
        add(kit.box_part({ 0.14, 0.14, 0.04 }, { sx * 0.62, 1.05, tBack - 0.02 }, 2.5, "lamp_amber"))
        car.markers[#car.markers + 1] = { name = sx > 0 and "taillight_l" or "taillight_r", pos = { sx * 0.95, 1.05, tBack - 0.04 } }
        for _, z in ipairs({ tFront - 0.30, tz }) do
          add(kit.box_part({ 0.03, 0.06, 0.12 }, { side, floorY + 0.06, z }, 2.5, "lamp_marker"))
        end
        add(kit.box_part({ 0.03, 0.06, 0.12 }, { side, floorY + 0.06, tBack + 0.30 }, 2.5, "lamp_red"))
        if trailer ~= "tanker" then
          add(kit.box_part({ 0.10, 0.06, 0.03 }, { sx * (trW * 0.5 - 0.08), topY, tFront + 0.015 }, 2.5, "lamp_marker"))
          add(kit.box_part({ 0.10, 0.06, 0.03 }, { sx * (trW * 0.5 - 0.08), topY, tBack - 0.015 }, 2.5, "lamp_red"))
        end
      end
      -- the under-ride (ICC) bar at the tail
      add(kit.box_part({ trW - 0.3, 0.12, 0.12 }, { 0, 0.55, tBack + 0.25 }, 3, "chassis"))
      for _, sx in ipairs({ 1, -1 }) do add(kit.box_part({ 0.08, 0.60, 0.08 }, { sx * 0.8, 0.85, tBack + 0.25 }, 3, "chassis")) end
      car.trailer_axles = { tA2, tA1 }
      car.duals[tA1] = true
      car.duals[tA2] = true
    end }
  P.wheel_w = 0.28
  P.track_half = 1.02                 -- wheel centres from the centreline, whatever the body width there
  return P
end
S.semi = function() return semi("box") end
S.semi_tanker = function() return semi("tanker") end

-- DETAIL AFTER SUBDIVISION: the gasket round each window (a flat rubber band at body level), the glass
-- pushed in behind it (a dark reveal), and the grille set into the nose. Added to the SMOOTH mesh, so no
-- later smoothing can pull these centimetre features out of shape -- they stay exactly as built.
function kit.detail(S, P, smooth_body)
  local W = P.windows or {}
  local function setIn(group, spec)
    local sel = S:select{ group = group }
    if #sel == 0 then return end
    spec = spec or {}
    local before = S:face_count()
    S:inset_region(sel, spec.gasket or 0.016)
    local band = {}
    for f = before, S:face_count() - 1 do band[#band + 1] = f end
    S:assign(band, { mat = spec.mat or "gasket", group = group .. "_gasket" })
    local before2 = S:face_count()
    S:extrude(sel, -(spec.depth or 0.012))
    local walls = {}
    for f = before2, S:face_count() - 1 do walls[#walls + 1] = f end
    S:assign(walls, { mat = "trim", group = group .. "_reveal" })
  end
  setIn("win_front", W.windshield)
  setIn("win_back", W.back)
  setIn("win_side_r", W.side)
  setIn("win_side_l", W.side)
  setIn("win_rear", W.back)
  -- THE SHUT LINES: round every door, the hood and the trunk a dark line `P.fit.shut` wide, just inside its own edge
  if smooth_body and P.fit and P.fit.shut then
    for _, name in ipairs(S:panels()) do
      if name ~= "body" then
        local sel = S:select{ panel = name }
        local before = S:face_count()
        S:inset_region(sel, P.fit.shut)
        local line = {}
        for f = before, S:face_count() - 1 do line[#line + 1] = f end
        S:assign(line, { mat = "gasket", panel = name })
      end
    end
  end
  return S
end

-- THE INTERIOR (ADR-0140, furnished with vehicle_parts.lua since ADR-0762), in the body's ground space:
--   liner   the body's own sheet metal round the cabin (roof, pillars, door panels) copied 4 cm inward and
--           flipped to face in (poly:extract) -- through clear glass you see a lined cabin, not the far
--           side of an empty shell
--   the floor, two front seats, a back bench where there is room (P.rear_seat ~= false), the dashboard, the steering
--   wheel, a console, the door cards, the mirror and sun visors under the roof
-- Seats from real proportions: the front hip point ~1.15 m behind the windshield's foot, ~0.27 m above
-- the floor (higher and more upright in a truck). Returns the polys, the driver's hip point, the back bench's
-- (nil when there is none), the furniture: a list of { mat, mesh, panel }, and where a saloon's trunk begins.
function kit.interior(P, S, fine)
  local fit = fine and FIT.fine or FIT.street
  local G = P.glass or {}
  local W = P.width
  local truck = P.truck_seating or false
  local zFront = G.cowl
  local zBack = P.cabin_back or math.max(G.deck, (G.c_side or G.deck) - 0.25)
  local hipZ = zFront - (P.hip_back or 1.15)
  local floorY = P.bottom(hipZ) + 0.12
  local hipY = floorY + (truck and 0.36 or 0.27)
  local polys, things = {}, {}
  local function add(x) polys[#polys + 1] = x end
  local function put(list, at, panel)
    for _, p in ipairs(list) do things[#things + 1] = { mat = p.mat, mesh = mesh.translate(p.mesh, at), panel = panel or "body" } end
  end
  -- A CARGO body (P.cargo, the step van -- Glenn: "the delivery van has no surface on the inside"): the box
  -- behind the cab is part of the same shell, seen through the cab and the rear window, so the liner runs to
  -- the tail, the floor with it, and a bulkhead stands behind the seats.
  local zLine = P.cargo and (G.deck or zBack) - 0.2 or zBack
  -- the liner: painted faces round the cabin, above the floor
  if not P.open_top then
    -- (a door is a solid panel 6 cm thick once it can open -- kit.build -- so its lining stands inside that)
    local isDoor = {}
    for _, name in ipairs(S:panels()) do
      if name:sub(1, 5) == "door_" then for _, f in ipairs(S:select{ panel = name }) do isDoor[f] = true end end
    end
    local fixed, doors = {}, {}
    for _, f in ipairs(S:select{ mat = "body", where = function(c)
      return c[3] < zFront and c[3] > zLine and c[2] > floorY - 0.02 end }) do
      local to = isDoor[f] and doors or fixed
      to[#to + 1] = f
    end
    -- (the body's own side of a shut line is as thick below the glass)
    local low, high = {}, {}
    for _, f in ipairs(fixed) do low[f] = true end
    for _, f in ipairs(S:select{ where = function(c) return c[2] > P.belt(c[3]) end }) do if low[f] then low[f] = nil; high[#high + 1] = f end end
    local side = {}
    for _, f in ipairs(fixed) do if low[f] then side[#side + 1] = f end end
    for _, part in ipairs({ { high, -0.04 }, { side, -0.066 }, { doors, -0.066 } }) do
      if #part[1] > 0 then
        local L = S:extract(part[1], part[2], true)
        L:assign(L:select{}, { mat = "liner" })
        add(L)
      end
    end
  end
  -- the floor
  add(kit.box_part({ W - 0.25, 0.04, zFront - zBack - 0.1 }, { 0, floorY, 0.5 * (zFront + zBack) }, 3, "carpet"))
  if P.cargo then
    local zTail = (G.deck or zBack) + 0.15
    local cargoY = P.bottom(0.5 * (zBack + zTail)) + 0.12
    add(kit.box_part({ W - 0.25, 0.04, zBack - zTail }, { 0, cargoY, 0.5 * (zBack + zTail) }, 3, "liner"))
    -- the bulkhead, from the floor to under the roof, just behind the seats
    local roofY = P.roof(zBack) - 0.08
    add(kit.box_part({ W - 0.25, roofY - cargoY, 0.04 }, { 0, 0.5 * (cargoY + roofY), zBack - 0.02 }, 3, "liner"))
  end
  local lean = truck and 8 or 18
  local dx = W * 0.22
  for _, x in ipairs({ -dx, dx }) do put(fit.seat(0.50, lean), { x, hipY, hipZ }) end
  local rearZ = hipZ - 0.85
  local rearHip, trunkWall                              -- (the z of the wall between the cabin and a saloon's trunk)
  if P.rear_seat ~= false and rearZ - 0.35 > zBack then
    put(fit.bench(W * 0.68, lean + 4), { 0, hipY, rearZ })
    rearHip = { 0, hipY, rearZ }
    local plan = kit.panel_plan(P)
    if plan and plan.trunk and plan.trunk.kind == "lid" then
      -- a saloon's trunk is shut off from its cabin: a shelf under the back glass, a wall from it down behind the bench
      local zs, ys = rearZ - 0.36, P.belt(G.deck) - 0.045
      local z1 = G.deck - 0.05
      trunkWall = zs
      if zs - z1 > 0.05 then add(kit.box_part({ W - 0.30, 0.03, zs - z1 }, { 0, ys, 0.5 * (zs + z1) }, 3, "carpet")) end
      add(kit.box_part({ W - 0.30, ys - floorY, 0.03 }, { 0, 0.5 * (ys + floorY), zs }, 3, "carpet"))
      local zt = -P.length * 0.5 + 0.12        -- and the trunk's own floor, for when its lid is up
      add(kit.box_part({ W * 0.62, 0.03, zs - zt }, { 0, P.belt(G.deck) - 0.54, 0.5 * (zs + zt) }, 3, "carpet"))
    end
  end
  local dashY = P.belt(zFront) + 0.02                     -- its top edge
  local dashZ = zFront - 0.45                             -- its face toward the seats
  put(fit.dash(W - 0.28, 0.40, -dx), { 0, dashY, dashZ })
  -- the bulkhead before the feet, up behind the dash
  add(kit.box_part({ W - 0.22, dashY - 0.02 - floorY, 0.04 }, { 0, 0.5 * (dashY - 0.02 + floorY), zFront - 0.06 }, 3, "carpet"))
  local consoleY = floorY + 0.27
  put(fit.console(dashZ + 0.10 - (hipZ - 0.16), consoleY - floorY), { 0, consoleY, dashZ + 0.10 })
  -- the wheel, leaned back from upright (a truck's lies flatter)
  -- (as far on as a driver's bent arms reach: a hip-to-rim 0.40 m)
  local wc = { -dx, hipY + (truck and 0.45 or 0.38), hipZ + 0.40 }
  put(fit.each(fit.steering(), function(m) return mesh.rotate_x(m, math.rad(truck and 60 or 25)) end), wc)
  -- the pedals
  for _, x in ipairs(fine and { -0.12, 0.0, 0.11 } or {}) do
    put({ { mat = "metal_in", mesh = mesh.rotate_x(mesh.rounded_box({ 0.055, 0.085, 0.012 }, 0.004), 0.5) } },
        { -dx + x, floorY + 0.13, dashZ + 0.20 })
  end
  if not P.open_top then
    -- a card on each door, riding it
    for _, d in ipairs((kit.panel_plan(P) or {}).doors or {}) do
      local z0, z1 = backOf(d) + 0.06, math.min(d.hi_low, d.hi_up) - 0.06
      if z1 - z0 > 0.4 then
        local zm = 0.5 * (z0 + z1)
        local y = P.belt(zm) - 0.20
        for _, sx in ipairs({ 1, -1 }) do
          local list = fit.door_card(z1 - z0)
          local hit = S:raycast({ sx * 3, y, zm }, { -sx, 0, 0 })
          if hit then
            put(sx > 0 and list or fit.mirrored(list), { hit[1] - sx * 0.074, y, zm }, "door_" .. d.name .. (sx > 0 and "_l" or "_r"))
          end
        end
      end
    end
    -- the mirror on its stalk and the sun visors, under the roof's front edge
    local roofY = P.roof(G.a_top) - 0.07
    put({ { mat = "dash", mesh = mesh.rounded_box({ 0.235, 0.065, 0.030 }, 0.014) },
          { mat = "metal_in", mesh = mesh.translate(mesh.box({ 0.215, 0.048, 0.004 }), { 0, 0, -0.0155 }) },
          { mat = "dash", mesh = mesh.translate(mesh.rotate_x(mesh.cylinder(0.007, 0.08, 8), -0.5), { 0, 0.045, 0.030 }) } },
        { 0, roofY - 0.055, G.a_top + 0.10 })
    for _, x in ipairs({ -dx, dx }) do
      put({ { mat = "liner", mesh = mesh.rotate_x(mesh.rounded_box({ 0.38, 0.018, 0.16 }, 0.007), 0.10) } }, { x, roofY + 0.005, G.a_top - 0.04 })
    end
  end
  -- WHERE ITS DRIVER'S HANDS GO, and the room over the hip for the rest of them (engine/player/seat_geometry.h): the
  -- wheel's own rim, the liner over the head
  local seatPlan = { grip = { 0.183, wc[2] - hipY, wc[3] - hipZ },
                     headroom = not P.open_top and P.roof(hipZ - 0.15) - 0.05 - hipY or nil }
  return polys, { -dx, hipY, hipZ }, rearHip, things, trunkWall, seatPlan
end

-- The body cage (the unsubdivided poly) and its finished form (subdivided + detailed), for inspection
-- and tests.
function kit.poly(P, level)
  local B = kit.body(P)
  return B, kit.detail(B:subdivide(level or 0), P, (level or 0) > 0)
end

-- The whole car at `level` subdivisions, as { parts = { [mat] = Mesh }, wheels = {...}, size = {W,H,L} }
-- in body-centre space (origin at the middle of the bounding box, the ground at y = -H/2).
function kit.build(P, level, opts)
  opts = opts or {}
  local B = kit.body(P)
  level = level or P.level or 0
  local S = kit.detail(level > 0 and B:subdivide(level) or B:copy(), P, level > 0)
  local lo, hi = S:bounds()
  -- extras (boxes, trailer, sign) join before the centring, in ground space
  local car = { polys = {}, height = hi[2], coarse = opts.coarse, fine = opts.fine }
  kit.lamps(P, car, S)
  local fittings = kit.fit(P, car, S, opts.coarse, opts.fine)
  local cabinPolys, hip, rearHip, furniture, wall, seatPlan = {}, nil, nil, {}, nil, nil
  if P.interior ~= false then
    cabinPolys, hip, rearHip, furniture, wall, seatPlan = kit.interior(P, S, opts.fine)
  end
  -- A BUS's SALOON (P.saloon, the cabin furniture's bus layout, mesh.cabin_interior): the hollow from just behind the
  -- face to just ahead of the tail, its riders' seats and the doors they step off from
  local saloon = nil
  if P.saloon then
    local half = P.length * 0.5
    local sp = P.saloon
    saloon = mesh.cabin_interior{ front_z = half - (sp.front or 0.35), rear_z = -half + (sp.rear or 0.30),
                                  half_width = P.width * 0.5 - (sp.wall or 0.10), floor_y = sp.floor_y,
                                  roof_y = P.height - (sp.roof or 0.18), rows = 0, seat_pitch = sp.pitch or 0.80,
                                  hip_height = sp.hip or 0.45, seat_color = sp.seat_color, trim_color = sp.trim_color,
                                  standing = sp.layout == "standing" }
  end
  -- A BUS's INSIDE (Glenn: "I am able to see inside of it and right out through the roof"): its painted shell, offset
  -- in and turned to face the saloon, as a car's headliner and door cards are -- the shell is one-sided, and from in
  -- the saloon (or a camera that clips in) the roof and walls were not there
  if saloon then
    local floorY = P.saloon.floor_y or 0.36
    local sel = S:select{ mat = "body", where = function(c) return c[2] > floorY + 0.05 end }
    if #sel > 0 then
      local Lnr = S:extract(sel, -0.05, true)
      Lnr:assign(Lnr:select{}, { mat = "liner" })
      car.polys[#car.polys + 1] = Lnr
    end
  end
  if P.extras then P.extras(car) end
  for _, x in ipairs(car.polys) do S:append(x) end
  lo, hi = S:bounds()
  local cy = 0.5 * hi[2]                 -- ground (0) to the top
  local cz = 0.5 * (lo[3] + hi[3])
  S:translate{ 0, -cy, -cz }
  -- FACETED (Glenn: "I do like how the city bus's low poly style looks"): at level 0 every facet is flat
  -- shaded; a subdivided body smooths within 40 degrees. opts.autosmooth (degrees) overrides: a level-0 build drawn
  -- as a rounded car's middle level of detail wants the smooth shading without the subdivision
  local smoothing = opts.autosmooth or (level > 0 and 40 or 8)
  local parts, panels = nil, nil
  if opts.panels then
    -- THE MOVING PANELS (ADR-0352), each its own meshes and its hinge; the body is what is left. Glenn: "some doors
    -- and hoods seem one sided and have no thickness" -- each panel's skin gets its back and its edges (painted, as a
    -- real door's shut face is), and the body round each opening its jamb, so an open door shows two solid edges.
    local names, sels, glassy = {}, {}, {}
    for _, f in ipairs(S:select{ mat = "glass" }) do glassy[f] = true end
    local bodyFace = {}
    for _, f in ipairs(S:select{ panel = "body" }) do bodyFace[f] = true end
    local function solid(sel) local out = {} for _, f in ipairs(sel) do if not glassy[f] then out[#out + 1] = f end end return out end
    for _, name in ipairs(S:panels()) do
      if name ~= "body" then names[#names + 1] = name; sels[name] = S:select{ panel = name } end
    end
    -- The body's side of an opening: the ring of body faces round the panel, given a back, and a wall ONLY along the
    -- panel (the fourth argument). A wall round the whole ring put a second one inside the body along the ring's far
    -- side, sharing its edge with two skin faces. A face in two panels' rings (the pillar between two doors) is
    -- thickened once, by the first, and walled along EVERY panel it meets (so `against` is all the panels' faces).
    local bounds, thick, jambed, anyPanel = {}, {}, {}, {}
    for _, name in ipairs(names) do for _, f in ipairs(sels[name]) do anyPanel[#anyPanel + 1] = f end end
    for _, name in ipairs(names) do
      local lo2, hi2 = S:bounds(sels[name])
      bounds[name] = { lo2, hi2 }
      local t = name:sub(1, 5) == "door_" and 0.06 or 0.035
      local skin = solid(sels[name])
      local jamb = {}
      for _, f in ipairs(S:ring(sels[name])) do
        if bodyFace[f] and not glassy[f] and not jambed[f] then jamb[#jamb + 1] = f; jambed[f] = true end
      end
      thick[#thick + 1] = { skin, t }
      thick[#thick + 1] = { jamb, t, anyPanel }
    end
    for _, th in ipairs(thick) do
      if #th[1] > 0 then
        local T = S:solidify(th[1], th[2], "body", th[3])
        -- (round the windows the inside of the frame is black, not paint: from the seats it is what one sees)
        if P.fit and not P.open_top then
          T:assign(T:select{ where = function(c)
            local z = c[3] + cz
            return z < P.glass.cowl and z > P.glass.deck and c[2] + cy > P.belt(z) - 0.05 end }, { mat = "trim" })
        end
        S:append(T)
      end
    end
    parts = S:to_parts{ autosmooth = smoothing, panel = "body" }
    panels = {}
    for _, name in ipairs(names) do
      local lo2, hi2 = bounds[name][1], bounds[name][2]
      panels[name] = { parts = S:to_parts{ autosmooth = smoothing, panel = name }, hinge = kit.hinge(name, lo2, hi2),
                       lo = lo2, hi = hi2 }
    end
  else
    parts = S:to_parts{ autosmooth = smoothing }
  end
  local cabin = nil
  if #cabinPolys > 0 then
    local I = cabinPolys[1]
    for i = 2, #cabinPolys do I:append(cabinPolys[i]) end
    I:translate{ 0, -cy, -cz }
    -- a door's card (the liner cast off its own panel) rides the door
    cabin = I:to_parts{ autosmooth = 8, panel = panels and "body" or nil }
    for name, pn in pairs(panels or {}) do pn.cabin = I:to_parts{ autosmooth = 8, panel = name } end
    -- The lining is the body's own faces offset in, as fine as the paint outside and matte cloth: it needs no more
    -- than its shape. (Never the paint: a simplified skin's reflections break up, car_rig_lab.lua.)
    local function plainer(c)
      if c and c.liner then c.liner = mesh.simplify(c.liner, { ratio = 0.05, max_error = 0.004, crease = 25 }) end
    end
    plainer(cabin)
    for _, pn in pairs(panels or {}) do plainer(pn.cabin) end
  end
  -- the solid pieces join their material's mesh, on the panel each rides
  local function join(list, field)
    local sets = {}
    for _, p in ipairs(list) do
      local host = panels and p.panel and panels[p.panel] or nil
      local into
      if host then
        host[field] = host[field] or {}
        into = host[field]
      elseif field == "parts" then into = parts
      else cabin = cabin or {}; into = cabin end
      sets[into] = sets[into] or {}
      sets[into][p.mat] = sets[into][p.mat] or {}
      local t = sets[into][p.mat]
      t[#t + 1] = mesh.translate(p.mesh, { 0, -cy, -cz })
    end
    for into, byMat in pairs(sets) do
      for mat, meshes in pairs(byMat) do
        if into[mat] then table.insert(meshes, 1, into[mat]) end
        into[mat] = mesh.merge(meshes)
      end
    end
  end
  join(fittings, "parts")
  join(furniture, "cabin")
  -- wheels: round, at the axles, just inside the body sides
  local r = P.wheel_r
  local ww = P.wheel_w
  local wheels = {}
  local axles = {}
  for _, zc in ipairs(P.axles) do axles[#axles + 1] = zc end
  for _, zc in ipairs(car.extra_axles or {}) do axles[#axles + 1] = zc end
  for _, zc in ipairs(car.trailer_axles or {}) do axles[#axles + 1] = zc end
  local duals = car.duals or {}
  for _, zc in ipairs(axles) do
    local hw = math.min(P.half_width(math.max(-P.length * 0.5, math.min(P.length * 0.5, zc))), P.width * 0.5)
    local wx = P.track_half or (hw - ww * 0.5 - 0.035)
    for _, sx in ipairs({ 1, -1 }) do
      wheels[#wheels + 1] = { pos = { sx * wx, r - cy, zc - cz }, radius = r, width = ww,
                              front = zc == P.axles[#P.axles], dual = duals[zc] or false }
    end
  end
  local spare = car.spare and { car.spare[1], car.spare[2] - cy, car.spare[3] - cz } or nil
  local lights = {}
  for _, mk in ipairs(car.markers or {}) do
    lights[#lights + 1] = { name = mk.name, pos = { mk.pos[1], mk.pos[2] - cy, mk.pos[3] - cz } }
  end
  -- the driver's hip point: the interior's own driver seat (or a guess when there is no interior)
  local g = P.glass or {}
  local seat
  if hip then seat = { hip[1], hip[2] - cy, hip[3] - cz }
  else
    local seatZ = (g.cowl or 0) - 1.15
    seat = { -P.width * 0.22, P.bottom(seatZ) + 0.39 - cy, seatZ - cz }
  end
  local function shifted(p) return { p[1], p[2] - cy, p[3] - cz } end
  if saloon then
    hip = nil
    seatPlan = nil
    seat = shifted(saloon.driver_seat)
  end
  if P.sign then lights[#lights + 1] = { name = "dest_sign", pos = shifted(P.sign) } end
  -- the bus's other boards (city_render: the destination again on the back and the kerb side, the next stop inside)
  for _, b in ipairs(P.signs or {}) do lights[#lights + 1] = { name = b[1], pos = shifted(b[2]) } end
  local seats, doors, seat_facing, seat_rows = nil, nil, nil, nil
  if saloon then
    seats, doors = {}, {}
    for i, q in ipairs(saloon.seats) do seats[i] = shifted(q) end
    seat_facing = saloon.seat_facing   -- (directions: not shifted; the way each seat's rider faces, ADR-0485)
    seat_rows = saloon.seat_rows       -- (each seat's row and place along it: a party sits together, ADR-0577)
    for i, q in ipairs(saloon.doors) do doors[i] = shifted(q) end
  end
  -- ITS CARGO SPACE (ADR-0358): the box things are laid in, chassis frame, from the panel that opens it -- the boot
  -- under a trunk lid, the floor behind a hatch, a pickup's bed in front of its tailgate (open to the sky)
  local cargo = nil
  for _, name in ipairs({ "trunk", "hatch", "tailgate" }) do
    local pn = panels and panels[name]
    if pn and not cargo then
      local lo2, hi2 = pn.lo, pn.hi
      local x0, x1 = lo2[1] + 0.15, hi2[1] - 0.15
      if name == "trunk" then
        cargo = { lo = { x0, lo2[2] - 0.50, lo2[3] + 0.05 }, hi = { x1, lo2[2] - 0.05, (wall and wall - cz or hi2[3]) - 0.05 }, panel = name }
      elseif name == "hatch" then
        cargo = { lo = { x0, lo2[2] + 0.05, lo2[3] + 0.10 }, hi = { x1, lo2[2] + 0.65, lo2[3] + 0.95 }, panel = name }
      else
        cargo = { lo = { x0 + 0.05, lo2[2] + 0.02, hi2[3] + 0.08 }, hi = { x1 - 0.05, lo2[2] + 0.50, hi2[3] + 1.90 } }
      end
    end
  end
  return { saloon = saloon and mesh.translate(saloon.mesh, { 0, -cy, -cz }) or nil, seats = seats, doors = doors, cargo = cargo,
           seat_facing = seat_facing,
           seat_rows = seat_rows,
           parts = parts, wheels = wheels, size = { hi[1] - lo[1], hi[2], hi[3] - lo[3] }, lift = cy,
           length = hi[3] - lo[3], spare = spare, color = P.color, lights = lights, driver_seat = seat, seat = seatPlan,
           -- the back bench's hip point (its middle), when the cabin has one: where a back-seat rider sits
           rear_hip = rearHip and { rearHip[1], rearHip[2] - cy, rearHip[3] - cz } or nil,
           cabin = cabin, panels = panels }
end

-- WHERE A PANEL HINGES, from its bounds (body-centre space: +z the nose, x > 0 the driver's left): a door on its
-- front edge, outboard, swinging out; the hood on its back edge (at the windscreen), the front lifting; a trunk lid
-- or a hatch on its front edge, the back lifting. { pivot, axis, open (degrees) }: a positive turn about `axis`
-- (right-handed) opens it; `mass` (kg) is what it weighs once it comes off (ADR-0355).
function kit.hinge(name, lo, hi)
  local ym = 0.5 * (lo[2] + hi[2])
  if name:sub(1, 5) == "door_" then
    local left = name:sub(-2) == "_l"
    return { pivot = { left and hi[1] or lo[1], ym, hi[3] }, axis = { 0, left and -1 or 1, 0 }, open = 65, mass = 22 }
  elseif name == "hood" then
    return { pivot = { 0, hi[2], lo[3] }, axis = { -1, 0, 0 }, open = 55, mass = 16 }
  elseif name == "trunk" then
    return { pivot = { 0, hi[2], hi[3] }, axis = { 1, 0, 0 }, open = 62, mass = 12 }
  elseif name == "hatch" then
    return { pivot = { 0, hi[2], hi[3] }, axis = { 1, 0, 0 }, open = 80, mass = 18 }
  elseif name:sub(1, 8) == "bus_door" then
    -- a PLUG DOOR: it stands out from the side and slides back along it (a barely-there turn carries the progress;
    -- `slide` is the travel at fully open, ADR-0356)
    return { pivot = { hi[1], ym, hi[3] }, axis = { 0, 1, 0 }, open = 1, mass = 35,
             slide = { 0.09, 0, -(hi[3] - lo[3]) * 0.95 } }
  elseif name == "tailgate" then   -- on its foot, the top dropping back to lie flat
    return { pivot = { 0, lo[2], hi[3] }, axis = { -1, 0, 0 }, open = 90, mass = 20 }
  end
  return { pivot = { 0, ym, 0.5 * (lo[3] + hi[3]) }, axis = { 0, 1, 0 }, open = 0 }
end

-- One wheel of spec P, { [mat] = Mesh } in wheel-centre space: its axle on x, its outer face toward +x. `detail` 0 the
-- mid-range car's plain one, 1 traffic near by, 2 the driven car's (its tread cut into blocks). P.wheel = { spokes =, rim = }.
function kit.wheel(P, detail)
  detail = detail or 1
  local w = P.wheel or {}
  local list = detail == 0 and FIT.street.plain_wheel(P.wheel_r, P.wheel_w)
               or (detail >= 2 and FIT.fine or FIT.street).wheel(P.wheel_r, P.wheel_w, { spokes = w.spokes, rim = w.rim })
  local by, out = {}, {}
  for _, p in ipairs(list) do by[p.mat] = by[p.mat] or {}; table.insert(by[p.mat], p.mesh) end
  for mat, meshes in pairs(by) do out[mat] = mesh.merge(meshes) end
  return out
end

return kit
