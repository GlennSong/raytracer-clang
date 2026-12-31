-- physics_gym.lua -- STAIRS, LANDINGS AND SLOPES TO MOVE ABOUT ON (character_push_lab; Glenn, 2026-12-31: "basically a
-- physics gym to test how well she can move around"). Hot-reloads.
--
-- A LANE is a list of parts, laid one behind the other from the front (z = FRONT) away to -z. Each goes on from the height
-- the last one ended at:
--   { steps = n, rise =, going = }   a flight: how high each step is and how deep (m). A rise below 0 goes down
--   { slope = degrees, to = height } a slope up or down to that height over the floor (m)
--   { landing = length }             level
-- Whatever comes down to the floor may end there; anything else ends in a drop.
local FRONT, WIDTH, APART = -5, 2.4, 3   -- (m; APART: from the middle of one lane to that of the next)

local LANES = {   -- from the left, seen from the front
  -- stairs: a park's, a house's with a landing half way, a cellar's, a terrace's, and one whose every step is higher than the last
  { { steps = 10, rise = 0.10, going = 0.40 }, { landing = 2 }, { slope = 10, to = 0 } },
  { { steps = 8, rise = 0.17, going = 0.28 }, { landing = 1.6 }, { steps = 8, rise = 0.17, going = 0.28 }, { landing = 3 } },
  { { steps = 9, rise = 0.21, going = 0.22 }, { landing = 2 }, { steps = 8, rise = -0.21, going = 0.22 } },
  { { steps = 6, rise = 0.15, going = 1.0 }, { landing = 2 }, { steps = 2, rise = -0.45, going = 1.0 } },
  { { steps = 1, rise = 0.05, going = 1.5 }, { steps = 1, rise = 0.1, going = 1.5 }, { steps = 1, rise = 0.2, going = 1.5 },
    { steps = 1, rise = 0.3, going = 1.5 }, { steps = 1, rise = 0.45, going = 2.5 } },
  -- slopes, up and down again: a wheelchair's ramp is 5 degrees, a steep street 15, a roof 30 to 40
  { { slope = 5, to = 0.5 }, { landing = 2 }, { slope = 5, to = 0 } },
  { { slope = 10, to = 1.0 }, { landing = 2 }, { slope = 10, to = 0 } },
  { { slope = 15, to = 1.2 }, { landing = 2 }, { slope = 15, to = 0 } },
  { { slope = 20, to = 1.5 }, { landing = 2 }, { slope = 20, to = 0 } },
  { { slope = 30, to = 1.8 }, { landing = 2 }, { slope = 30, to = 0 } },
  { { slope = 40, to = 1.8 }, { landing = 2 }, { slope = 40, to = 0 } },
}

local LEVEL = { 0.50, 0.50, 0.52 }
local STEPS = { { 0.62, 0.52, 0.40 }, { 0.46, 0.38, 0.30 } }   -- (turn about, so that each edge shows)
local EASY, STEEP, STEEPEST = { 0.26, 0.50, 0.34 }, { 0.66, 0.24, 0.16 }, 40   -- a slope's colour goes from one to the other

local m = model.new()
local concrete = material.new{ roughness = 0.7 }
local solids = 0

-- A solid on the floor, `long` deep from `z` away, its top going from one height to another. A flat-sided solid and not a skin
-- of triangles: nothing fast gets inside it
local function solid(x, z, long, from, to, color)
  local l, r, far = x - WIDTH / 2, x + WIDTH / 2, z - long
  local block = mesh.block({ { l, 0, far }, { r, 0, far }, { r, 0, z }, { l, 0, z } },
                           { { l, to, far }, { r, to, far }, { r, from, z }, { l, from, z } }, color)
  solids = solids + 1
  m:add(block, concrete)
  m:shape("solid_" .. solids, { hull = block, friction = 0.9 })
end

local function shade(angle)
  local t, out = math.min(angle / STEEPEST, 1), {}
  for i = 1, 3 do out[i] = EASY[i] + (STEEP[i] - EASY[i]) * t end
  return out
end

for i, lane in ipairs(LANES) do
  local x, z, high = (i - (#LANES + 1) / 2) * APART, FRONT, 0
  for _, part in ipairs(lane) do
    if part.steps then
      for k = 1, part.steps do
        high = high + part.rise
        if high > 0.001 then solid(x, z, part.going, high, high, STEPS[k % 2 + 1]) end
        z = z - part.going
      end
    elseif part.slope then
      local long = math.abs(part.to - high) / math.tan(math.rad(part.slope))
      solid(x, z, long, high, part.to, shade(part.slope))
      z, high = z - long, part.to
    else
      solid(x, z, part.landing, high, high, LEVEL)
      z = z - part.landing
    end
  end
end

return m
