-- THE CORNELL HOUSE'S BLOCKS (ADR-0655): the Cornell box's two white blocks as furniture pieces, which the house's
-- Cornell room stands at their spots, turned (furniture_rooms.lua `cornell_room`, a step `at = {...}, turn = deg`). The
-- box's own sizes (the house's Cornell room is 6.0 x 6.0 m under a 5.3 m ceiling, near the box's 5.56 x 5.59 x 5.49):
-- the short one a 1.65 m cube, the tall one 1.65 x 3.30 x 1.65. Matte white (0.73, the box's own reflectance). Indoors is the interior's to say
-- (a building's furniture is drawn indoors).
--
--   kind   "tall" | "short"
--
-- It stands on y = 0 at its own origin, the middle of its footprint, facing +z.
local a = params{ kind = { "tall", "short" } }

local S = 1.65
local H = a.kind == "tall" and 3.30 or S
local m = model.new()
m:material("cornell_matte", material.new{ roughness = 0.95, metallic = 0.0 })
m:add(mesh.paint(mesh.translate(mesh.box({ S, H, S }), { 0, H / 2, 0 }), { 0.73, 0.73, 0.73 }), "cornell_matte")
m:shape("block", { box = { S, H, S }, pos = { 0, H / 2, 0 }, friction = 0.8 })
return m
