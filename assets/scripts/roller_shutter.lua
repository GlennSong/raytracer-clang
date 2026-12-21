-- A ROLLER SHUTTER that goes up and down (#191): a shop front's or a garage's steel curtain, between two guides,
-- rolling into a box above the opening. The curtain is in sections, each on a node, `section_1` (the lowest) ...,
-- and each slides up until it is inside the box. Slide them all up at one speed and the curtain rises as one
-- piece, each section stopping as it reaches the box (roller_shutter_run.lua does). As placed it is down.
-- It stands on y = 0 at its own origin, in the plane of the opening, its outside toward +z.
local kit = require "model_kit"

local a = params{
  width    = { 2.6, min = 0.9, max = 6.0 },       -- the opening's width (metres)
  height   = { 2.4, min = 1.8, max = 4.5 },       -- and its height
  sections = { 8, min = 4, max = 12, step = 1 },
  finish   = { "steel", "white", "green", "blue" },
}
local m = model.new()
kit.roller_shutter(m, { width = a.width, height = a.height, sections = a.sections, finish = a.finish })
return m
