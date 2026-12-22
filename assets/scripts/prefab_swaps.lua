-- PREFAB SWAPS: kit pieces stood as prefabs where the floor planner placed them (#191, "One catalog";
-- docs/model-record-design.md).
--
--   <a furniture kit piece's name> = { prefab = "<a name in prefabs.lua>" [, back = metres] [, surface = "<marker>"] }
--
-- The prefab stands where the kit piece stood, its back where the kit piece's back was. `back` is how far out
-- from that its own middle stands; without it, half the kit piece's depth. `surface` names a marker of the prefab:
-- whatever the planner stood on the kit piece (a monitor, a mug, a lamp) is tied to that marker and goes where it
-- goes, so a desk that rises carries what is on it. The things stay the kit's, in their batches. `turn` turns the
-- prefab that many degrees more than the kit piece, for one that faces the other way.
-- A prefab stands at the height the kit piece's own shape begins (a wall cupboard hangs), not always on the floor.
--
-- `widest`: a kit piece wider than this many metres stays the kit's.
--
-- Every city uses this list (level_loader.cpp) unless its level names another. When prefabs carry tags the room programs
-- will ask for a prefab directly and this file goes. The copies are drawn in groups and one becomes an entity of its
-- own only while it is used (prefab_batch.h). A counter somebody works behind (shop_counter, bar_counter, kitchen_pass,
-- checkout) is not here: where its staff stand is part of the kit piece.
return {
  -- offices
  office_chair   = { prefab = "office_chair_adjustable" },
  desk           = { prefab = "standing_desk", surface = "surface" },
  filing_cabinet = { prefab = "filing_cabinet" },
  whiteboard     = { prefab = "wall_whiteboard", widest = 2.5 },   -- (the kit's hangs on a wall; the wheeled one is for a floor; a lecture hall's is 4 m)
  desk_lamp      = { prefab = "desk_lamp" },
  copier         = { prefab = "printer" },
  -- homes
  wardrobe       = { prefab = "wardrobe" },
  kitchen_tall   = { prefab = "fridge" },
  kitchen_wall   = { prefab = "kitchen_wall_unit" },
  kitchen_base   = { prefab = "kitchen_base_unit" },
  kitchen_sink   = { prefab = "kitchen_sink_unit" },
  kitchen_hob    = { prefab = "oven" },
  toilet         = { prefab = "toilet_lidded" },
  -- shops and bars
  drinks_fridge  = { prefab = "drinks_fridge_single" },
  bar_stool      = { prefab = "bar_stool_swivel", turn = 180, back = 0.24 },   -- (the kit's stool faces its counter; the prefab's back is its -z)
  -- schools and clinics
  school_desk    = { prefab = "flip_desk" },
  hospital_bed   = { prefab = "care_bed" },
}
