-- FACADE KITS (src/engine/procgen/city/facade_kit.h; #308): what a building's bays, crown and frame are built of.
--
-- The building grammar decides where every bay, opening, storey, post and joist goes. A kit names the pieces that stand
-- there, each a recipe in this folder which is handed the place's exact size and builds to it. A new look is a new
-- entry here and its pieces; no C++ changes.
--
-- recipes        the building recipes that wear it
-- bay            the piece for one bay of one storey: the whole wall of it, its opening, frame and trim
-- crown          the piece along one roof edge
-- post, beam     the frame indoors: one post, and one beam (a girder or a joist)
-- pier           metres of wall between two upper windows;  shop_pier  between two shopfronts
-- sill, head_drop   an upper window's sill over its floor, and its head under the storey's top
-- window_max     the tallest an upper window gets (a tall ground storey of flats keeps a window, not a glass wall)
-- round_max      the widest a round-headed window gets
-- by_storey      false: its upper storeys are all built alike (many fewer pieces to build for a whole town)
-- joist          joist spacing (0: no frame); joist_w/h, girder_w/h, post_w their sections; row_max the widest span
--                between two rows of posts
-- brick_inside   the outside walls bare brick indoors;  plank_ceiling  the ceiling is the boards of the floor above
-- floor          the floors' finish: walnut, oak, tile, marble or carpet;  paint  the partitions' colour
-- plant          the recipe of the roof's water tower and air handlers
return {
  brick_iron_loft = {
    recipes = { "brick_loft" },
    bay = "loft_bay", crown = "loft_crown", post = "loft_post", beam = "loft_beam",
    pier = 1.15, shop_pier = 0.72, sill = 0.72, head_drop = 0.74,
    joist = 0.70, joist_w = 0.09, joist_h = 0.24, girder_w = 0.28, girder_h = 0.34, post_w = 0.28, row_max = 6.5,
    brick_inside = true, plank_ceiling = true,
    floor = "oak", paint = { 0.86, 0.84, 0.79 }, plant = "roof_things",
    inside_color = { 0.47, 0.30, 0.23 }, plank_color = { 0.50, 0.34, 0.20 }, timber_color = { 0.44, 0.27, 0.145 },
  },
  -- The ordinary buildings of a town, in the wall material their recipe picks: four looks, a building one of them.
  -- Pairs of sash windows 1.6 m wide and about 1.85 m tall, less than two metres of wall between them.
  town_masonry = {
    recipes = { "brick_shop", "corner_shop", "commercial_block", "mixed_use", "walkup_homes", "apartments" },
    bay = "town_bay", crown = "town_crown",
    pier = 1.9, shop_pier = 0.44, sill = 0.80, head_drop = 0.55, window_max = 2.1, round_max = 1.15, by_storey = false,
  },
}
