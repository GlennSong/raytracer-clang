-- FACADE KITS (src/engine/procgen/city/facade_kit.h; #308): what a building's bays, crown and frame are built of.
--
-- The building grammar decides where every bay, opening, storey, post and joist goes. A kit names the pieces that stand
-- there, each a recipe in this folder which is handed the place's exact size and builds to it. A new look is a new
-- entry here and its pieces; no C++ changes.
--
-- recipes        the building recipes that wear it
-- bay            the piece for one bay of one storey: the whole wall of it, its opening, frame and trim
-- crown          the piece along one roof edge
-- eaves          the piece along one wall under a pitched roof's eaves
-- gable          the piece on the triangle of wall at a pitched roof's end;  porch  the one on a porch's platform
-- looks          the ways its buildings can look, each building one of them by its seed: `style` (told to every piece),
--                `head` of the upper windows (flat, segmental, round), `course` (false: no moulded band over the street storey),
--                `wall` (stucco, siding, concrete, brick or wall, unless the recipe picked brick),
--                and the colours it picks from: `walls` (brick keeps its own), `trims`, `roofs` (tiles)
-- post, beam     the frame indoors: one post, and one beam (a girder or a joist)
-- pier           metres of wall between two upper windows;  shop_pier  between two shopfronts
-- sill, head_drop   an upper window's sill over its floor, and its head under the storey's top
-- balcony        where the building has balconies, how deep: its upper windows toward the street are glass doors onto them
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
    recipes = { "brick_shop", "corner_shop", "commercial_block", "mixed_use", "walkup_homes", "apartments", "rowhouses", "hotel", "loft_block", "courtyard_block" },
    bay = "town_bay", crown = "town_crown",
    pier = 1.9, shop_pier = 0.44, sill = 0.80, head_drop = 0.55, window_max = 2.1, round_max = 1.15, by_storey = false,
  },
  -- The old town, under hipped tile roofs: lime-washed walls in earth colours, casement windows 1.2 m wide and 2 m tall.
  old_town = {
    recipes = { "oldtown_house", "oldtown_cafe", "oldtown_grand" },
    bay = "oldtown_bay", eaves = "oldtown_eaves", crown = "town_crown",
    pier = 2.3, shop_pier = 0.44, sill = 0.60, head_drop = 0.62, window_max = 2.0, round_max = 1.2,
    looks = {
      { style = "french", head = "flat", walls = { { 0.77, 0.68, 0.50 }, { 0.80, 0.75, 0.64 }, { 0.70, 0.62, 0.53 }, { 0.66, 0.66, 0.60 } },
        trims = { { 0.80, 0.76, 0.67 } }, roofs = { { 0.66, 0.70, 0.80 }, { 0.78, 0.78, 0.84 } } },
      { style = "plaster", course = false, head = "flat", walls = { { 0.74, 0.50, 0.24 }, { 0.69, 0.36, 0.23 }, { 0.75, 0.52, 0.42 }, { 0.80, 0.70, 0.46 }, { 0.50, 0.58, 0.62 } },
        trims = { { 0.76, 0.70, 0.59 } }, roofs = { { 1.0, 0.56, 0.40 }, { 0.95, 0.62, 0.46 } } },
      { style = "stone", head = "flat", walls = { { 0.76, 0.62, 0.38 }, { 0.73, 0.55, 0.45 }, { 0.58, 0.62, 0.52 }, { 0.80, 0.76, 0.68 } },
        trims = { { 0.74, 0.69, 0.58 }, { 0.70, 0.66, 0.58 } }, roofs = { { 0.90, 0.58, 0.44 }, { 0.72, 0.72, 0.78 } } },
      { style = "plaster", course = false, head = "round", walls = { { 0.76, 0.56, 0.30 }, { 0.72, 0.42, 0.29 }, { 0.80, 0.74, 0.60 }, { 0.62, 0.60, 0.44 } },
        trims = { { 0.78, 0.72, 0.60 } }, roofs = { { 1.0, 0.56, 0.40 } } },
      { style = "timber", course = false, head = "flat", wall = "stucco", walls = { { 0.82, 0.79, 0.70 }, { 0.80, 0.72, 0.54 }, { 0.74, 0.58, 0.40 }, { 0.70, 0.50, 0.40 } },
        trims = { { 0.62, 0.57, 0.48 } }, roofs = { { 0.90, 0.56, 0.42 }, { 0.80, 0.62, 0.50 } } },
    },
  },
  -- Houses in their yards: painted siding, render or brick, white joinery, gutters and downpipes.
  house = {
    recipes = { "yard_house", "cottage", "duplex", "ranch_house" },
    bay = "house_bay", eaves = "house_eaves", gable = "house_gable", crown = "town_crown",
    pier = 2.2, sill = 0.85, head_drop = 0.50, window_max = 1.5, round_max = 1.1,
    looks = {
      { style = "colonial", course = false, head = "flat", wall = "siding",
        walls = { { 0.84, 0.83, 0.78 }, { 0.46, 0.54, 0.60 }, { 0.80, 0.71, 0.49 }, { 0.56, 0.62, 0.53 }, { 0.22, 0.27, 0.33 } },
        trims = { { 0.86, 0.85, 0.82 } }, roofs = { { 0.62, 0.62, 0.66 }, { 0.70, 0.62, 0.54 } } },
      { style = "farm", course = false, head = "flat", wall = "siding",
        walls = { { 0.85, 0.84, 0.80 }, { 0.40, 0.12, 0.09 }, { 0.58, 0.53, 0.45 }, { 0.30, 0.33, 0.34 }, { 0.66, 0.70, 0.66 } },
        trims = { { 0.86, 0.85, 0.82 } }, roofs = { { 0.55, 0.56, 0.58 }, { 0.72, 0.60, 0.50 } } },
      { style = "cottage", course = false, head = "flat", wall = "stucco",
        walls = { { 0.83, 0.79, 0.69 }, { 0.80, 0.70, 0.52 }, { 0.76, 0.62, 0.53 }, { 0.70, 0.73, 0.68 } },
        trims = { { 0.84, 0.82, 0.76 }, { 0.36, 0.27, 0.19 } }, roofs = { { 0.86, 0.60, 0.46 }, { 0.62, 0.64, 0.62 } } },
    },
  },
  porch_house = {
    recipes = { "bungalow", "craftsman_house" },
    bay = "house_bay", eaves = "house_eaves", gable = "house_gable", porch = "house_porch", crown = "town_crown",
    pier = 2.1, sill = 0.80, head_drop = 0.50, window_max = 1.5,
    looks = {
      { style = "craftsman", course = false, head = "flat", wall = "siding",
        walls = { { 0.34, 0.37, 0.26 }, { 0.40, 0.30, 0.21 }, { 0.22, 0.30, 0.25 }, { 0.60, 0.47, 0.28 }, { 0.40, 0.46, 0.50 } },
        trims = { { 0.80, 0.76, 0.66 }, { 0.84, 0.83, 0.80 } }, roofs = { { 0.60, 0.52, 0.45 }, { 0.52, 0.55, 0.50 } } },
      { style = "farm", course = false, head = "flat", wall = "siding",
        walls = { { 0.85, 0.84, 0.80 }, { 0.56, 0.62, 0.53 }, { 0.46, 0.54, 0.60 }, { 0.80, 0.71, 0.49 } },
        trims = { { 0.86, 0.85, 0.82 } }, roofs = { { 0.58, 0.58, 0.62 }, { 0.72, 0.60, 0.50 } } },
    },
  },
  -- Workplaces of masonry and concrete: windows 2.3 m wide in a 3.5 m bay, from desk height up to the ceiling.
  office = {
    recipes = { "office_midrise", "office_slab", "industrial_office", "office_park" },
    bay = "office_bay", crown = "modern_crown",
    pier = 1.2, shop_pier = 0.44, sill = 0.80, head_drop = 0.75, window_max = 2.4, by_storey = false,
    looks = {
      { style = "prewar", head = "flat", wall = "stucco", walls = { { 0.70, 0.64, 0.53 }, { 0.66, 0.63, 0.57 }, { 0.60, 0.50, 0.40 }, { 0.74, 0.71, 0.64 } },
        trims = { { 0.72, 0.68, 0.59 } } },
      { style = "precast", course = false, head = "flat", wall = "concrete", walls = { { 0.66, 0.63, 0.57 }, { 0.72, 0.70, 0.66 }, { 0.55, 0.49, 0.42 }, { 0.60, 0.60, 0.59 } },
        trims = { { 0.42, 0.40, 0.37 }, { 0.30, 0.29, 0.28 } } },
      { style = "ribbon", course = false, head = "flat", wall = "wall", walls = { { 0.78, 0.78, 0.76 }, { 0.60, 0.62, 0.62 }, { 0.40, 0.47, 0.49 }, { 0.66, 0.58, 0.46 } },
        trims = { { 0.34, 0.33, 0.32 }, { 0.55, 0.53, 0.50 } } },
      { style = "brick", course = false, head = "flat", wall = "brick", walls = { { 0.46, 0.21, 0.14 }, { 0.60, 0.44, 0.29 }, { 0.33, 0.19, 0.15 }, { 0.55, 0.50, 0.43 } },
        trims = { { 0.62, 0.60, 0.55 } } },
    },
  },
  -- Modern flats: glass doors onto balconies 1.3 m deep on the street side.
  flats = {
    recipes = { "garden_condo", "terrace_condo", "condo_tower" },
    bay = "flats_bay", crown = "modern_crown", eaves = "house_eaves",
    pier = 1.5, shop_pier = 0.44, sill = 0.80, balcony = 1.3, head_drop = 0.60, window_max = 2.5, by_storey = false,
    looks = {
      { style = "render", course = false, head = "flat", wall = "stucco", walls = { { 0.82, 0.81, 0.78 }, { 0.72, 0.70, 0.66 }, { 0.78, 0.71, 0.60 }, { 0.60, 0.62, 0.62 } },
        trims = { { 0.62, 0.62, 0.60 } }, roofs = { { 0.55, 0.56, 0.58 } } },
      { style = "timber", course = false, head = "flat", wall = "stucco", walls = { { 0.82, 0.80, 0.75 }, { 0.46, 0.47, 0.47 }, { 0.72, 0.66, 0.56 } },
        trims = { { 0.60, 0.59, 0.56 } }, roofs = { { 0.55, 0.56, 0.58 } } },
      { style = "brick", course = false, head = "flat", wall = "brick", walls = { { 0.50, 0.27, 0.19 }, { 0.62, 0.52, 0.40 }, { 0.30, 0.24, 0.22 } },
        trims = { { 0.64, 0.62, 0.58 } }, roofs = { { 0.55, 0.56, 0.58 } } },
    },
  },
  -- A villa wears the old town's plaster and stone, with a garden round it.
  villa = {
    recipes = { "villa" },
    bay = "oldtown_bay", eaves = "oldtown_eaves", crown = "town_crown",
    pier = 2.3, sill = 0.60, head_drop = 0.62, window_max = 2.0, round_max = 1.2,
    looks = {
      { style = "plaster", course = false, head = "round", walls = { { 0.80, 0.73, 0.58 }, { 0.78, 0.60, 0.42 }, { 0.82, 0.79, 0.71 } },
        trims = { { 0.78, 0.72, 0.60 } }, roofs = { { 1.0, 0.56, 0.40 } } },
      { style = "stone", head = "flat", walls = { { 0.80, 0.76, 0.66 }, { 0.76, 0.66, 0.50 } },
        trims = { { 0.76, 0.72, 0.62 } }, roofs = { { 0.90, 0.58, 0.44 }, { 0.70, 0.70, 0.76 } } },
    },
  },
}
