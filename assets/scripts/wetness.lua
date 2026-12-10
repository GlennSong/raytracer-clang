-- SURFACES IN THE RAIN (ADR-0613/0614, #377 steps 3-4): how the ground fills with rain and dries, and how each
-- material looks wet. Read once at start (scripting/wetness_lua.cpp).
--
-- The wetness of an area is one number, 0 dry .. 1 soaked, on the weather simulation's grid (WeatherSim::wet): the
-- rain adds its mm against `soak_mm`, evaporation takes them back. A point the rain map (ADR-0612) sees as covered
-- stays dry. [~] marks an estimate.
--
-- soak_mm            mm of water a surface holds soaked; more runs off [~ a pavement's film and pores, 0.3-1 mm]
-- dry                the evaporation, mm an hour (Dalton's law: the air's dryness x the wind's mixing):
--   base_mm_h          in still, dry air at 15 C in the dark [~]
--   wind_per_ms        x (1 + this per m/s of wind) [~ the bulk transfer's wind term]
--   sun                x (1 + this in full sun under a clear sky) [~ the sun's heat on a pavement]
--   double_per_c       doubling every this many degrees warmer [the water's vapour pressure doubles every ~10-11 C]
--   (so a mild breezy sunny afternoon at 70% humidity dries a soaked street in about an hour; a still humid night
--   in several; none at or below freezing)
--
-- look               the shading (mesh.frag):
--   darken             a soaked, fully porous surface's albedo is x this (water in the pores darkens it) [~ 0.4-0.6,
--                      Lagarde, "Water drop 2: rendering wet surfaces", 2013]
--   soaked_at          the wetness the pores are full at: they fill first, then a film forms on top
--   film_from          the wetness a film of water starts to form at (a sheen); full at 1
--   film_roughness     the film's roughness on a sealed surface (glass, paint, metal): smooth water
--   porous_film_roughness, porous_relief   ...and on a porous one, where the film is thin and broken by the grain:
--                      rougher, keeping part of the fine relief, so a wet street's reflections blur and streak
--   wall_film          a wall's share of the film a flat surface gets: the water runs off it
--   porous_smooth      a soaked porous surface loses this share of its roughness, x its porosity, before any film
--
-- porosity           by surface (the material's `surface`, renderer.h surfaceFromName): 0 takes a sheen only
--                    (glass, metal, paint), 1 soaks and darkens most (dry soil, unglazed brick, rough concrete)
-- classes            for a material with no surface: metal (metallic), glass, paint (any other plain material),
--                    foliage (leaf cards), grass (blades)
-- film               the share of the film of water a surface keeps on top, by surface or grass/foliage: 1 all

return {
  soak_mm = 0.6,
  dry = { base_mm_h = 0.32, wind_per_ms = 0.15, sun = 2.0, double_per_c = 10.0 },
  look = {
    darken = 0.45,
    soaked_at = 0.6,
    film_from = 0.35,
    film_roughness = 0.07,
    porous_film_roughness = 0.25,   -- ...on a fully porous surface: its film is thin and broken by the grain, so a
                                    -- soaked street's reflections blur and streak; only standing water is a mirror
    porous_relief = 0.25,           -- the share of a porous surface's fine relief its film leaves (it breaks them up;
                                    -- 0.5 sparkled: the coordinator's look at the v2 shots, 2026-12-03)
    wall_film = 0.4,
    porous_smooth = 0.3,
  },
  porosity = {
    brick = 0.85,
    concrete = 0.75,
    stucco = 0.6,
    rooftile = 0.6,
    shingle = 0.5,
    corrugated = 0.0,
    vent = 0.0,
    utilitypanel = 0.0,
    fantop = 0.0,
    asphalt = 0.7,
    pavement = 0.75,
    cobblestone = 0.65,
    wood = 0.45,
    roadmarkings = 0.6,   -- the carriageway's asphalt under its paint
    terrain = 0.8,        -- the natural ground and its layers: soil, sand, rock
    marble = 0.15,
    carpet = 0.9,
    woodgrain = 0.3,
    fabric = 0.9,
  },
  classes = { metal = 0.0, glass = 0.0, paint = 0.1, foliage = 0.2, grass = 0.25 },
  -- the share of the film a surface keeps on top (absent: all of it). Soil soaks the water in and grass blades break
  -- it up, so a lawn darkens but does not turn into a mirror (the first shots, 2026-12-03: a soaked lawn read as a pond)
  film = { terrain = 0.1, grass = 0.3, foliage = 0.6, carpet = 0.0, fabric = 0.0 },
  -- PEOPLE GETTING WET (ADR-0616, step 6): each person's wetness, 0 dry .. 1 soaked through, rises out in the rain (not
  -- under cover: indoors, riding, a shelter's bench, a roof or tree the rain map sees over their head near the camera)
  -- and falls out of it.
  --   soak_mm          mm of rain that soaks someone through [~ a light jacket: about a quarter of an hour of moderate rain]
  --   dry_indoors_h    hours to dry indoors or riding [~]
  --   dry_outdoors_h   ...and outside out of the rain [~]
  --   clothes          how much their clothes and hair darken as they soak (a porosity, as below) [~ cotton, wool]
  --   film_roughness   ...and the sheen on them soaked through (no mirror: cloth and hair break the film up)
  people = { soak_mm = 1.5, dry_indoors_h = 0.75, dry_outdoors_h = 2.0, clothes = 0.8, film_roughness = 0.35 },
  -- PUDDLES (ADR-0615, step 5): standing water where it pools, once the ground is soaked; they shrink as it dries.
  --   start         the wetness puddles begin at (soaked: none before)
  --   fill_mm       mm more rain, past soaked, to fill them (ADR-0634): the runoff a soaked surface can no longer
  --                 hold fills the dips and gutters, later and slower than the film; they dry over their own depth
  --                 [~ a pavement's dips and a gutter: a few mm]
  --   cover         the share of a paving's flat ground under water at the most, in its dips (the noise below)
  --   dip_m         the dips' size, metres (a pavement's sags, a lot's low spots)
  --   gutter        the share of a carriageway's half-width beside the kerb the water runs to (the camber)
  --   darken        a puddle's floor seen through it, x (wet and in shade under the water)
--   reflect, edge, rim   the water's reflectance head-on, the shore's sharpness, the darker wet band round it
  --   ripple        rings a second per square metre per mm an hour of rain falling on a puddle [~]
  --   ripple_m      a ring's radius as it fades, metres
  --   by_surface    which surfaces hold puddles, the share of `cover` each gets (absent: none)
  puddles = {
    start = 0.8, fill_mm = 4.0, cover = 0.3, dip_m = 5.0, gutter = 0.12, darken = 0.4,
    ripple = 0.6, ripple_m = 0.18,
    reflect = 0.03,   -- a puddle's reflectance head-on (water's 0.02, and the floor's own sheen under it) [~]
    edge = 0.006,     -- the shore's width, in the dips' noise: a crisp edge
    rim = 0.35,       -- the wet band just outside the water, darker by this
    by_surface = { asphalt = 0.5, roadmarkings = 0.5, pavement = 0.7, concrete = 0.6, cobblestone = 1.0 },   -- (a road's
                   -- camber sheds most of its water to the gutters: patchy pools on it, not a lake)
  },
  -- THE RAIN AS SEEN (ADR-0633): how the falling rain looks by how hard it rains -- a drizzle's drops are small, slow
  -- and faint, a downpour's big, fast and bright -- read once a frame at the rain at the camera (sky/wetness.h
  -- rainDropsAt: linear between the points, held at the ends) for the near drops (RainSystem) and the far rain's
  -- sheets (rain.glsl) alike.
  --   drops        by mm_h, ascending: fall_ms the drops' speed (m/s) [terminal speeds: ~4 m/s for 0.5 mm drizzle
  --                drops, ~6.5 for 1.5 mm, ~9 for 3-4 mm downpour drops: Gunn & Kinzer 1949]; size x the near drops'
  --                size; length, bright x the far streaks' length and brightness; density the share of the inner
  --                sheet's cells holding a streak (past ~6 m the rain is a veil, not streaks: rain.glsl, #377); aloft the near drops kept in the air round the camera
  --   carry        a falling drop is carried sideways at this share of the wind's speed...
  --   carry_max_ms ...at most this; slant_max the far streaks' slant at most (m across per m down)
  --   end_jitter   a far streak ends at its own height above whatever is under it, up to this share of its distance
  --   haze_per_km, haze_power   the air thick with rain (ADR-0634): the drops' extinction, per km, at
  --                haze_per_km x (mm/h)^haze_power, added to the air's grey haze -- far buildings fade into grey as hard
  --                as it rains [~0.25 R^0.63 /km, visibility 3.9 / it: ~12 km in a drizzle, ~1.5 km at 40 mm/h]
  --   onset_s      a storm builds: the rain rises to a heavier rate over this many seconds of weather (it eases off
  --                at once); the `rain <mm/h>` command (shots, tests) is instant
  rain = {
    drops = {
      -- (bright 1.7x the first cut's: the after shots' far rain read too faint against the old -- coordinator, 2026-12-04)
      { mm_h = 0.5, fall_ms = 3.8, size = 0.55, length = 0.45, bright = 0.70, density = 0.025, aloft = 180 },
      { mm_h = 2.0, fall_ms = 5.0, size = 0.70, length = 0.60, bright = 1.00, density = 0.06, aloft = 420 },
      { mm_h = 8.0, fall_ms = 6.8, size = 0.90, length = 0.85, bright = 1.36, density = 0.13, aloft = 850 },
      { mm_h = 40.0, fall_ms = 8.8, size = 1.15, length = 1.15, bright = 1.70, density = 0.24, aloft = 1500 },
    },
    carry = 0.8, carry_max_ms = 12.0, slant_max = 1.2, end_jitter = 0.15,
    haze_per_km = 0.25, haze_power = 0.63,
    onset_s = 300,   -- a storm builds (ADR-0634): its rain rises to the new rate over 5 minutes -- drizzle, then downpour
    -- RAIN FOLLOWS THE CLOUD OVERHEAD (ADR-0636): under thin or no cloud at most a sun shower; harder needs thick grey
    -- cloud -- the most rising from sun_shower_mm_h at a cover of thick_cloud[1] to heaviest_mm_h at thick_cloud[2]
    sun_shower_mm_h = 1.0, thick_cloud = { 0.5, 0.85 }, heaviest_mm_h = 100,
    -- CLOUD AND RAIN HERE (the Weather panel's and the `cloud` / `rain` hooks'): held over a disc this wide round the
    -- camera, eased back to the weather's over here_fade_s of weather when let go ("Back to the weather")
    here_radius_m = 1500, here_fade_s = 120,
    -- DRIPS: heard only under cover (eaves, an awning, a tree), as the rain eases and for drips_fade_s real seconds
    -- after it stops, fading out
    drips_fade_s = 40,
    -- SPLASHES: drops striking, a second a m^2 near the camera (per_m2_at_10 at 10 mm/h, x (mm/h / 10)^power), a
    -- quarter as dense out to ring_m; at most rays_per_frame cast for the ground's and roofs_per_frame laid on the
    -- tops of the cars and people near by (the frame's budget); a splash up to size_most x its size in a downpour
    -- [~ a heavy shower's drops: some hundreds a m^2 a second strike; a few a m^2 a second are seen as crowns]
    -- (roof_size: a car's or a person's top splashes this much bigger -- seen across the street, the drops striking a
    --  roof read as a spray, not specks)
    splashes = { per_m2_at_10 = 1.3, power = 0.8, near_m = 6, ring_m = 14, size_most = 1.6,
                 rays_per_frame = 40, roofs_per_frame = 24, roof_size = 1.6 },
  },
}
