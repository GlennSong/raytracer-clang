-- THE CLOUDS (ADR-0386; Glenn, 2026-11-08: "I would like to get us more in line with that Decima system"). As Nubis
-- (Schneider, Horizon Zero Dawn): a WEATHER MAP places every cloud -- a footprint each, of its type, its size and its
-- height -- and the 3D noise only shapes the cloud inside it. Before, the noise placed the clouds: every one a piece
-- of the same 5.7 km tile, every one as tall as the deck. engine/sky/cloud_map.cpp bakes the map round the camera
-- from this; clouds.frag marches it. Read once at start.
--
-- types: the four along the weather's type axis (0, 1/3, 2/3, 1; WeatherCycle typeLo..typeHi spreads a day's clouds
-- over them), mild to severe. Each:
--   base, top    metres above the sea: where the type's clouds stand (a cell's own top shrinks with its size: `low`).
--                All of one weather's clouds share a base, its mildest type's (ADR-0796); top - base is how thick it is
--   profile      the density by height, as fractions of base..top: rising from [1] to full at [2], full to [3], gone
--                by [4]. The billows cut deepest where it is thin (ADR-0796): a short rise [1]..[2] gives a flat base
--                with square corners, a long fall [3]..[4] a top of deep lumps
--   density      its extinction scale (x the level's density)
--   erosion      how much the detail noise eats its edges
--   anvil        1: the cover grows near the top (only where the noise places the clouds: a planet, no weather map)
--   radius       { min, max } metres: a cell's footprint, half across
--   aspect       how much longer than wide along its own heading (stratiform sheets stretch)
--   low          the smallest cell's top as a fraction of the type's height (the biggest reaches `top`)
-- organisation  0 the cells sprinkled evenly .. 1 bunched into fields and streets with wide clear stretches between
--               (a slow moisture field, swirled round eddies; the weather simulation will write it)
-- size_skew     a cell's radius drawn skewed to the small (1 even): many small clouds, few big ones
-- shadow        how much of the sun a cloud's heart takes on the ground (ADR-0387; the rest comes through and round it)
-- shape_scale   the 3D shape noise's frequency against the level's noiseScale: the noise shapes the inside of a cell
--               now, so its lumps are a cloud's, not a sky's
-- map           extent m across, size texels, rebuild_m: the camera's drift (in the air) that rebakes it
--
-- weathers (ADR-0388): each state the weather walks (engine/weather_cycle.h: ordered mild to severe, the auto walk
-- steps only to a neighbour, easing between them grows or erodes the clouds in place). Every field given:
--   coverage       the share of the sky under cloud (the map's)
--   density        the deck's extinction knob, 0..1 (dark bases toward 1)
--   scale          the noise's domain scale (bigger cells for heavy decks)
--   sun, ambient   multipliers on the sun's light and the sky's fill (an overcast is a diffuser: less sun, more fill)
--   shadow_soften  0 the authored shadows .. 1 shadowless
--   types          { lo, hi } along the type axis the day's clouds spread over
--   wind, gust     m/s at 10 m, and how squally (ADR-0337)
--   humidity       the relative humidity the sea gives the air (the simulation, ADR-0390)
--   inversion      m above the sea: the cap cumulus cannot rise through (ground above it stays clear)
--   convection     how strongly sunlit land heats and lifts the air
--   lift           large-scale lift everywhere (a front; < 0 a high's sinking air)
--   rain           mm an hour that falls where the simulation's cloud is whole (ADR-0611): a cell's cloud past
--                  `rain_cover` rains, more as it thickens; the rain takes its water out of the air. [~ estimates: light
--                  rain is about 1 mm/h, moderate 2.5-7.6, heavy over 7.6 (the AMS glossary's bands)]
--   rain_cover     the cloud, 0..1, a cell must have before any falls
--   deck           a front's deck (ADR-0637): the least cloud, 0..1, the simulation keeps over land and sea alike at any
--                  hour, its air saturated (it rains from it) -- a storm is a front, not an afternoon's convection
--                  (0: none). Where a raining state's cloud is thick (wetness.lua rain.thick_cloud) the map lays one
--                  closed low base under it: nimbostratus where the air is steady, cumulonimbus where it convects
--   most_cloud     the most cloud, 0..1, the simulation lets form anywhere (ADR-0809): clear's 0
---   cirrus, veil, ripples   THE HIGH CLOUDS (ADR-0797), { least, most }: the share of the sky under each kind, moving
---                  slowly between the two by the hour. cirrus: hairs of ice drawn out by the wind; veil: a milky sheet
---                  with a halo round the sun (it thickens ahead of a front: these change in under a minute, a front
---                  takes three to cross); ripples: a mackerel sky's rows of small grains
---   mist           { least, most } of what a kilometre of the air near the ground takes of a light, over clear air's own
---                  (ADR-0798): the haze the sun's rays show in. Where between them it stands wanders from day to day,
---                  mostly low; three times as much at dawn [~ 0.01 a clean day, 0.1 a hazy one, 0.4 thin mist]

return {
  shape_scale = 3.0,
  shadow = 0.85,
  organisation = 1.0,
  size_skew = 3.2,
  map = { extent = 80000, size = 1024, rebuild_m = 8000 },
  weathers = {
    -- a clear day has no clouds at all (Glenn, 2026-12-29: "I would want clear to be non clouds"), a light breeze
    clear = { coverage = 0.00, density = 0.25, scale = 0.90, sun = 1.00, ambient = 1.00, shadow_soften = 0.00,
              types = { 0.62, 0.70 }, wind = 3.0, gust = 0.20,
              humidity = 0.74, inversion = 1600, convection = 0.6, lift = -0.10, rain = 0.0, rain_cover = 0.9,
              lightning = 0, deck = 0, most_cloud = 0, mist = { 0.002, 0.05 }, cirrus = { 0, 0 }, veil = { 0, 0 }, ripples = { 0, 0 } },
    -- the everyday sky: a fifth of it under fair-weather cumulus, a little stratocumulus, a moderate breeze
    fair = { coverage = 0.22, density = 0.45, scale = 1.10, sun = 1.00, ambient = 1.05, shadow_soften = 0.08,
             types = { 0.47, 0.75 }, wind = 6.0, gust = 0.35,
             humidity = 0.80, inversion = 2000, convection = 1.0, lift = 0.0, rain = 0.0, rain_cover = 0.9,
             lightning = 0, deck = 0, most_cloud = 1, mist = { 0.004, 0.12 }, cirrus = { 0.05, 0.65 }, veil = { 0.00, 0.35 }, ripples = { 0.00, 0.55 } },
    -- a stratus deck closing over (stratocumulus breaking it), a fresh wind
    overcast = { coverage = 0.90, density = 0.60, scale = 1.90, sun = 0.55, ambient = 1.35, shadow_soften = 0.60,
                 types = { 0.00, 0.40 }, wind = 9.0, gust = 0.40,
                 humidity = 0.92, inversion = 2500, convection = 0.3, lift = 0.35, rain = 1.5, rain_cover = 0.75,
                 cirrus = { 0.20, 0.50 }, veil = { 0.70, 1.00 }, ripples = { 0.00, 0.30 },
                 lightning = 0, deck = 0.88, most_cloud = 1, mist = { 0.02, 0.06 } },   -- (a grey sheet by definition, at any hour: ADR-0637)
    -- towers among cumulus, a gale gusting ("most of the time the clouds shouldn't be that dramatic unless there's
    -- a storm")
    -- (its types span the whole axis, ADR-0634: where the air is steady its cloud is the closed nimbostratus deck rain
    --  falls from, where it convects the towers -- Glenn: "gray skies and heavy with clouds" when it rains hard)
    storm = { coverage = 0.92, density = 1.00, scale = 1.60, sun = 0.28, ambient = 1.45, shadow_soften = 0.85,
              types = { 0.00, 1.00 }, wind = 16.0, gust = 0.70,
              humidity = 0.95, inversion = 9000, convection = 1.6, lift = 0.20, rain = 10.0, rain_cover = 0.6,
              lightning = 4, deck = 0.92, most_cloud = 1, mist = { 0.03, 0.05 }, cirrus = { 0.30, 0.60 }, veil = { 0.90, 1.00 }, ripples = { 0.00, 0.00 } },
  },
  -- LIGHTNING (ADR-0635): how a storm's strikes look and sound. A state's `lightning` is strikes a minute round the
  -- camera [~ a thunderstorm's cloud-to-ground rate within 10 km: a few a minute at its height]; none in plain rain.
  --   near_m, far_m    where they strike, round the camera (none nearer than near_m)
  --   cloud_base_m     the bolt's top, over the ground there (the storm cloud's base)
  --   flash_s          one return stroke's light, seconds; restrikes {min, max} more strokes down the same channel,
  --                    gap_s apart [~ a flash is 3-4 strokes, 40-60 ms apart]
  --   candela          the flash's light, cd at its brightest [~ a return stroke's luminous intensity; the `lightning`
  --                    light kind in lights.lua carries it]; cloud_glow the cloud round the channel lit from inside, x
  --                    that light (it scatters about the cloud many times); rain_glow the falling rain round the
  --                    camera lit by it, x its light at the camera's distance (seen in a downpour though the bolt
  --                    is lost in the haze)
  --   bolt             its shape: segments down the channel, jag (a segment's sideways step, a share of its length),
  --                    branch (a segment's chance to fork), branch_length (a fork's share of what is left below),
  --                    width_m (the channel's glow across), glow (its emission); seen far, never thinner than
  --                    min_px pixels on screen and brighter by up to far_glow x toward far_m (a channel kilometres off
  --                    still reads as a bright line, as the eye's and a camera's blur make it)
  -- A FRONT COMING IN: a weather eased in (the panel's Ease, `weather storm`, the auto walk; not snapped) sweeps over
  -- the simulation's grid in `seconds` of weather -- a line moving with the wind, `edge_m` of soft edge, the sky
  -- changing overhead as it passes -- rather than the hours the air would take to drift there
  front = { seconds = 180, edge_m = 6000 },
  lightning = {
    near_m = 400, far_m = 9000, cloud_base_m = 1200, flash_s = 0.08, restrikes = { 1, 3 }, gap_s = 0.06,
    candela = 2.0e8, cloud_glow = 30.0, rain_glow = 150.0,
    bolt = { segments = 28, jag = 0.35, branch = 0.18, branch_length = 0.35, width_m = 3.0, glow = 60.0,
             min_px = 1.5, far_glow = 2.5 },
  },
  types = {
    { name = "stratus", base = 500, top = 1100, profile = { 0.00, 0.20, 0.55, 1.00 }, density = 0.70, erosion = 0.40,
      anvil = 0.0, radius = { 4000, 12000 }, aspect = 2.2, low = 0.7 },
    { name = "stratocumulus", base = 900, top = 1700, profile = { 0.00, 0.25, 0.50, 0.95 }, density = 0.85,
      erosion = 0.70, anvil = 0.0, radius = { 800, 2000 }, aspect = 1.7, low = 0.6 },
    -- fair-weather cumulus: flat bases at ~1.2 km, the small ones shallow (humilis), the big ones a kilometre deep;
    -- full only low down, thinning over most of its height, so it domes (with the footprint narrowing as it rises)
    { name = "cumulus", base = 1200, top = 2700, profile = { 0.00, 0.22, 0.30, 1.00 }, density = 1.00, erosion = 1.00,
      anvil = 0.0, radius = { 180, 2300 }, aspect = 1.25, low = 0.3 },
    { name = "cumulonimbus", base = 900, top = 9000, profile = { 0.00, 0.10, 0.30, 1.00 }, density = 1.60,
      erosion = 0.45, anvil = 1.0, radius = { 2500, 6000 }, aspect = 1.1, low = 0.6 },
  },
}
