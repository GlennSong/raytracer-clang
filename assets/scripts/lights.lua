-- THE LIGHTS (ADR-0362; src/engine/lights/light_kinds.h). Every real light in the world is one of these kinds: a
-- system that gives off light (a street lamp, a car's headlights, the flashlight, a room's ceiling) publishes where
-- its lights are and of what kind, and ONE light system picks which of them are lit this frame -- by pool, nearest
-- first, the player's own first, fading at the edge of the set so a light never pops. A new kind of light is a row
-- here. Read once at start.
--
-- kinds.<name>
--   type       "point" | "spot"
--   color      { r, g, b } linear      intensity  illuminance at 1 m (ADR-0017 units)
--   range      metres: the falloff window ends here (an emitter may give its own: a room's size, the level's beacons)
--   cone       { inner, outer } radians (spots)
--   offset     { x, y, z } metres from the emitter's point (a lamp's bulb hangs under its head)
--   dusk       true: rides the dusk ramp (dark by day, warming up through twilight)
--   pool       which budget it is picked from (below); none: every one published is lit
--   candela    its real luminous intensity (cd), what the physical sky's world lights it at (ADR-0369; the default sky since ADR-0505);
--              `intensity` is the old night exposure's value, until the physical sky is the default
--   shadow     true: its light is shadowed by rays through the near scene (ADR-0667): a lamp post's pool has the post's
--              and a parked car's shadow in it, a room's floor its table's. Off for the small glows (tail lights, beacons)
--   size       metres: the radius of its glowing part the shadow rays aim over -- a bigger fitting, a softer shadow's
--              edge; the rays stop this short of the lamp, so its own housing never shadows it (default 0.1)
--
-- pools.<name>
--   count      at most this many real lights (groups, when `groups`)
--   within     metres from the camera; 0: no limit
--   fade       true: the set fades out toward its edge (the reach, or the farthest picked when `count` binds)
--   groups     true: the emitters' groups are picked whole (a car's two headlights go together)
--   many       { count, within, fade }: the budget where the renderer lights every pixel from its own short list
--              (clustered, ADR-0361: thousands of lights) instead of looping a fixed 32. Unset fields keep the above.
-- On a 32-light renderer the picked set is trimmed to fit by importance (the player's own first, then the brightest
-- where they are), so no renderer drops lights in an order of its own.
-- A level's light block sets the street and beacon pools (CitySimConfig: lampLightCount / lampLightRadius /
-- lampLightRange, lightCount / lightRadius / lightRange).

return {
  -- THE GLOWS' WAY INTO REAL UNITS (ADR-0369): the emission of every glowing surface (lit windows, lamp heads, signs,
  -- lit lenses) was tuned against the old x6 night exposure, about 250x its real luminance; under the physical sky it
  -- is scaled by this until each class declares its own (a lit window, old 1.3, comes to ~100 cd/m^2)
  emission_scale = 0.004,
  -- the city's glow on the night sky (light pollution), low toward downtown, and the full moon's disc above the air
  -- (a bright city's sky measures about 18 mag/arcsec^2, 0.007 cd/m^2, overhead; its glow low down is some ten times that)
  city_glow_nits = 0.1,
  moon_nits = 2500,
  -- THE MOON'S LOOK (ADR-0642; Glenn: "it should read more like the moon; right now it's a big white glowy splotch, way
  -- too big"): the disc's angular radius (the real moon's is 0.26 deg: 0.5 is about twice it, so the phase still reads),
  -- a faint aureole round it `halo_deg` wide at `halo` of the disc's brightness, and at most `peak_white` of the screen's
  -- white at the frame's exposure -- the full moon's 2,500 cd/m^2 would clip it to white at a night street's exposure,
  -- and bloom it; held under white its seas and its phase's shading show
  moon = { radius_deg = 0.75, halo_deg = 0.25, halo = 0.06, peak_white = 1.2 },
  -- THE EYE AT NIGHT (ADR-0643, the auto-exposure of ADR-0368; Glenn: "as I look around at night things dim and change
  -- intensity"). By day the eye is as it was; as the sun goes down (`night_sun_deg`: from full night at the first to full
  -- day at the second, the sun's elevation in degrees) it eases to these:
  --   night_key_ev: the key sits this many stops below the day's -- a night street reads dark, with pools of lamplight;
  --   meter_low / meter_high: the share of the frame's pixels, darkest first, the meter leaves out below and above (the
  --     moon, the lamp heads and the signs are the top few per cent); by day 0.35 / 0.95;
  --   centre_weight: a pixel at the frame's middle counts 1 + this as much as one at its edge;
  --   to_bright_s / to_dark_s: how fast the eye follows into the light and into the dark (by day 0.5 / 1.2);
  --   clamp_ev, anchor_s: the eye stays within clamp_ev stops of its own slow average, which follows over anchor_s --
  --     so turning round a street at night moves it at most about a stop;
  --   reset_ev / reset_bright_ev: ...but a scene darker than that average by more than reset_ev stops, or brighter by
  --     more than reset_bright_ev (through a door into a lit shop, a teleport; the clock jumped, always) is a new place,
  --     not a look round: the average starts again there and the eye follows at its own speed
  --   reset_hold_s: ...and so is a scene that stays outside the clamp longer than this (s) -- out of a lit shop into the
  --     night street, 1.6 stops darker, under reset_ev but no look round
  eye = { night_sun_deg = { -6, 4 }, night_key_ev = 1.75, meter_low = 0.10, meter_high = 0.97, centre_weight = 3,
          to_bright_s = 1.0, to_dark_s = 4.0, clamp_ev = 0.5, anchor_s = 60.0, reset_ev = 2.0,
          reset_bright_ev = 1.25, reset_hold_s = 1.5 },

  -- THE REFLECTION PROBES (ADR-0374): one every `spacing` m of street, `height` m over the carriageway, its box (the
  -- reflection's parallax) `side` m past the kerbs either side to the frontages, from `below` under the street to
  -- `above` over it; sites nearer than `merge` are one (junctions); the 64 nearest are held, and one leaves only once it
  -- is `hysteresis` m past the nearest set's edge
  -- indoors (ADR-0380), the storey you stand on: one every `indoor_spacing` m across it, `indoor_height` m up
  probes = { spacing = 40, height = 5, side = 30, below = 1, above = 45, merge = 20, hysteresis = 15,
             indoor_spacing = 8, indoor_height = 1.6 },

  -- THE LIGHT PROBES INSIDE THE ROOMS (room-probes plan, ~/.claude/plans/room-probes.md): while the camera is in a
  -- building, a small grid of light-gathering points in each room of its storey and the ones above and below -- about
  -- `spacing` m apart, the outer ones `inset` m in from the walls, the floor and the ceiling -- so a room's surfaces read
  -- only their own room's light. A room's light comes in over `ramp` s once its probes are gathered, and goes over the
  -- same when they are let go, so nothing pops at a door or a stair
  room_probes = { spacing = 1.25, inset = 0.35, ramp = 0.5 },

  -- RAY-TRACED REFLECTIONS (ADR-0376; Glenn: "close up raytraced, further away faked"): rays only from surfaces
  -- smoother than `max_roughness`, within `near` m, faded into the probes over the last `fade` m; they hit only these
  -- draw classes (any of a level's drawDistances names: structure, scenery, furniture, groundPaint, simBody) within
  -- `near`; the structures may take at most
  -- `memory_share` of the GPU memory free when they start (and never more than 1.5 GB). The window glass of the building
  -- you are in reflects the real room by the same rays within `glass_near` m, faded into the room's stand-in over the
  -- last `glass_fade` m (ADR-0649; 0: no glass rays)
  -- LAMP SHADOWS (ADR-0667): each pixel within `near` traces one ray a frame to each of its `lamps` strongest shadowing
  -- lamps (0..4; 0: none), faded to unshadowed over the last `fade` m as the reflections are. One after the first is
  -- traced only where it brings at least `lamp_share` of the first one's light: a far or dim lamp's shadow is too faint
  -- to see beside a strong one's, and each ray is the pass's cost (Saltwood: ~1.7 ms a lamp)
  raytrace = { near = 150, fade = 25, max_roughness = 0.3, memory_share = 0.25, hits = { "structure", "furniture", "simBody" },
               glass_near = 30, glass_fade = 5, lamps = 4, lamp_share = 0.1 },

  -- THE GLOWS (ADR-0369): each class of glowing surface at its real luminance (cd/m^2) under the physical sky, in its
  -- own colour; a class not here keeps its old emission scaled by emission_scale
  glows = {
    window_pane = { nits = 25 },          -- a lit room seen through its window (the room atlas: the fixture at full)
    lit_band = { nits = 300 },            -- a tower's crown band, signage strip, podium uplight
    far_city = { nits = 12 },             -- a far block's windows, averaged over the lit and the dark
    street_lamp_head = { nits = 8000 },   -- a street lamp's lit head
    station_lamp_head = { nits = 5000 },  -- a station canopy's fitting
    sign = { nits = 400 },                -- a shop sign's lettering
    beacon_bulb = { nits = 3000 },        -- an aviation beacon's lamp, its glow and its haze
    beacon_glow = { nits = 2000 },
    beacon_haze = { nits = 800 },
  },

  kinds = {
    -- the street's lamps (StreetFurniture lamp heads): warm sodium-white pools that meet at 26 m spacing
    street_lamp = { candela = 1600, type = "point", color = { 1.0, 0.82, 0.55 }, intensity = 48, range = 34,
                    offset = { 0, -0.35, 0 }, dusk = true, pool = "street", shadow = true, size = 0.25 },
    -- a station's canopy fittings (RailStop lamps, 12 m apart): cool white, a shorter pool under a roof
    station_lamp = { candela = 600, type = "point", color = { 0.92, 0.96, 1.0 }, intensity = 26, range = 16,
                     dusk = true, pool = "street", shadow = true, size = 0.3 },
    -- a car's headlight: a cone pitched down onto the road ahead (the emitter aims it)
    headlight = { candela = 15000, type = "spot", color = { 1.0, 0.95, 0.82 }, intensity = 22, range = 45,
                  cone = { 0.32, 0.55 }, pool = "headlights", shadow = true, size = 0.12 },
    -- the hand-held light (FlashlightSystem)
    flashlight = { candela = 2000, type = "spot", color = { 1.0, 0.93, 0.8 }, intensity = 140, range = 60,
                   cone = { 0.2, 0.42 } },
    -- THE ROOMS (ADR-0365): each ceiling fitting the furniture hangs is a light kept to its own room's box (the walls
    -- stop it), of its fitting's kind -- an office's recessed panel, a home's round flush fitting, a bar's pendant.
    -- `fitting` names the fitting a kind is the light of (one kind a fitting); a room's finish may name another
    -- kind for its fittings (floor_programs.lua `finish.light`, the Cornell house's `cornell_panel`)
    room_panel = { candela = 1300, type = "point", color = { 0.95, 0.96, 1.0 }, intensity = 4.5, range = 6, pool = "rooms",
                   fitting = "panel", shadow = true, size = 0.3 },
    room_round = { candela = 700, type = "point", color = { 1.0, 0.86, 0.66 }, intensity = 6, range = 6, pool = "rooms",
                   fitting = "round", shadow = true, size = 0.15 },
    room_pendant = { candela = 250, type = "point", color = { 1.0, 0.72, 0.45 }, intensity = 2.5, range = 4, pool = "rooms",
                     fitting = "pendant", shadow = true, size = 0.08 },
    -- a loft's pendant (floor_programs.lua `lofts`): a big warm lamp over an open floor under a 3.6 m ceiling
    loft_pendant = { candela = 700, type = "point", color = { 1.0, 0.76, 0.50 }, intensity = 9, range = 9, pool = "rooms",
                     shadow = true, size = 0.10 },
    -- the Cornell box's ceiling light (cornell_box.lua; a model's room keeps it to its box, ADR-0652; and the Cornell
    -- house's Cornell room, floor_programs.lua): a white panel over a 5.5 m room, the room's only light
    cornell_panel = { candela = 8000, type = "point", color = { 1.0, 0.92, 0.8 }, intensity = 25, range = 10, pool = "rooms",
                    shadow = true, size = 0.4 },
    -- the lamps of stamped prefabs, lit while their use is on (prefabs.lua `light`; PrefabUseSystem): a desk or
    -- bedside lamp's warm pool, an examination lamp's hard white cone, the cold light inside a fridge
    lamp_warm = { candela = 120, type = "point", color = { 1.0, 0.78, 0.5 }, intensity = 5, range = 5, shadow = true, size = 0.08 },
    lamp_exam = { candela = 900, type = "spot", color = { 0.97, 0.98, 1.0 }, intensity = 30, range = 6, cone = { 0.35, 0.6 }, shadow = true, size = 0.1 },
    lamp_cool = { candela = 60, type = "point", color = { 0.85, 0.93, 1.0 }, intensity = 2.5, range = 2.5 },
    -- LAMP POSTS STOOD AS PREFABS (prefabs.lua `lights`; lamp_posts.lua), each a different pool, all from dusk: a
    -- park lantern's warm circle on a path, a globe's soft white, a bollard's low pool at its own foot, a car park
    -- mast's wide white, and a pitch's floodlight bank: a broad cool cone thrown out over the grass
    park_lantern = { candela = 500, type = "point", color = { 1.0, 0.78, 0.5 }, intensity = 20, range = 14, dusk = true, pool = "street", shadow = true, size = 0.15 },
    globe_lamp = { candela = 400, type = "point", color = { 1.0, 0.95, 0.86 }, intensity = 16, range = 12, dusk = true, pool = "street", shadow = true, size = 0.2 },
    bollard_light = { candela = 60, type = "point", color = { 1.0, 0.82, 0.58 }, intensity = 5, range = 4.5, dusk = true, pool = "street" },
    car_park_lamp = { candela = 2400, type = "point", color = { 0.93, 0.96, 1.0 }, intensity = 55, range = 40, dusk = true, pool = "street", shadow = true, size = 0.3 },
    floodlight = { candela = 40000, type = "spot", color = { 0.9, 0.95, 1.0 }, intensity = 160, range = 90, cone = { 0.75, 1.05 }, dusk = true, pool = "street", shadow = true, size = 0.5 },
    -- an elevator cab's ceiling light
    cab = { candela = 300, type = "point", color = { 1.0, 0.95, 0.86 }, intensity = 9, range = 6, shadow = true, size = 0.2 },
    -- city traffic's lamps, from each car's own markers (CityRenderSystem): a short red glow behind the tail lamps,
    -- brighter while braking
    tail_light = { candela = 15, type = "point", color = { 1.0, 0.08, 0.04 }, intensity = 0.8, range = 4, pool = "tails" },
    brake_light = { candela = 80, type = "point", color = { 1.0, 0.08, 0.04 }, intensity = 3.0, range = 6, pool = "tails" },
    -- a bus saloon's ceiling lights (ADR-0378; Glenn: "the bus interior is dark at night"): three down the saloon, a
    -- cool white strip, lit with the street lamps; a lit bus is bright inside (Glenn, 2026-11-08: "a bit dim"): 800 cd
    bus_cabin = { candela = 800, type = "point", color = { 0.96, 0.98, 1.0 }, intensity = 11, range = 7, dusk = true,
                  pool = "cabins", shadow = true, size = 0.3 },
    -- a roof's aviation beacon: a tight red pool on the roof and the plant under it (BeaconLightSystem gives the
    -- level's range, the intensity scaled to keep the pool's edge, and the flash)
    beacon = { candela = 100, type = "point", color = { 1.0, 0.06, 0.03 }, intensity = 64, range = 10,
               dusk = true, pool = "beacons" },
    -- A LIGHTNING STROKE (ADR-0635; LightningSystem): the flash over the strike, at the storm cloud's base. 1 cd here:
    -- each strike's own light (clouds.lua `lightning.candela`, by the stroke's rise and fall) is its scale. Blue-white;
    -- its reach is the storm's (km). No pool: a flash is always lit.
    lightning = { candela = 1, type = "point", color = { 0.82, 0.86, 1.0 }, intensity = 1, range = 16000 },
  },

  pools = {
    -- every street lamp in sight lights its pool; a 32-light renderer keeps the nearest 20
    street = { count = 20, within = 160, fade = true, many = { count = 2500, within = 800 } },
    -- the player's car always, then the nearest lit cars, two beams each
    headlights = { count = 3, within = 0, fade = false, groups = true,
                   many = { count = 300, within = 400, fade = true } },
    tails = { count = 0, within = 0, fade = true, groups = true, many = { count = 300, within = 200 } },
    beacons = { count = 6, within = 60, fade = true, many = { count = 64, within = 250 } },
    -- the fittings of the streamed interiors round the player
    rooms = { count = 8, within = 15, fade = true, many = { count = 600, within = 45 } },
    -- the buses' saloons: the nearest bus's three (the one you ride), then every lit saloon near
    cabins = { count = 3, within = 25, fade = true, groups = true, many = { count = 60, within = 150 } },
  },
}
