// THE GLOBALS BLOCK (set 0, binding 0): the one layout every shader that reads the frame's globals takes -- the C++
// GlobalsUBO's one mirror. globals.glsl includes it with the rest of set 0 (the textures, the light lists); a pass with a
// set 0 of its own (the composite, SSAO, SSR, DOF) or a vertex stage includes only this. Never copy it: a copy that
// stops short of a field added later reads every field after the addition from the wrong place (terrain.vert, ADR-0642).
struct Light {
    vec4 positionIntensity;   // xyz position (point/spot), w intensity
    vec4 directionInner;      // xyz direction (dir/spot), w innerCosAngle
    vec4 colorOuter;          // rgb color, w outerCosAngle
    vec4 typeRange;           // x type (0 point,1 directional,2 spot), y range
    vec4 shadow;              // LAMP SHADOWS (ADR-0667): x the radius (m) of its glowing part its shadow rays aim over;
                              //   0: it casts none (lights.lua `shadow`, `size`)
};

layout(set = 0, binding = 0) uniform Globals {
    mat4  viewProjection;
    mat4  view;
    mat4  invViewProjection;
    mat4  cascadeVP[4];
    vec4  cameraPosition;
    vec4  ambient;            // rgb = ambient tint * multiplier (IBL strength), w = facade glass reflectance scale
    vec4  cascadeSplit;       // far view-space depth of cascades 0..3
    ivec4 counts;             // x lightCount, y cascadeCount, z envMode, w debugView
    vec4  shadowParams;       // x normalBias, y pcfRadius, z mapSize, w strength
    vec4  skySunDir;          // xyz dir, w disc intensity
    vec4  skySunColor;
    vec4  skyZenith;
    vec4  skyHorizon;
    vec4  skyGround;
    vec4  skyCloud;
    Light lights[32];
    vec4  fog;                // rgb fog color, w density (0 = off)
    vec4  shadowTint;         // rgb artistic shadow tint, w ambientStrength
    vec4  wind1;              // xyz wind dir, w time (used by mesh.vert)
    vec4  wind2;              // xy gust patches' offset (m), z amplitude, w speed
    vec4  skyMoonDir;         // (sky.frag's members, declared to reach the tail)
    vec4  skyMoonSun;
    vec4  skyMoonLook;        // the moon's look (ADR-0642): x its radius, y its aureole's width (rad), z the aureole, w the
                              //   most of the screen's white its disc reaches
    vec4  skyCelX;
    vec4  skyCelY;
    vec4  skyCelZ;
    vec4  skyStars;
    vec4  skyCity;
    vec4  terrainHorizon;     // xy world origin, z 1/extent, w enabled
    vec4  terrainHorizon2;    // x encodeLo, y encodeHi - encodeLo, z 1: no impostor self-shadow (RT_IMPOSTOR_SELF_SHADOW=0),
                              // w 1: grass bent to the sky, not its ground (RT_GRASS_GROUND=0)
    vec4  viewerBoxA;         // the viewer's enclosure (SceneLighting::viewerBox*): xyz centre, w half along u (0: none)
    vec4  viewerBoxB;         // xy its axis u (x, z), z half across it, w half up
    vec4  glassMode;          // x 1: glass as a filter (0: the old glass, RT_GLASS=old; 2: none, RT_GLASS=none),
                              // y the ceiling over the viewer (0: none)
    vec4  terrainNormal;      // the terrain normal map (binding 5, ADR-0205): xy world origin, z 1/extent, w enabled
    vec4  terrainNormal2;     // x the camera distance it blends in from, y 1/(the blend's length),
                              // z 1: no surface relief (RT_TERRAIN_DETAIL=0, ADR-0207)
    vec4  terrainSurface;     // the cover + macro maps (bindings 6, 7, ADR-0208): xy world origin, z 1/extent, w enabled
    vec4  terrainSurface2;    // x the camera distance the cover map blends in from, y 1/(the blend's length)
    ivec4 clusterGrid;        // CLUSTERED LIGHTS (default; RT_CLUSTERED=0 off): x tilesX, y tilesY, z slices, w 1: on (bindings 8-10)
    vec4  clusterDepth;       // x the slices' near depth, y 1/log(far/near), z framebuffer width, w height
    vec4  skyPhysical;        // THE PHYSICAL SKY (ADR-0367; envMode 2): x ground radius, y camera height, z the active
    vec4  skyPhysical2;       //   light's top illuminance, w cos(sun radius); x disc visibility, y the other light's,
    vec4  skyPhysical3;       //   z top radius; x 1: the active light is the sun, y the celestial scale, z the glows'
                              //   emission into units (ADR-0369)
    vec4  skyPhysical4;       // the air for the aerial perspective: rgb Rayleigh /m, w its scale height;
    vec4  skyPhysical5;       //   x Mie extinction /m, y its scale height, z the air's density scale (RT_AERIAL, 1)
    vec4  skySH[9];           // the sky's light on surfaces: E / pi, order-2 spherical harmonics (ADR-0371)
    vec4  cloudShadow;        // THE CLOUDS' SHADOW (ADR-0387; the weather map, binding 18): xy its corner in the air, z
    vec4  cloudShadow2;       //   1/extent, w how much of the sun a cloud's heart takes (0: off); x, y the drift, z the
                              //   height the sun's line is read at (the deck's middle)
    vec4  cloudTypeBase;      // each cloud type's base and middle (m; middle <= base: not in this weather): the
    vec4  cloudTypeMid;       //   sun's line crosses each type at its own height (cloudShadow)
    vec4  aerialRange;        // x how far the aerial volume reaches (m: aerial_volume.comp's last slice)
    vec4  shadowBand;         // x the share of a cascade's depth range, at its far end, blended into the next
                              //   (cascade_fit.h kCascadeBlendBand, ADR-0582: its casters are culled by the same value)
    mat4  rainVP;             // THE RAIN MAP (ADR-0612): the shadow array's last layer, drawn from straight above round
    vec4  rainMap;            //   the camera; x 1: kept (it rains there), y mm an hour, z the depth bias, w the layer
    vec4  wet;                // SURFACES WET (ADR-0613/0614): x the ground's wetness at the camera (0: none), y the soaked
                              //   darkening, z the wetness the pores are full at, w the film's start
    vec4  wetLook;            //   x the film's roughness, y a wall's share of the film, z the porous smoothing, w grass
    vec4  wetClass;           //   porosity with no surface id: x metal, y glass, z paint, w foliage
    vec4  porosity[6];        //   porosity by surface id (RenderMaterial::Surface), 4 a vec4
    vec4  film[6];            //   the film's share by surface id (soil soaks it up)
    vec4  wetFilm;            //   ...x grass's, y foliage's; z a porous film's roughness, w the share of relief it keeps
    vec4  puddles;            // PUDDLES (ADR-0615): x the wetness they start at, y the most cover, z 1 / the dips' size,
                              //   w the gutter's share of a carriageway's half-width
    vec4  puddles2;           //   x the floor's darkening, y rain rings a second per m^2 per mm/h, z a ring's radius,
                              //   w the water's reflectance head-on
    vec4  puddle[6];          //   which surfaces hold them (by surface id), their share of the cover
    vec4  puddles3;           //   x the shore's width (in the dips' noise), y the wet rim's darkening
    vec4  people;             // PEOPLE WET (ADR-0616): x their clothes' porosity, y the film's roughness on them
    vec4  rainDrops;          // THE FALLING RAIN (ADR-0633, RainSystem from wetness.lua): x how far it has fallen (m,
                              //   the frame's clock), y the far streaks' length, z their brightness, w the share streaked
    vec4  rainWind;           //   xy the drops' slope (the wind's carry over their fall: m across per m down, world x, z),
                              //   z the slant at most, w the far streaks' end height above the ground (a distance share)
    vec4  rainParts;          //   which parts are drawn (the RT_RAIN_* switches): x the splash marks, y the far veil;
                              //   z the puddles' fill at the camera (ADR-0634: later and slower than the film)
    vec4  aoApply;            // THE AMBIENT OCCLUSION (ADR-0651; binding 19): x 1 on, yz the framebuffer's size (px)
    // TEMPORAL ANTI-ALIASING (ADR-0661). viewProjection above carries this frame's sub-pixel jitter (the camera's shift,
    // a different one each frame); these do not. All y-flipped as viewProjection is. viewProjectionNoJitter: this
    // frame's (what draws after the resolve use: the debug overlays); prevViewProjection: last frame's; taaReproject:
    // this frame's un-jittered clip position (device x, y, depth, 1) to last frame's clip, worked on the CPU in double;
    // taaJitter: xy the jitter in device units (2 / width a pixel), z 1: the resolve runs this frame
    mat4  viewProjectionNoJitter;
    mat4  prevViewProjection;
    mat4  taaReproject;
    vec4  taaJitter;
    // THE MOTION (ADR-0662): the depth prepass works out where each vertex was last frame, for the motion target.
    // motionRows: x where the moving draws' previous poses start in the instance rows (binding 24), y where the crowd's
    // start in its rows (binding 25) -- both uint bits -- z the sea's wave clock's step since last frame (s, float bits),
    // w the first crowd row with a joint palette (ADR-0691);
    // prevWind1/2: last frame's wind1/wind2 (the sway at last frame's clock)
    uvec4 motionRows;
    vec4  prevWind1;
    vec4  prevWind2;
    // LAMP SHADOWS (ADR-0667): x 1 when lamp_shadow.comp wrote this frame's mask (binding 26), which the scene pass's
    // prepassed surfaces read
    vec4  lampShadow;
    // THE RAIN'S NEAR LIGHT (ADR-0668): x 1 when rain_light.comp wrote this frame's picture (binding 27) of the probes'
    // and lamps' light on the rain sheets; rainRings: the sheets' radii (m, RainSystem), which ring a sheet pixel is
    vec4  rainLit;
    vec4  rainRings;
} g;
