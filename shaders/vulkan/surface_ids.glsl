#ifndef SURFACE_IDS_GLSL
#define SURFACE_IDS_GLSL
// THE SURFACE IDS the shaders name (renderer.h's RenderMaterial::Surface), once for both renderers and the C++ that picks
// their stages: macros only. tests/test_surface_maps.cpp holds them to the engine's.
#define SURF_ROADMARKINGS 11u
#define SURF_WATER 12u
#define SURF_TERRAINGROUND 13u
#define SURF_TERRAINLAYERS 19u
#define SURF_RIVER 20u
#define SURF_RAINDROP 23u
#define SURF_RAINSHEET 24u
// The roads'. "Mesh UV": what the mesh itself says of where a point lies on its road, in metres.
#define SURF_CARRIAGEWAY 26u   // Carriageway: a street's asphalt. From its nearest kerb, and out from the nearest repair: both off its kerb map
#define SURF_KERBEDWALK 27u    // KerbedWalk: its sidewalk. In from its kerb, and along it
#define SURF_ROADPAINT 28u     // RoadPaint: lines, bars and arrows
#define SURF_FREEWAY 29u       // Freeway: a freeway's or a ramp's asphalt. From its lane's middle, and along the lane
#define SURF_SHOULDER 30u      // RoadShoulder: the hard shoulder. Out from the lanes' edge, and along the road
#define SURF_CARPARK 31u       // CarPark: a car park's asphalt and its lines. From its aisle's middle, and along the aisle
#define SURF_ROADS_FIRST SURF_CARRIAGEWAY
// THE KERB MAP (kerb_coords.h's kKerbMapFrom and kKerbMapTo): the metres from the kerb its 0 and its 1 stand for
#define SURF_KERBMAP_FROM (-1.5)
#define SURF_KERBMAP_TO 6.0
#define SURF_NO_REPAIR 100.0   // metres: no repair near
#define SURF_ROADS_LAST SURF_CARPARK
// which plain surface each is under the wet: asphalt (7) or paving (8). wetness.lua's tables end at 23. (Road paint holds
// a puddle as the asphalt under it does, but takes the wet as the paint it is: SURF_POOLS_AS.)
#define SURF_WETS_AS(id) ((id) == SURF_KERBEDWALK ? 8u : ((id) == SURF_CARRIAGEWAY || ((id) >= SURF_FREEWAY && (id) <= SURF_CARPARK)) ? 7u : (id))
#define SURF_POOLS_AS(id) ((id) == SURF_ROADPAINT ? 7u : SURF_WETS_AS(id))
// WHICH LIT STAGE SHADES A SURFACE (ADR-0817): a PLAIN one, on a material with none of the flags below, needs nothing of
// the ground's, the water's, the grass's, a far tree's or the rain's own code, and may be drawn by a stage without it. Every
// surface is in one list or the other (a test looks); one in neither gets the whole stage.
#define LIT_PLAIN_SURFACE(id) ((id) <= SURF_ROADMARKINGS || ((id) >= 14u && (id) <= 18u) || (id) == 21u || (id) == 22u || (id) == 25u || ((id) >= SURF_ROADS_FIRST && (id) <= SURF_ROADS_LAST))
#define LIT_WHOLE_SURFACE(id) ((id) == SURF_WATER || (id) == SURF_TERRAINGROUND || (id) == SURF_TERRAINLAYERS || (id) == SURF_RIVER || (id) == SURF_RAINDROP || (id) == SURF_RAINSHEET)
#define LIT_WHOLE_FLAGS ((1u << 17) | (1u << 24) | (1u << 25))   // RenderMaterial's FLAG_GRASS, FLAG_IMPOSTOR_VIEWS, FLAG_TERRAIN
#endif
