// THE PROCEDURAL SURFACES AGAIN, FOR WHAT A RAY HITS: shaders/vulkan/surfaces.glsl is loaded a second time between this
// file and hit_surfaces_close.metal, under a name of its own and at each surface's average -- a ray's hit has no size on
// the screen, and Metal has no derivatives outside a fragment.
#undef SURF_FWIDTH
#define SURF_NO_DERIVATIVES
namespace hit_surfaces {
