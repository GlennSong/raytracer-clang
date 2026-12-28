# Distant buildings: a plan for review

Status: **draft, nothing built.** For issue [#217](https://github.com/GlennSong/raytracer-clang/issues/217). Glenn, 2026-12-28:
imposters for individual buildings and blocks, "so we can draw distant cities better", with "normal maps and reflection
maps etc so that they maintain a level of visual fidelity".

## What happens today

| Distance (`ci_town`, the islands) | What is drawn | How it looks |
|---|---|---|
| 0 - 300 m | the full building | right |
| 300 - 950 m | the *flat* building: the same walls, windows as flat panes | right; still reads as a city at 750 m |
| past 950 m | one plain box a building, one colour | a bar chart: no steps, crowns or windows by day |

The boxes are already merged into one mesh for each 250 m square of the city (two with glass), which is cheap to draw. That
part is good and stays. What is wrong is what the merged mesh holds.

One correction to the issue: it says the grammar already makes a coarse outline (`BuildingMesh::proxy`). It does not. That
is a box too (`shape_grammar.cpp`), and nothing reads it for this. A real outline has to be made.

## The idea

Past 950 m each building is **a simple 3D shape wearing pictures of itself**:

- **The shape** has the building's own steps, setbacks, roof and crown, in tens of triangles, not thousands. It is real 3D, so
  it is right from every side, from a hill or from the air, and it casts a right shadow.
- **The pictures** are taken once, when the city is baked, square on to each wall and roof of the shape.

Trees use flat cards with pictures from 24 directions (ADR-0193), since a crown has no walls. A building has large flat
walls, and a card would slide and blur along a straight edge as the camera moves. So: the tree's method for taking and
keeping pictures, but on a shape.

## What the pictures hold

| Picture | Holds | Why |
|---|---|---|
| Colour | wall and glass colour | the tower still reads as that tower |
| Surface | direction (normal), roughness, how metallic | the sun picks out ledges; glass shines and brick does not |
| Night | which windows can light, and their tint | the same windows after dark, in place of today's one shared grid |

**No picture of reflections.** The surface picture is enough for the live sky to reflect in the glass, at the right hour and
in the right weather. A baked reflection would show noon at sunset.

## Three distances

1. **Under 950 m**: as today.
2. **950 m to about 3 km**: the shape with its pictures, a building at a time, merged for each 250 m square.
3. **Past about 3 km**: the same shapes with the small steps dropped. Texture mipmaps already thin the pictures, so this
   needs no second set.

The change at 950 m crossfades over a band, as the trees do, so nothing pops.

A picture of a *whole block* is left out on purpose. The merged mesh already draws a square in one or two calls, so it would
save little, and it would lose the gaps between buildings that make a skyline look deep.

## Detail and memory

At 950 m one pixel of a 1080-line picture covers about 1 m of wall (60 degree view), so **half a metre a texel** is enough.

- An ordinary building (four walls 30 x 15 m and a 30 x 30 m roof) is about 11,000 texels.
- The tallest tower in `ci_town` (247 m) is about 160,000.
- `ci_town` has 199 buildings, so about 4 million texels: with three pictures at 4 bytes a texel, about **50 MB**.

These are sums, not measurements, and 50 MB is for one small town. A large island needs one or both of these:

- **Share walls**: buildings of the same style and size use the same pictures, tinted. How often that happens is not known
  yet; step 1 counts it.
- **Load by distance**: the pictures come and go with their 250 m square, as the near buildings already do.

Compressed textures would cut it to about a quarter, but I found no support for them in either renderer, so that is separate work.

## Steps

Each can be seen and judged by itself.

1. **Count.** For `ci_town` and an island: buildings, distinct walls, texels, megabytes. Decides how much sharing is needed.
2. **The shape.** An outline from the same floor plans and heights the building grows from, so the two cannot disagree.
   Shown with today's plain colours; this alone fixes the skyline's outline.
3. **The pictures**, taken from the *flat* building (what is drawn just nearer, so the change matches), kept with the bake.
4. **Drawing**: Metal and Vulkan read the pictures; the crossfade; the windows at night.
5. **Compare** at 750 m, 1.5 km and 3 km, by day, sunset and night, with the frame time and memory of before and after.

## Risks

- **The bake grows** in time and size, and this Mac's disk is small. `ci_town` first; no island is baked here.
- **Every city has to be baked again once** (a new lots tag), which needs Glenn's word.
- **Small roof things** (tanks, masts, signs) are in neither the shape nor square-on pictures. Tall masts and spires go into
  the shape; the rest is lost past 950 m.
- **Vulkan** cannot be checked away from the Linux machine.

## For Glenn to decide

1. Is the plan right: a simple shape with pictures, and no whole-block cards?
2. May the lots tag be raised, so every city is baked again?
3. Should steps 1 and 2 (the count, and true outlines in plain colours) come first by themselves?
