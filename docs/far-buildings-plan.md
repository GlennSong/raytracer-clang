# Distant buildings: a plan for review

Status: **the pictures are drawn in `ci_town` (2026-12-28, ADR-0800 and ADR-0801); whether cards are wanted past 3 km is for Glenn (see "Cards, measured").** For issue [#217](https://github.com/GlennSong/raytracer-clang/issues/217). Glenn, 2026-12-28:
imposters for individual buildings and blocks, "so we can draw distant cities better", with "normal maps and reflection
maps etc so that they maintain a level of visual fidelity".

## What happened before step 2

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
- **The pictures** are taken once, when the city loads, square on to each wall and roof of the shape.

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

## The distances

| Distance | What is drawn |
|---|---|
| 0 - 950 m | as today |
| 950 m to about 3 km | the shape with its pictures, merged for each 250 m square |
| past about 3 km | one **imposter** a building: a flat card with pictures from many angles, as the forest's trees have (ADR-0193) |

Agreed with Glenn on 2026-12-28. At 3 km an ordinary building is about 10 pixels wide, so a card's soft edges do not show. Its
pictures take about a fifth of the memory (an estimate) and hold the masts and roof things too. Nearer, a card would show doubled edges and
window rows as the camera moves round, and a shape of tens of triangles is as cheap, so the middle distance keeps the shape.

The two must not look different:

- both sets of pictures are taken from the same flat building, and lit by the same sun, sky and haze;
- masts and spires are in the shape as well, or they would appear as the camera moves *away*;
- each change crossfades over a band, as the trees do.

Where the card takes over is chosen by eye: one building drawn both ways, side by side, at 1, 2, 3 and 4 km, by day, sunset and
night. The nearest distance at which nobody can tell wins.

A picture of a *whole block* is left out on purpose. Cards for single buildings can be drawn together just as well, and the gaps
between buildings, which make a skyline look deep, still move as they should.

## Detail and memory

At 950 m one pixel of a 1080-line picture covers about 1 m of wall (60 degree view), so **half a metre a texel** is enough.

- An ordinary building (four walls 30 x 15 m and a 30 x 30 m roof) is about 11,000 texels.
- The tallest tower in `ci_town` (247 m) is about 160,000.
- `ci_town` has 199 buildings, so about 4 million texels: with three pictures at 4 bytes a texel, about **50 MB**.

Those were sums. **Counted** (`RT_FAR_COUNT=1` logs it): `ci_town`'s 199 shapes have 3.1 million texels, so 38 MB for three
pictures, or about 50 MB with their smaller copies for distance. That is for one small town, and an island needs more care:

- **Sharing whole buildings saves nothing**: 198 of the 199 are different. Single walls that match were not counted.
- **Load by distance** is therefore needed: the pictures come and go with their 250 m square, as the near buildings already do.

Compressed textures would cut it to about a quarter, but I found no support for them in either renderer, so that is separate work.

## Steps

Each can be seen and judged by itself.

1. **Count.** For `ci_town` and an island: buildings, distinct walls, texels, megabytes. Decides how much sharing is needed.
   *Done for `ci_town`. An island has not been counted: that needs its bake, which this Mac has no room for.*
2. **The shape.** An outline from the same floor plans and heights the building grows from, so the two cannot disagree.
   Shown with today's plain colours; this alone fixes the skyline's outline.
   *Done: 7,939 triangles for `ci_town`, where the boxes had 1,990.*
3. **The pictures**, taken from the *flat* building (what is drawn just nearer, so the change matches).
   *Done for `ci_town`: made at load in about half a second, so they are not kept with the bake. 76 MB.*
4. **Drawing**: Metal and Vulkan read the pictures; the crossfade; the windows at night. Then the cards past 3 km.
   *Pictures and night windows done, unseen on Vulkan. The crossfade was there already (ADR-0226). The cards are not made.*
5. **Compare** at 750 m, 1.5 km and 3 km, by day, sunset and night, with the frame time and memory of before and after.

## Cards, measured

Before writing them, a card was tried on paper (2026-12-28): 146 buildings of every recipe, drawn flat-on from between two baked
views, the two blended half and half as the trees' cards are, and set against the flat building from there.

| Views round | Edges off by, mean / worst | In pixels at 3 km | Shading off at 3 km |
|---|---|---|---|
| 8 (the trees' blend) | 2.6 / 3.3 m | 0.8 / 1.0 | 22% |
| 16 | 0.8 / 1.1 m | 0.25 / 0.35 | 10% |
| 24 | 0.9 / 1.4 m | 0.27 / 0.44 | 7% |
| 32 | 0.55 / 0.8 m | 0.17 / 0.24 | 7% |
| *the 3D outline* | *0.12 m* | *0.04* | *not measured* |

- **16 views round are enough** past 3 km. With three heights that is 48 pictures a building.
- At the same sharpness those take **18 times the picture area of the outline's own walls and roofs**. The guess above, that cards need a
  fifth of the memory, was wrong.
- The outline is already only about 40 triangles a building in `ci_town`, so a card saves next to nothing in drawing.
- What cards would add is the small roof things. What saves memory far off is **coarser pictures on the same outline**: 2 m a texel
  takes a sixteenth of 0.5 m, about 5 MB for `ci_town`.

Only level views were tried, and no correction for depth, which would lower a card's error and cost more to draw.

## Risks

- **Memory** on an island: its pictures have to come and go by distance first, so only `ci_town` has them.
- **Every city has to be baked again once** (a new lots tag; Glenn agreed on 2026-12-28). `ci_town` has been.
- **Small roof things** (tanks, masts, signs) are in neither the shape nor square-on pictures. Tall masts and spires go into
  the shape; the rest is lost past 950 m.
- **Vulkan** cannot be checked away from the Linux machine.

## Decided

Glenn, 2026-12-28: raise the lots tag, rebuild `ci_town` and try it.
