# Catherine in the engine: the first rigged, textured character

Branch `claude/character-sandbox`, cut on 2026-12-29 from `claude/charming-volta-yi8nq5` (the Mac renderer work, which is
not in `main` yet).

**The goal of this first piece:** open a scene with a floor, the physical sky, a camera you can fly freely, and Catherine,
textured and lit, dancing Gabriela. Nothing else: no room, chair or menu (Glenn, 2026-12-29: "really minimal").

Words used here:

- **Rig / bones:** the skeleton inside a character. Moving a bone moves the skin attached to it.
- **Skinning:** working out where every point of the skin goes for the current pose of the bones.
- **UV map:** which spot of a flat picture belongs on which spot of the model. Without it a model has no textures.
- **Normal map:** a picture that makes a smooth surface catch light as if it had fine relief.
- **glTF (`.glb`):** the 3D file format the engine reads.

## What was measured (2026-12-29)

A trial export of the Gabriela dance, read by the engine's own importer (`loadSkinnedModel`):

| | |
|---|---|
| Size | 66,978 triangles, 49,591 points, 15 materials, 208 bones |
| Dance | 60.5 s, every bone read |
| Rest pose | exact; every point is attached to bones |
| Posing her on the processor | about 3 ms a frame on one thread, on a very busy machine |
| Pictures | 3 files shared by all 15 materials: colour, normal, and roughness with metal |
| Height in the file | 1.0, so the scene has to scale her. The phone app makes her 6'0", plus 4.5% for her cap |
| Facing | the engine's forward, +Z |

Catherine's Blender master had no UV map or pictures. `~/Blender/Catherine/master/catherine-master-v9.blend` now has both.

## What the engine lacks

1. **The importer drops her UV map and pictures.** It keeps one flat colour per material (`src/engine/anim/skin_import.cpp`).
2. **Nothing draws one animated character.** Animated people exist only as the city crowd, limited to 24 bones on the
   graphics card, and the crowd stores the bone numbers where a UV map would go, so a crowd person cannot have pictures.
3. **Its materials are colour, roughness and metal only.** Light inside skin, a coat of lacquer and the stretched highlight
   of hair do not exist in the Metal shaders (`shaders/metal/lighting_surface.metal`). See "Her materials" below.

## The steps

Each is checked on its own before the next. **Steps 1 to 3 are built (2026-12-29):** she stands in the scene, whole and
textured, in the editor. **Step 4 has its three effects,** the clear coat with its reflections, the hair's
highlight and the light inside her skin. What is left of it is fine-tuning them together.

To see her: `./build-viewer/editor_app assets/levels/labs/character_lab.json`. The physical sky runs in Play only; while
editing, the editor shows its own still sky. In Play, `F` frees the camera. If the view spins by itself in Play, macOS is
not letting the editor re-centre the mouse: allow the app you started it from under Privacy & Security > Accessibility.

1. **Export script** (`tools/`): from Blender to `.glb`. The character and each dance are separate files, so a dance can be
   used by another character with the same bones, and the slow part (60 s for the dance) runs only when a dance changes.
2. **Importer:** read the UV map, work out the tangents normal maps need, and read materials through the engine's existing
   `CpuMaterial`, not a second material type. Test: a small made-up textured character, no private files.
3. **The scene**, `assets/levels/labs/character_lab.json`: a solid floor, the physical sky at a fixed clear morning, a player
   start, and Catherine standing still. The first time she can be looked at, in `editor_app`.
4. **Her materials** (below), judged while she stands still under the sky.
5. **Moving her** (built on Metal, 2026-12-29, ADR-0821). A compute pass on the graphics card poses all her points once a frame
   into an ordinary mesh. Shadows, reflections and the main picture then draw that mesh like any other, so none of them need to
   know about bones. All 208 bones, no 24- or 32-bone limit. The crowd's path stays as it is.
6. **The dance.** Its first part plays and repeats (`gabriela-1.glb`, the last pose held for two seconds). Her face is in it too:
   her eyelids, eyes, jaw, lips and brows are bones like the rest. Still to come: the other two parts, and the song.

## Her materials

Glenn, 2026-12-29: new Metal shaders may be needed for skin, hair, leather, plastic, gold and eyes. Three new effects cover
them, written once in the shared lighting code, with each material choosing its amounts:

| Effect | What it does | Used by |
|---|---|---|
| **Clear coat** | a second, sharper reflection on top of the colour, as lacquer has | leather (half strength), the visor's plastic (full), eyes (full, very smooth) |
| **Stretched highlight** (anisotropy) | the shine runs as a band across the strands instead of a round spot | hair |
| **Light inside the skin** (subsurface scattering) | light enters, spreads and comes out redder, so the edge of a shadow is soft and warm | skin, hands, eyelids |

- **Gold needs no new shader.** It is a plain metal, which the engine has. It needs something to mirror: the sky and the floor.
- **Eyes** start with the coat. Depth behind the clear front of the eye comes later, if they look flat close up.
- **Stockings** were not on Glenn's list, but the phone app has a small shader for them (more thread seen toward the edges).
- **Starting amounts** are the phone app's, which Glenn has seen: `Finish.swift` and `docs/rendering-notes.md` in `virtual-set`.
- **Skin: go gently.** Those notes say more than a little light inside the skin "turned her thin face green", and it is off by
  default there. Blender's formula look showed the same tint round her mouth on 2026-12-29. Likely cause: she is 1.0 tall in
  the file, so a distance meant for a life-size face is nearly twice as deep. In the engine it is set in real millimetres.
- **One shader, not six** (Glenn, 2026-12-29: "We should not dupe shaders if we can help it"). The three effects are terms added
  to the one lit surface function (`shaders/metal/lighting_surface.metal`), each skipped when its amount is zero. There is no
  skin shader, hair shader or leather shader, and no second copy of the lighting for characters.
- **Ray-traced reflections on the metal and the plastic** (Glenn, 2026-12-29) come from the engine's own reflection rays
  (`shaders/metal/ray_reflect.metal`). They already start from every surface smoother than 0.3 within 150 m
  (`raytrace` in `assets/scripts/lights.lua`). Measured from her pictures: gold 0.24 and black patent 0.15 qualify as they are,
  eyes are right at 0.30, and leather (0.40) does not. A clear coat is smoother than what it covers, so the rays must be
  sent by the coat's roughness, which is part of the clear coat's work.
- **The clear coat is built (Metal, 2026-12-29).** Any glTF model's coat is read from its file (`KHR_materials_clearcoat`); a
  character's `materials` table can set another. Hers sets the phone app's half coat of roughness 0.25 on the dress and
  leather and none on the hair; the visor's and the eyes' full coats come with the file. A coated pixel's one ray is its
  coat's. At 0.25 the rays give only a small part of the leather's reflection, because they fade out toward 0.3; at the 0.12
  her Blender file has, they give more and the shine is tighter. The gold, at 0.24, gets little from them for the same reason.
- **Bounced light (GI) is on in her scene (2026-12-29),** from light probes half a metre apart instead of a street's 2.5 m. It
  first did nothing: rays pick what they meet by draw class, and a level's plain boxes had none, so her floor was in no
  reflection and bounced no light. The level loader now gives every plain shape a class. On a grey floor under open sky the
  effect is slight; beside a sunlit wall it is plain to see.
- **The hair's stretched highlight is built (Metal, 2026-12-29).** Her hair cannot use the picture's own direction, as the
  phone app does: its pieces are packed into one picture at all angles, so the highlight would run the wrong way on about a
  quarter to a third of it. The export reads which way the painted strands run and writes it beside each vertex (`_STRAND`;
  name the hair's material when exporting), and any model that has it can use it. Of neighbouring vertices, 94 % agree within
  30 degrees and 1 % still point opposite ways. The phone's amounts (roughness 0.9, stretch 0.6) spread the light too thin to
  see, so hers are 0.5 and 0.8: a hair is smooth along its length. What it mirrors of the sky is bent the same way.
- **A bug that came to light with it:** with no direction in the model, the shader works one out from the screen, and it came
  out exactly backwards, so bumps were dents. Tree bark used the same few lines and is right on Metal now too (hard to tell
  on an oak's trunk). Vulkan has the same lines (`derivedNormal` in `shaders/vulkan/mesh.frag`), not yet checked there.
- **The light inside her skin is built (Metal, 2026-12-29).** Light goes into skin and comes out a little further on: 3.7 mm for
  red, 1.4 for green and 0.7 for blue, as measured on real skin. So where the surface curves away from the sun, red reaches a
  little way into the shade and the edge turns warm and soft: the jaw, round the nose and lips, the ear. The shader needs how
  sharply the surface curves, which it gets from how fast the mesh's normal turns. Fine bumps blur by the same distances. She
  is life-size in the scene, so the real numbers are right as they are, and nothing turned green. It is gentle on purpose; at 3
  times the distance her triangles begin to show. Not done: light through a thin part from behind (an ear against the sun),
  and the edges of shadows cast on her, which the shadow map should already blur by more than a few millimetres (not measured).
- **Her colours were all too light, and are right now (2026-12-29).** Glenn saw it: her dress is a darker navy. A picture file
  stores colour on a curve (sRGB) and the renderer read the numbers as amounts of light, so a navy came out mid blue and the
  black visor grey. The offline path tracer had always decoded them. Now a model's colour pictures go up through
  `uploadColorTexture`; its normals and roughness, and all the engine bakes itself, are plain numbers and go up as before.
  Left as it is: a prefab model read from a file (`model_file.cpp`) still takes a picture's numbers as they are, and
  `glb_export.cpp` writes ours the same way, so the two agree with each other but not with Blender. No shipped model has one.
- **Reflections and bounced light see her pictures (Metal, 2026-12-29).** A ray took a material's one colour, roughness and
  metalness and no picture, and hers are all in pictures, so a mirror beside her showed a statue of bare metal. Now it reads
  the pictures too (ADR-0820). On herself it is a small change: most of the grey on her shoulder is the floor, mirrored.
- **Her visor and gold are ray traced (Metal, 2026-12-30).** The visor was already. Gold (roughness 0.24) got a tenth of its
  reflection from the rays, and came out silver where it did, because the engine kept how much a surface mirrors but not in
  what colour. It keeps both now, for every metal in every scene. Her badge shows in her visor where it should.
- **The amounts are data**, by material, in the character's own file; no shader or C++ names "skin" or "Catherine". The
  material flags are full (all 32 used), so the amounts travel with the per-draw settings (`DrawUniforms`).
- **Metal first**, written by hand as decided on 2026-12-22. Vulkan and the web draw the plain material until they are ported.
- One effect at a time, each with a before and after picture of the same view. `ci_town` must look and run the same.

Afterwards, not part of this: driving her (walk, run, sit), and the animation studio (posing with IK and
FK, look-at for head and eyes, recording in layers).

## What stays out of git

- **Her model (Glenn's decision, 2026-12-29) and, assumed the same, the song.** The script writes them to a git-ignored folder. Without them the scene still
  opens, with a log line saying what is missing.
