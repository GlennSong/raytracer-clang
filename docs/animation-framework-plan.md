# The animation framework: a plan

**Status: approved by Glenn, 2026-12-30. Steps 0 to 5 are done (step 1: ADR-0822, step 2: ADR-0823, step 3: ADR-0824, step 4: ADR-0825, step 5: ADR-0826; Natsumi's turn in step 3 waits for her files); steps 6 and 7 have a plan of their own, `docs/body-physics-plan.md`, approved the same day; its first four pieces are built, ADR-0827 to 0831.** Branch `claude/character-sandbox`.

## Why

Catherine can do one thing: play a recorded dance from start to end. Every one of her bones follows the recording, skirt and hair
included. She cannot look at you, keep her feet on a slope, sit on a chair, be pushed, or be walked around with a controller, and her
dance cannot be given to anyone else.

What Glenn asked for is bigger: take a rigged character and drive it in real time, by simulation and by a player's input, and record what
comes out as new animation. That needs a way for several things to move one body at once. The dance moves her legs, physics swings her
hair, and you turn her head.

This plan is that system. It has three ideas:

1. **Bones come in sets.** Everyone shares a core skeleton. Hair, skirts and zippers are sets of their own, added to it.
2. **A pose is built up in steps, always in the same order.** Each step does one job and hands the pose to the next.
3. **What moves what is data.** The engine knows how to swing, reach and blend. Tables say that her hair swings and her zipper hangs.

## Words used here

- **Bone, joint:** the same thing here. A skeleton is a tree of them, and moving one moves everything that hangs from it.
- **Rest pose:** the pose the body was modelled in. Every movement is measured from it.
- **Pose:** where every bone is at one moment. **Clip:** a recorded movement, poses over time.
- **Role:** the engine's own name for a bone ("forearm.L"), whatever the file calls it ("mixamorig:LeftForeArm").
- **Driver:** whatever moves a set of bones: a clip, physics, or a rule such as "look at the camera".
- **Layer:** a movement laid over another for part of the body, such as a wave over a walk.
- **Reach** (usually called IK, inverse kinematics): say where the hand should be, and the arm's bones are worked out from that. The
  opposite, turning each bone yourself, is called FK, forward kinematics.
- **Retargeting:** making a movement recorded on one body fit another with different proportions.
- **Ragdoll:** a body gone limp, moved by physics alone. **Motors** let its joints pull towards a pose, as muscles do.
- **Jolt:** the physics library the engine uses for everything that collides.

## Where it fits

```
 what decides            what moves the body: THIS PLAN             what draws it
 ----------------        ------------------------------------       ---------------------------
 the city's brain   ->   clips, layers, limits, reaches,       ->   her points moved on the GPU
 your controller         physics on hair and cloth                  (built, ADR-0821), then
 the studio                       = one pose a frame                shadows, rays and picture
```

It sits between two things that exist. It does not decide what a person does: that stays with the one brain, or with you. It does not
draw: once a pose is ready, the step built on 29 December moves her points to it, and nothing after that knows about bones.

## What we have already

The plan extends these. It does not start again beside them.

| Piece | Where | State |
|---|---|---|
| Skeleton, pose, clip | `src/engine/anim/skeleton.h`, `clip.h` | good as they are |
| Roles for a person's bones | `assets/scripts/rigs.lua`, 22 of them | body only: no fingers, no face |
| Fading from one movement to another | `KitBody::blend`, `kitAnimTo` | works; written for the low-poly people |
| An arm or leg reaching a point | `KitBody` (`aimLimb`, `reach`, `crouch`), `reachTo` in `block_body.h` | works; two copies |
| A limp body | `PhysicsWorld::addRagdoll` | ten blocks, no motors; the skeleton is laid over the blocks |
| Moving a detailed, textured body | `PosedCharacter`, `CharacterSystem` | plays one clip and nothing else |
| Hundreds of city people | the crowd shader | fast; 24 bones, no textures |

So there are three ways of posing a person today: Catherine's, the player's and the crowd's. The first two should become one, and that is
part of this plan (steps 2 and 6). The crowd stays separate because it poses hundreds of people entirely on the graphics card, but it
uses the same roles and the same clips.

**The phone app has done much of this on Catherine herself** (`~/git/virtual-set`): swinging hair, hanging zip pulls, a skirt that limits
her stride, falling with her muscles holding, sitting and getting up, looks and expressions. Its movements are data too
(`docs/moves-format.md` there), written in degrees and in shares of body height so they fit any size. It is Swift, for one figure on a
phone, so the code does not come across. The rules, the numbers and the order of the steps do, and it is what we compare against.

## Idea 1: bones in sets

Catherine has 220 bones that move her. They are not one lump:

| Set | Bones | Hangs from | Moved by |
|---|---|---|---|
| **Core: body** | 27 | the ground | clips, reaches, ragdoll |
| **Core: hands** | 40 | each hand | clips, hand shapes |
| **Core: face** | 42 | the head | expressions, speech, gaze, blinks |
| Skirt | 80 | the hips | the recording, or physics |
| Hair | 29 | the head | the recording, or physics |
| Zip pulls | 2 | the neck, and the skirt's hem | the recording, or physics |

The core is the 109 bones that Catherine and Natsumi share since today, with the same names and the same rest directions. Natsumi's
other 131 are a hat with its brim, bows, cords, hair and a skirt. A city person has 21 of the body bones and nothing else.

**What this buys:**

- **Nobody pays for what they lack.** A set exists only on a character that has it.
- **A set can sleep.** From across the street her face and fingers hold still and her hair follows her head stiffly. The bones stay in
  the model, but nobody works them out. That is the answer to "do all 208 have to be loaded and running". Far away she would become a
  simple version with about 24 bones, like a city person. That is a later job, because the crowd shader cannot draw textures yet.
- **A set changes driver by itself.** Her hair can swing by physics while her skirt still follows the recorded dance.

**Where it is written down.** `rigs.lua` already holds the body's roles. It gains the fingers, face and forearm twists, each marked with
its set. A character's own sets go in its `character.lua`, because they belong to its clothes and hair:

```lua
-- a sketch, not final
sets = {
  hair  = { bones = "Hair*",  on = "head", driver = "swing" },
  skirt = { bones = "Skirt*", on = "hips", driver = "cloth", rings = 4 },
  zips  = { bones = "Zip*",   driver = "hang" },
},
forearm_twist = 0.8,        -- how much of the hand's turn the forearm follows
```

No rest directions are copied into the engine. Each file carries its own, and the skeleton's version number travels with it. A dance made
for another version of the bones is then refused with a clear message, instead of quietly bending her face out of shape.

## Idea 2: one order of steps

Every frame, for each character seen close:

1. **Base movement.** One clip, or several mixed: a walk turning into a run, one dance fading into the next.
2. **Layers.** Movements for part of the body, over the base: a wave, an expression, a glance. What a layer does not name carries on.
3. **Physics on the body,** only when pushed or limp. Joints pull towards the pose so far, from firm to not at all.
4. **Limits.** No elbow bends backwards. A tight dress shortens the stride.
5. **Reaches.** Feet onto the real ground, hands onto the real thing, eyes and head towards what she looks at. Blinks come right after
   the eyes, because a shut eye is shut wherever it points.
6. **Helper bones.** The forearm twists follow the hand.
7. **Loose parts.** Hair, skirt and zips swing from where the body has ended up.

The result goes to the drawing step, and to the recorder if one is running.

The order matters. Feet are placed after the limits, so a short stride does not lift them off the floor. Hair comes last, so it swings
from where the head really is. The phone app arrived at nearly the same order.

**Timing.** Physics runs in fixed steps, and the picture is drawn between two of them. Clips are read at the exact moment of the picture,
as now. Whatever physics moves is blended between its last two steps, as the engine does for every other moving object.

**What lives where.** Each step is C++ and knows no character by name. Which clips, layers, limits and drivers a character has is Lua.
So is the choice of what to play when: "over 2.2 m/s, run" is a table row, not an `if`.

## Idea 3: movement that fits other bodies

Two characters on the shared skeleton have the same rest directions, so **turns can be copied as they are**. Three things cannot:

- **How far the hips travel** is scaled by leg length.
- **How far the lips, cheeks, brows and tongue slide** (up to 11 mm) is scaled by the size of the face.
- **Where hands and feet land** is put right by a reach. Shorter arms on the same turns miss the hip they should rest on.

The city people have other rest directions, so a movement going to or from them is converted once, when it loads. The music-video session's
formula covers bones that point another way in the same pose. The city people were also modelled in another pose, arms hanging and not
straight out, so their arms are lined up first (ADR-0824).

Clips meant for sharing hold only the core. The skirt and hair bones in Catherine's dance mean nothing to anyone else.

## Loose parts and physics

Everything that collides in this engine is a Jolt body, and that rule should hold here. The Jolt version we have can do all three kinds,
though our own layer over it (`PhysicsWorld`) has no cloth, strands or motors yet and would gain them:

- **Zip pulls:** a small weight on a joint. The easiest, so first.
- **Hair:** strands held near their styled shape, pushed aside by the shoulders and arms. Ten locks of two or three bones.
- **Skirt:** cloth held near the body. Her 80 bones are already a net, four rings of 20 round her hips, so each follows a point of
  the cloth. The thighs push it from inside.

The recorded dance keeps its recorded skirt and hair until the live ones look as good. Both stay available, and `character.lua` chooses.

**The risk is here.** Cloth on a fast dancer can jitter, or let a leg through. The phone app does her hair with simple springs and no
physics library, and that looks good. If Jolt cannot match it, springs are the fallback. That would be an exception to "one physics
model", so it would need a written decision first.

**How it went (step 5).** Jolt does all three, so no exception was needed. The body she touches herself with is made from her own skin, one
solid piece a bone. A set in `character.lua` that says `hangs` or `soft` moves by physics; without that it goes with the clip. A level can
also ask for the recorded one (`"recorded": true`), which is how the two dance side by side.

## The studio and recording

There are two different sets of handles, and they should not be mixed up. **Bones** move the skin. **Controls** are what a person grabs:
a hand target, a foot target, a look-at point, a slider for a smile. In Blender the control rig is a second skeleton of about 610
bones. In the engine a control only sets a reach, a layer or an expression, and steps 1 to 7 do the rest. So grabbing her hand in the
studio, a script reaching for a door and a controller stick all go through the same code.

**Recording** saves the finished pose of the sets you choose, every step, as an ordinary clip. You could record the body from a
controller, play that back, and then record only the head over it. The clip is written as glTF, so Blender can open it.

The studio lives in the Qt editor: a timeline, handles on the character, and record. This replaces steps P1 and P4 of
`character-posing-plan.md`, written in July before any of this existed.

## The order of work

Each step ends with something to look at in `editor_app`, and is checked before the next begins.

| | Step | What you will see |
|---|---|---|
| 0 | **Bring Catherine and her dance onto the shared bones** | the same dance, looking the same, with her eyes closing properly |
| 1 | **Bone sets.** Roles for hands and face; each character's own sets; the version check | her skeleton drawn over her in one colour a set, and each set switched on and off |
| 2 | **The steps, with clips, fades and layers.** `PosedCharacter` plays through them | she dances while her head and eyes follow the camera, and she blinks |
| 3 | **Sharing movement** | a city person dances Gabriela beside her, and she walks with a city person's walk |
| 4 | **Limits and reaches** | she stands with both feet on a slope and on a step, and puts a hand on a rail; her dress shortens her stride |
| 5 | **Loose parts:** zips, then hair, then skirt | the same dance twice, recorded and live, side by side |
| 6 | **Physics on the body.** The ragdoll made from the bones, with motors; the player moves onto the same steps | push her and she catches herself, or goes down; the ten blocks are deleted |
| 7 | **Your controller** | you walk, run, turn and sit her |
| 8 | **Recording, then the studio** | a take of your own, played back, changed and saved |

**Step 0** needed no new files from anyone. `tools/standard_character.py` puts together three that exist: the old phone file for how she
looks, the newest master (v11) for the shared bones and how her skin follows them, and the phone's new file (`gabriela-1-v19.usdz`) for the
dance. Over 90 moments of the dance, every bone the two versions share is within 1.1 mm of where it was. Her eyelids follow the new bones and
still close fully. The largest change to her surface is 16 mm, in a few points at the front of the dress just below the waist. She replaced
the old Catherine on 2026-12-30; the old pair is kept beside her (`catherine-old-bones.glb`, `gabriela-1-old-bones.glb`). The music-video
session is making one lighter version of her, and of Natsumi, for the engine and the phone to share.

**The rest of Gabriela and the song** can go in any time after step 0. I suggest after step 2, because fading is what will join the three
parts, and the song needs the same clock as the clips.

**Step 6 is the largest and the riskiest,** because the player's climbing, swimming and driving all rest on the ten blocks. It should be
planned again on its own when we get there. If it has to wait, step 7 does not depend on it.

## How each step is checked

- **By numbers:** a clip played through the new steps with nothing else switched on gives exactly the pose it gives today. Joints stay
  inside their limits and bones keep their lengths. A foot that should be planted stays within a few millimetres.
- **By eye,** in the editor: before and after, in the same pose.
- **By speed:** the time to build a pose is measured with every set awake and with the face, fingers and loose parts asleep. I have no
  number for the full list yet. Moving her points and updating her for the rays takes about half a millisecond today.
- **The city stays the same:** `ci_town` must look and run as it does now after every step.

## Decided by Glenn, 2026-12-30

1. **The order is the one in the table.** Hair and skirt come before the controller, because they matter more to how she looks.
2. **A city person gets the dance first** (step 3), then Natsumi. A city person is ready now, and is the harder test because the bones
   differ. Natsumi has to be imported first, with 131 bones and 25 materials of her own.
3. **We build it ourselves.** ADR-0072 said to think again about a library called ozz-animation once we needed blending trees, sharing
   between bodies, or serious reaching, and we now need all three. Glenn: "I think ozz might introduce things we already have and I don't
   want duplicate loaders and systems". We already have a loader, clips, blending and reaching that work.

## Not in this plan

- More bones, or textures, for the city's crowd.
- The simple far-away Catherine.
- What characters decide to do: that is the brain's.
- Vulkan and the web, where a detailed character still stands still.
- Muscles and skin that bulge or fold by themselves.
