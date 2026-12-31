# A body with weight, and walking her around: the plan for steps 6 and 7

**Status: approved by Glenn, 2026-12-30 ("I'm okay with the plan so far"). Piece 1 is built (ADR-0827).** It details steps 6 and 7 of `docs/animation-framework-plan.md`,
which asked for a plan of its own here. Branch `claude/character-sandbox`.

## Why

Catherine moves well, but nothing can move *her*. Walk into her and you meet an invisible upright capsule. Throw a crate at her and she
dances on. And you cannot walk her around: the player is a different person, posed by different code.

Glenn, 2026-12-30: "I think having actual physics on her and then a character controller might help?" Yes, and in that order. The two steps
turn out to be closer than the first plan had them:

- **There is already a controller.** `PlayerBody` (`src/engine/player/`) reads your keys and gamepad and walks, jumps, climbs, swims and
  falls. It moves a capsule and does not care what is drawn on it. Writing a second one for Catherine would break the rule of one model.
- So "a controller for her" means **letting her be the player**. Moving the player onto her steps, which the first plan had in step 6, is
  the same job as step 7. The first plan says step 7 does not depend on step 6. That is only half true, and this plan corrects it.
- **The city player matters as much as Catherine.** Glenn: "that player controller should still work for the city player as well... and catherine
  may not be that player, but that city player might have to become like her?" That is the plan. The city player keeps their looks and their
  simpler skeleton of 21 bones. They get what she has under the skin: solid pieces, muscles, feet that find the ground.

So this plan does three things in order: her body gets weight, you walk her, and then the old way of posing the player goes.

## Words used here

- **Capsule:** the upright pill shape the engine uses for a person when it asks "can they stand here, can they pass".
- **Limp body** (usually called a ragdoll): the body as solid pieces joined at the joints, moved by physics alone.
- **Muscles** (Jolt calls them motors): each joint pulls towards the pose the movement wants, with limited strength. **Firmness** is that
  strength: 1 is as hard as a person can, 0 is limp.
- **Reach:** say where the foot should be, and the leg's bones are worked out from it (built in step 4).
- **The ten blocks:** the old body. Ten boxes stand for a person, and a skeleton is laid over them (`block_body.h`, `kit_body.h`).
- **Jolt:** the physics library behind everything that collides in this engine.

## What there is to build on

| Piece | State |
|---|---|
| Her body as solid pieces, cut from her own skin (step 5) | 15 pieces. No head, feet, belly or ribs yet; only her hair and skirt touch them |
| A limp body in Jolt (`PhysicsWorld::addRagdoll`) | works, made of boxes, no muscles |
| Muscles | Jolt has them, on the kind of joint we already use; our layer over Jolt does not pass them on yet |
| Feet and hands reaching a point (step 4) | works |
| Fades, layers, borrowed movements (steps 2 and 3) | work; she can already walk and run with a city person's clips |
| How hard a hit has to be before the player goes limp | one rule for every way of moving (`PlayerBody::impact`) |
| Falling with her muscles holding, and getting up | in the phone app, as data (`moves.json`, "falls" and "get up") |

## The idea: physics takes her only when it has to

There are two ways to give a character physics.

- **Always.** Every step, muscles alone move her. Then every movement is a little late and a little soft, the dance included, and she pays
  for it all the time.
- **When something happens.** She follows her movement exactly, as now, with her solid pieces carried along. A push hands the pieces to
  physics in the pose and at the speed they have. When she is steady again, she is handed back.

I recommend the second. The dance stays exactly the dance, and a character nobody touches costs what she costs today.

She is then always in one of five states:

1. **Moving.** The movement has her. Physics follows.
2. **Shoved.** Physics has her and her muscles are firm. She rocks, puts a foot out if she needs to, and goes back to 1.
3. **Falling.** Her muscles brace, then give way as she lands. She is not a sack.
4. **Lying.** At ease, or limp if she was hit hard enough.
5. **Getting up,** and back to 1.

After a push she goes on from where she ended up. She does not slide back to where the movement would have had her.

**How she catches herself.** Her weight is heading for some spot on the floor, which follows from where it is and how fast it moves. If that
spot is between her feet, she only sways. If it is outside them, she puts a foot there. If it is further than she can step, she falls.
Her tight dress already limits her stride to 30 degrees, so she is easier to knock over than someone in trousers, without a rule that says so.

**One honest limit.** Standing up by muscles alone, with nothing else holding her, is a research problem, and I do not propose to solve it. While
at least one foot is planted, a force holds her hips up as her legs would. It is capped at what legs can push, and it is gone the moment she
falls or leaves the ground. I say so here because this project does not allow fakes: this is a simplification, and it will be written in the decision
record as one.

**What is data.** Each solid piece's share of the weight, how far each joint goes, how firm she is in each state, and the braced, landing and lying
poses go in Lua, beside `rigs.solids`. The phone app's numbers are the starting point. A new character with the shared bones gets
all of it by having them; `character.lua` says only what is different about that one.

## The order of work

Each piece ends with something to look at and is checked before the next. Where the last column is bold (pieces 4, 5 and
8), I would stop for you to look.

### Part A: her body gets weight

| | Piece | What you will see |
|---|---|---|
| 1 | **The solid pieces become a whole body.** Head, feet, belly and ribs are added. Every piece gets its weight, and every joint its limits. One set of pieces serves her hair, her skirt and her falls | a command drops her, and she lands in a believable heap with her skirt and hair on her. A city person too |
| 2 | **Muscles.** Physics takes over in mid-movement and gives her back, with no jump either way | the dance twice, side by side: one plays it, the other does it with her muscles |
| 3 | **Pushes.** Sway, step, or fall, braced as the phone app has her | you walk into her, throw crates at her, and hit her with a car |
| 4 | **Getting up,** from her front and from her back | **she gets up and goes on with what she was doing** |

### Part B: you walk her

| | Piece | What you will see |
|---|---|---|
| 5 | **The player can be any character,** named in the level. On foot first: stand, walk, run, turn, jump, land, crouch, in third person. Which movement plays at what speed is a table in Lua. The city player goes first, because there is a "before" to compare with; then Catherine | **you walk the city player, and then Catherine, around a small course with a slope, steps and crates** |
| 6 | **Pushes reach the player,** through the one rule for hard hits that is there now | you run into things and stumble; a car floors you |

### Part C: the old way goes

| | Piece | What you will see |
|---|---|---|
| 7 | **The player's other ways of moving,** a group at a time: walls, ledges and ladders; swimming; parachute, wingsuit and rope; boards; swing and bars; seats and driving; the arms in first person | each looks as it does now, or better, on the usual player. Catherine can do them too |
| 8 | **City people who are knocked down** use the same body. The old limp body, the ten blocks as a pose, and `KitBody` are deleted | **the city as before, with that code gone** |

Part C is the largest. Those poses and the old limp body are about 1,500 lines of C++ in four files today, with angles written into the code. The
poses move out of it: they become entries in a Lua table plus reaches for the hands and feet, in the same form as her falls: degrees from standing straight.

**Not everything called a block can go.** The far crowd and some seated and lying figures are *drawn* with the same ten shapes
(`procgen/person.cpp`, `procgen/vehicle/occupant.cpp`, `city_meshes.cpp`). That is a cheap shape for a distant person, not a second way to pose
one near you. The first plan said "the ten blocks are deleted"; what goes is the blocks as a body and as a pose.

## What could go wrong

- **Her thighs touch.** In so tight a dress the solid pieces of her legs may overlap as she stands. Physics pushes overlapping things apart hard. Pieces
  that touch in the modelled pose will therefore ignore each other. Piece 1 exists partly to find this out early.
- **The skirt during a fall.** It was tuned on a dance. A fall is faster, and the floor is new to it: today her skirt and hair meet only
  her own body. They will have to meet the floor, or they will sink into it when she lies down.
- **Muscles that shake.** Strong muscles on light pieces, such as hands, tremble in every physics engine. Piece 2 measures that before
  anything is built on it.
- **Other platforms.** Moving a detailed character is built on Metal only. The player has to keep working on the web and on Vulkan. The usual player has
  about 1,500 points and is already moved on the processor there, so that way stays for bodies that small. Catherine, with 49,591, will still
  stand still there.
- **The player moves differently.** The capsule and all its rules stay as they are, and the test that replays a scripted run through the movement
  lab (`test_player_trace.cpp`) has to give the same answers after every piece. Only the time spent limp may change.

If piece 2 or 3 does not look good, Part B can still go ahead: walking her needs her steps, not her muscles.

## How each piece is checked

- **By numbers:** no joint past its limit, no bone longer or shorter, nothing under the floor, no jump at a handover. With nobody touching her, the
  pose is exactly today's. The push that makes her step and the push that floors her are tests, so later changes cannot move them unnoticed.
- **By eye,** in `editor_app`, in one small level that grows with the pieces: `character_push_lab.json`.
- **By speed:** measured in pieces 1 to 3. I have no number yet. For comparison, her hair, skirt and zips take 0.24 ms a step.
- **The city:** the usual city tests after pieces 6 and 8.

## One model of each thing

- **Physics:** Jolt, behind `PhysicsWorld`. The limp body it has gains muscles and pieces of any shape; no second one is written.
- **Her solid pieces:** the one list in `rigs.lua`, used by hair, skirt and falls alike.
- **The controller:** `PlayerBody`, which exists.
- **A pose:** `PosedCharacter`. The other near-person pose, `KitBody`, is on the duplicate list today and comes off it in piece 8. Until then both are
  there, as they are now, and nothing new is built on the old one.
- **Roads:** nothing here touches them.

## Settled with the plan, 2026-12-30

Glenn accepted these as I had put them forward, and expects to learn as we go: "I guess we'll find out." So any of them can be changed.

1. **The order.** Her body, then walking her, then the rest of the player. (The other way, walking her first, gets a controller sooner but leaves
   her a statue to everything she bumps into.)
2. **How fast she goes when you play her.** The player's ordinary pace is 6 metres a second, a hard run. With her stride held to 30 degrees she cannot do that
   without her feet sliding. So a character's speed follows from its own stride, and Catherine is slower than the usual player. (The other
   way is to let her stride open further when she runs. In step 4 that pushed her thighs out through the dress. Her skirt has moved by physics
   since then, and I have not tried a wider stride with it.)
3. **First person.** She is third person only to begin with. Her own arms in first person come in piece 7.

## Not in this plan

- Her hands pushing her skirt, and two people's hair or clothes touching.
- Fighting, carrying someone, or being dragged.
- Sitting down on any chair by herself, as she does in the phone app. Piece 7 gives her the player's seats only.
- What she decides to do. That belongs to the one brain.
- Recording what you do with her: step 8 of the first plan, next after this.
