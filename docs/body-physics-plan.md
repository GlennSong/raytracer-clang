# A body with weight, and walking her around: the plan for steps 6 and 7

**Status: approved by Glenn, 2026-12-30 ("I'm okay with the plan so far"). Pieces 1 to 4 are built (ADR-0827; ADR-0828; ADR-0829 to 0831 for pieces 3 and 4). Glenn tried piece 4 on 2026-12-31: "It seemed to work pretty well."
The part on balance, reflexes and senses (pieces 4a to 4d, and 9 and 10) was added that day at his request, and he settled its two open questions. 4a is built (ADR-0832). Glenn tried it the same day: "I see it working."** It details steps 6 and 7 of `docs/animation-framework-plan.md`,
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

## Balance, reflexes and senses

*Added 2026-12-31. Not built.*

### What is wrong now

Glenn, after trying pieces 3 and 4: "I know her muscles rubber band her back into the dance routine, but I feel like if I shoot her in the midsection she might stumble backwards from it. Or if
I were to kick her from the side she might stumble away from me in some way based on how her feet are oriented on the ground ... Is balance something we factor into the equation? I'm not
saying we should make special case code to handle these."

It is factored in, but measured against the wrong thing. She works out where her weight is heading, and compares that with **where the dance would have it**, not with where her feet are. The plan above said "between her
feet"; what I built in piece 3 is not that, and I should have said so then. Three faults follow from it:

- **The rubber band.** The force that holds up her hips (the *hold*, ADR-0828) also pulls them back to the dance, with up to 0.8 of her weight, and stops her turning with up to 300 N m. It never asks
  whether her feet could push that hard. They mostly could not: with the edge of her foot 10 cm from under her weight, feet can push her back with about a tenth of it.
- **How she stands makes no difference.** Feet together or wide apart, she is equally steady in every direction. Her feet are only looked at to choose which one steps first.
- **She falls for the wrong reason:** because her hips are too far from the dance, not because nothing could save her any more.

### Words used here

- **Footprint:** the outline drawn around the parts of her soles that touch the ground. On two feet it is both soles and the floor between them; on one foot, just that sole.
- **The dot:** the spot on the floor her weight is heading for. It follows from where her weight is, how fast it moves and how high it is.
- **Reflex:** what a body does by itself, knowing only itself. "I am tipping, so a foot goes out."
- **Decision:** what a person does because of the world, or of what they want. "Somebody is running at me, so I step aside."
- **N m** (newton metre): how hard something twists. **N s** (newton second): how big a push is.

### The one rule

Glenn, 2026-12-31: "the dance mocap is a suggestion for how the body should move but then actuators/muscles act pull and push joints to do the motion allow for real dynamic motion to be considered ... so the mocap is just a layer
and there are corrections based on physically based movement that use sensors, weight distribution, and balance as factors." (*Mocap*, motion capture: a movement recorded from a real person.)

**Whatever brings her back has to come through her feet.** The dance is what she is trying to do. Her feet and her weight decide how much of it she can do just now. No code anywhere knows
about "shot in the stomach" or "kicked from the side".

1. **The hold gets a limit from her feet.** It can pull her back only as hard as feet in that place could push: a lot towards the middle of the footprint, nothing beyond its edge, and nothing at all with no foot
   down. With her feet apart she is steady sideways and easy to tip backwards.
2. **Twisting has one too.** Feet 20 cm apart can hold about 70 N m before they slip round, and at 40 cm twice that. Today's 300 comes from nowhere. Past the limit she turns, and steps round.
3. **She steps when the dot leaves the footprint,** to where a foot would catch it, with the foot that can get there without crossing her legs. Her dress still limits how far.
4. **She falls when no step she can reach would catch her.**

**The hard part: a dancer is off balance on purpose,** in a turn or on one foot. Held strictly to the rule, she would fall over with nobody near her. So the recording's own dot always counts as inside her
footprint. Only what is *not* in the recording has to be made up for through her feet. Untouched, she dances exactly as now, and that is a test.

Measuring the dance (4a) showed a second reason: the recording is not exact enough. Its dot is outside its feet half of the time, and much of that no real dancer could do (ADR-0832).

### What she senses, and what she does about it

Glenn: "does she in the sense need a concept of a sensor of some kind? Like I can sense when I'm off balance and try to correct it by adjusting my weight distribution like trying to angle against the fall. Or
maybe another way would be to get down low."

Yes. **Her body senses only itself:** the dot, her footprint, how fast she tips and turns, and which part was hit, from where and how hard. The physics knows all this exactly and at once. A person does not, so she
gets it late, by about a tenth of a second. That number is data, and each person can have their own.

**Her reflexes,** from the least effort to the most. She uses the least that would keep the dot in her footprint, and they can overlap:

| | Reflex | What it does |
|---|---|---|
| 1 | Lean | presses through her feet to push her weight back: the hold, within its limit |
| 2 | Use her body | bends at the hips and throws out her arms against the fall. This is "angle against the fall" |
| 3 | Get low | low weight is carried less far by the same push. From 1 m down to 60 cm, a push that would have sent the dot 28 cm sends it 22. It takes time, so it helps most if she knows what is coming |
| 4 | Step | moves the footprint under the dot |
| 5 | Fall well | gives up standing and protects herself. This is built (piece 4) |

**A limb that is hit gives way, and the rest of her does not.** Today everything goes soft together. Instead, the muscles between the place that was hit and her trunk let go for a moment, and the others tense. So a hit
hand flies back and pulls the shoulder round with it.

What I expect from Glenn's three examples. These are sums, not yet tried:

- **Shot in the midsection.** The gun's cube carries 68 N s. That is 0.9 metres a second for all of her, and the dot goes 28 cm. Backwards, her feet reach much less far than that, so she steps back.
- **Kicked from the side.** She stumbles away from the kick, and differently with her feet together or apart. The kick we have (350 N s) is five times the gun's cube and may still floor her.
- **Shot in the hand.** A hand is light and flies off before it has taken much of the blow. A twist and perhaps a step. She falls only if she was nearly off balance already.

**What is still not real.** The force acts on her hips and does not travel up through her legs from the floor. But it will be no more than legs could give, which cannot be said of it today. Standing by muscles alone usually takes a trained neural
network (a program that has practised it millions of times), one that would have to be trained for each body. I would not start there.

### Reflexes are not the brain

There is one brain (`src/apps/citysim/brain/`), and this does not add a second. The test for where something belongs: **does it need to know anything but her own body?**

| | Body (reflexes) | Brain (decisions) |
|---|---|---|
| Knows | her own balance, and what touches her | what she can see and hear, and what she wants |
| Does | stays up, or falls well | steps aside, braces, ducks, looks round, stops dancing, runs |
| How often | every step of the physics | when something happens, and at its usual pace |
| Remembers | nothing longer than the stumble she is in | whatever the brain remembers today |

They exchange a few plain facts. **Body to brain:** hit, from there and this hard; off balance; down; up again. **Brain to body:** what to be doing, and *brace*, for something from that side at that moment. That
fits the brain's own design, which already says that a knocked-down body tells the brain so by events (`docs/agent-brain-design.md`, sections 5 to 7).

### She can only avoid what she has noticed

Glenn: "she'd have to sense the danger to move away from it. If she can't see it or hear it then she can't do anything about it and it will surprise her."

So the brain never gets to know what is really there, only what has been noticed. There are three ways to notice something:

- **Seen:** in front of her, near enough, and with no wall between.
- **Heard:** from any side, and through a wall more faintly. It has to be loud enough for how far away it is. Hearing gives a direction and a kind (footsteps, an engine, a horn, a shot), but no exact place, so
  often the first thing she does is look round.
- **Felt:** something touches her. This is all that is left when she saw and heard nothing.

What follows is one chain, without a rule for surprise. **Noticed in good time,** she steps aside. **Noticed late,** she can only brace: she gets low, tenses, and leans towards it. **Not noticed at all,** nothing happens until the
push lands. Then her reflexes have to do it alone, a tenth of a second late, from however she happened to be standing. The same push that she would have stood up to from the front can floor her from behind.

**What the city already has,** to be built on and not beside:

| | Today | What it needs |
|---|---|---|
| Sight (`engine/ai/perception.h`) | city people see other walkers 4.5 m ahead and 69 degrees to each side, and walk round them | further, for things that come fast; and walls that block it |
| Memory of what was seen (`engine/ai/agent_memory.h`) | keeps somebody in mind for 4 seconds after they are out of sight | nothing |
| Getting out of a car's way (`engine/ai/danger_dodge.h`) | they sprint or dive aside after a reaction time of their own, and one in seven freezes. **But they know of every car, also one coming from behind without a sound** | only the cars they have noticed. It also runs in the walking code, outside the brain, and has to move into it |
| Hearing | none. Sounds are played for the player and nobody else | a sound is stated once, where it is made: what, where and how loud. The loudspeakers and the people's ears both read that |

The dodge covers only cars now. It becomes one rule for anything that comes at somebody: a car, a running player, a thrown crate.

## The order of work

Each piece ends with something to look at and is checked before the next. Where the last column is bold (pieces 4, 4a, 4b, 4f,
5, 8 and 10), I would stop for you to look.

### Part A: her body gets weight

| | Piece | What you will see |
|---|---|---|
| 1 | **The solid pieces become a whole body.** Head, feet, belly and ribs are added. Every piece gets its weight, and every joint its limits. One set of pieces serves her hair, her skirt and her falls | a command drops her, and she lands in a believable heap with her skirt and hair on her. A city person too |
| 2 | **Muscles.** Physics takes over in mid-movement and gives her back, with no jump either way | the dance twice, side by side: one plays it, the other does it with her muscles |
| 3 | **Pushes.** Sway, step, or fall, braced as the phone app has her | you walk into her, throw crates at her, and hit her with a car |
| 4 | **Getting up,** from her front and from her back | **she gets up and goes on with what she was doing** |
| 4a | **Sensing her balance.** Her footprint and the dot are worked out and drawn on the floor, with a tick box in the Debug window. Nothing about how she moves changes. *Built, ADR-0832* | **her footprint and the dot while she dances, sways and is pushed: you can judge whether the idea is right before anything depends on it** |
| 4b | **Through her feet.** The hold gets its limit, for leaning and for twisting; she steps when the dot leaves the footprint, and round when she is twisted; she falls when no step would do. All at once, because with a weaker hold and no better steps she would only fall more. *Built, ADR-0833; Glenn tried it: "she stumbles and gets back up and continues to dance". What he found wrong, her joints and how she gets up, is ADR-0834* | **shoot her in the stomach and she stumbles back; kick her from the side, with her feet together and apart** |
| 4c | **Her body helps.** Hips and arms against the fall, getting low, and a sense that comes a little late. These are postures in Lua, in the same form as her falls | she throws out her arms, or drops, and is saved by it |
| 4d | **Only the limb that is hit gives way** | shoot her hand: the arm flies back and turns her |
| 4e | **Balls to throw.** A tennis ball, a football (soccer), a basketball and a heavy exercise ball, each with its real size, weight and bounce. You pick one up, carry it and throw it, harder the longer you hold. Picking up and carrying are there already (`CarrySystem`, `carry_items.lua`): the balls are lines in that list, and the throw and the bounce are new. *Asked for by Glenn, 2026-12-31* | you throw a basketball at her and she sways or steps; a tennis ball hardly moves her; she knocks one away with an arm as she dances |
| 4f | **Pulling somebody along.** Your hand takes hold of the hand, wrist, ankle or foot you point at, with a grip that gives out at some force. The pull goes through her arm or leg into her body, and her balance does the rest: she leans, steps after you, stumbles, or falls and is dragged. She gets up once you let go. *Asked for by Glenn, 2026-12-31* | **you take her by the wrist and walk off with her; you pull a leg from under her** |

All of this is for everybody on the shared bones, city people included, because it goes by their own feet and weight.

### Part B: you walk her

| | Piece | What you will see |
|---|---|---|
| 5 | **The player can be any character,** named in the level. On foot first: stand, walk, run, turn, jump, land, crouch, in third person. Which movement plays at what speed is a table in Lua. The city player goes first, because there is a "before" to compare with; then Catherine | **you walk the city player, and then Catherine, around a small course with a slope, steps and crates**. The course is there already: the physics gym in `labs/character_push_lab.json` |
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

### Part D: body and brain meet

| | Piece | What you will see |
|---|---|---|
| 9 | **What people notice.** Sight that walls block, sounds that people can hear, and touch. The car dodge goes by what was noticed, moves into the brain, and counts for anything that comes at somebody | a car from the front, and they jump; a silent one from behind, and they do not |
| 10 | **Stepping aside, bracing, and being surprised.** The body tells the brain what happened to it, and the brain tells the body what is coming | **run at somebody from the front, and then from behind** |

This comes last because it needs both halves in one person. The city's people have the brain, and get this body in piece 8. Catherine has the body and no brain: she is only told what to dance. Whether she gets
one is a question of its own. Piece 9 needs nothing from the pieces before it, so it could be done earlier.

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
- **She falls too easily** (4b). An honest limit is far lower than what holds her now, about a tenth of her weight backwards in place of 0.8. If she cannot take a push that a real person would, what is missing is in 4c, and not a
  higher limit.
- **Heels.** Standing on a heel and a ball, her footprint is small. That is true of heels, but she may turn out hard to keep upright.
- **She wobbles.** Correcting on late news overshoots: it is how anybody wobbles on a beam. A little of it looks alive, and more looks ill. So the delay comes in 4c, by itself, where it can be set and taken out again.
- **The pushes we have tuned change.** The shove, the kick and the bump were set against the hold as it is. They will be measured again after 4b, and their tests with them.

If piece 2 or 3 does not look good, Part B can still go ahead: walking her needs her steps, not her muscles.

## How each piece is checked

- **By numbers:** no joint past its limit, no bone longer or shorter, nothing under the floor, no jump at a handover. With nobody touching her, the
  pose is exactly today's. The push that makes her step and the push that floors her are tests, so later changes cannot move them unnoticed.
- **Balance, by numbers** (4a to 4d): untouched, the whole dance is what it is today. The hold never pulls harder than the footprint allows, at any step of any test. The same push gives a sway with her feet apart along it, and a
  step with them together. The mirrored push gives the mirrored answer.
- **Noticing, by numbers** (9 and 10): the same car from the front, from behind without a sound, from behind with its horn, and from behind a wall. They jump at the first and the third only.
- **By eye,** in `editor_app`, in one small level that grows with the pieces: `character_push_lab.json`.
- **By speed:** measured in pieces 1 to 3. I have no number yet. For comparison, her hair, skirt and zips take 0.24 ms a step.
- **The city:** the usual city tests after pieces 6 and 8.

## One model of each thing

- **Physics:** Jolt, behind `PhysicsWorld`. The limp body it has gains muscles and pieces of any shape; no second one is written.
- **Her solid pieces:** the one list in `rigs.lua`, used by hair, skirt and falls alike.
- **The controller:** `PlayerBody`, which exists.
- **A pose:** `PosedCharacter`. The other near-person pose, `KitBody`, is on the duplicate list today and comes off it in piece 8. Until then both are
  there, as they are now, and nothing new is built on the old one.
- **Balance:** one footprint and one dot for each body, worked out in one place. The hold, the steps, the falls and the drawing all ask that.
- **Deciding:** the one brain. The body has no goals and makes no plans. The car dodge, which decides outside the brain today, goes into it in piece 9.
- **Noticing:** the sight and memory in `engine/ai/`, extended. A sound is stated once, for the loudspeakers and for people's ears.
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

## Settled about balance, 2026-12-31

1. **Balance comes before walking her.** Glenn: "balance is more fundamental I believe". What makes her stumble is also what will keep her up when you walk her into things.
2. **A kick does not always floor her.** Glenn: "she should be able to survive a kick and not go limp everytime." It depends on how she stands. Since 4b she keeps her feet after 30 kicks of 32.
3. **The movements written by hand are stand-ins.** Glenn: "we're still in a prototype phase... so I would assume in the end we actually build it with data sets for her animation." How she falls and gets up is a list of postures in `falls.lua` for now. Recorded movements
   will take their place: getting up from her front, from her back, and from sitting on a step, to begin with. There are none yet. Her balance, how far her joints go, her muscles, and fitting to the ground (ADR-0835) work on whatever movement is asked for, so they stay. So
   the postures need to be good enough to try the rest with, and no better.

## Not in this plan

- Balance improving the performance itself, with nobody touching her: correcting the recording where no real body could move that way. Glenn: "Weight and balance would also help in the actual performance". It would build on 4a to 4c,
  and it would change the dance, which every piece above leaves alone. So it is a step of its own, for after them.
- Holding a planted foot still in the dance. Glenn, after trying 4a: "can this help prevent her feet from sliding?" The engine now knows which parts of a sole are down, which this needs, but it would change the dance too. With a foot
  within 1 cm of the floor the recording drifts 4 to 5 cm a second as a rule, and more than 50 cm a second a tenth of the time, part of which is real steps and pivots.
- Her hands pushing her skirt, and two people's hair or clothes touching.
- Fighting, or carrying someone. (Being pulled and dragged was on this list too, until Glenn asked for it: piece 4f.)
- Sitting down on any chair by herself, as she does in the phone app. Piece 7 gives her the player's seats only.
- What she decides to do, beyond getting out of the way and bracing (piece 10). That belongs to the one brain. So do fear, anger, and remembering who kicked her.
- Recording what you do with her: step 8 of the first plan, next after this.
