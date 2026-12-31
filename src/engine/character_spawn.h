#ifndef RAYTRACER_ENGINE_CHARACTER_SPAWN_H
#define RAYTRACER_ENGINE_CHARACTER_SPAWN_H

// ONE CHARACTER IN THE WORLD: a person of a character kit (anim/character_kit.h), drawn with the kit's own materials and
// textures, life size, with a capsule to walk into. Given a clip, it plays it (posed_character.h) where the renderer can
// move it, and else holds one pose. For a character seen close, one at a time; the city's people are the crowd's.

#include "components.h"
#include "world.h"

#include <map>
#include <string>
#include <vector>

namespace engine {

class AssetManager;
class Renderer;

struct CharacterSpec {
    std::string kit;              // its folder under assets/characters, or a full path to one
    std::string body = "adult";   // which of the kit's bodies
    std::string clip;             // the clip it plays, its own or another kit's ("catherine/gabriela", ADR-0824); empty: it
                                  // stands in the pose it was built in
    std::vector<std::string> borrows;   // more clips of other kits that it can play
    Real time = 0;                // ...how far into it (s) it is held while editing, and starts from
    std::string look;             // what it looks at while it plays: "camera", or empty for where its clip has it look
    struct Hold {
        Vec3 at, out{0, 1, 0};    // where the palm lies, and which way that surface looks: in the world
    };
    std::map<std::string, Hold> holds;   // what a hand is on while it plays, by its role ("hand.L"; ADR-0825)
    bool recorded = false;        // its loose parts go as its clip has them, and physics leaves them alone (ADR-0826)
    bool muscles = false;         // it moves by its own strength, as a body in the world (ADR-0828)
    bool solid = true;
};

// The character with its feet at `at`, as one entity per material (and one for the capsule). False, with the reason in
// `why`, when the kit is not on this machine or has no such body or clip; nothing is made then. (`at` by value: a
// caller's is often a component of `world`, which moves in memory as the entities made here are added.)
bool spawnCharacter(World& world, Renderer& renderer, AssetManager& assets, const CharacterSpec& spec, Transform at,
                    std::string& why);

}  // namespace engine

#endif
