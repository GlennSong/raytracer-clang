#ifndef RAYTRACER_ENGINE_CHARACTER_SPAWN_H
#define RAYTRACER_ENGINE_CHARACTER_SPAWN_H

// ONE CHARACTER STANDING IN THE WORLD: a person of a character kit (anim/character_kit.h) held in a pose, drawn with the
// kit's own materials and pictures, life size, with a capsule to walk into. For a character seen close, one at a time;
// the city's people are the crowd's.

#include "components.h"
#include "world.h"

#include <string>

namespace engine {

class AssetManager;
class Renderer;

struct CharacterSpec {
    std::string kit;              // its folder under assets/characters, or a full path to one
    std::string body = "adult";   // which of the kit's bodies
    std::string clip;             // the clip it is posed from; empty: the pose it was built in
    Real time = 0;                // ...and how far into it (s)
    bool solid = true;
};

// The character with its feet at `at`, as one entity per material (and one for the capsule). False, with the reason in
// `why`, when the kit is not on this machine or has no such body or clip; nothing is made then. (`at` by value: a
// caller's is often a component of `world`, which moves in memory as the entities made here are added.)
bool spawnCharacter(World& world, Renderer& renderer, AssetManager& assets, const CharacterSpec& spec, Transform at,
                    std::string& why);

}  // namespace engine

#endif
