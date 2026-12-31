#ifndef RAYTRACER_ENGINE_ANIM_CHARACTER_KIT_H
#define RAYTRACER_ENGINE_ANIM_CHARACTER_KIT_H

#include "landing.h"
#include "loose.h"
#include "rig_roles.h"
#include "skin_import.h"
#include "solid_body.h"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace engine {
namespace anim {

// A CHARACTER KIT (ADR-0684, #407 step 1a): a folder under assets/characters/ holding one rigged .glb per body type
// and character.lua, the manifest that says how to make a person from it -- which body regions a top or bottom
// colours, which it hides, which pieces it adds, the hairs and shoes, and the colour palettes. The first one is
// the low-poly people (assets/characters/lowpoly). A new top, hair or colour is a manifest edit; the C++ only
// follows the tables.

// One person of a kit. Colours are sRGB as the manifest writes them.
struct KitPerson {
    std::string body, top, bottom, hair, shoe;
    std::map<std::string, Vec3> colour;   // slot -> colour: skin, top, bottom, shoes, sole, hair
};

struct CharacterKit {
    struct Outfit {
        std::vector<std::string> colours;   // body regions this garment colours
        std::vector<std::string> hides;     // body regions not drawn under it
        std::vector<std::string> pieces;    // kit meshes it adds ("skirt")
    };
    struct Body {
        SkinnedModel model;
        RoleMap roles;
        BoneSets sets;
        std::map<std::string, Clip> added;   // the clips that came from files of their own, by the engine's name
    };
    // Where a clip of the engine's name comes from. In the manifest, `walk = "Walk_Loop"` is an animation of the body's own
    // file; `gabriela = { file = "gabriela-1.glb", clip = "gabriela-1", hold = 2 }` one of another file recorded on the
    // same bones (no `clip`: its first), which keeps its last pose for `hold` seconds before it starts again.
    struct ClipSource {
        std::string animation, file;
        Real hold = 0;
        Real fade = 0.3;       // how long it takes to come in over what was playing (s)
        bool blinks = false;   // it was recorded with blinks of its own, so none are added while it plays (gaze.h)
    };

    std::string dir, rig, forward;
    // ONE PARTICULAR PERSON (`as_made = true` in the manifest), not a set of parts to deal people from: every mesh of
    // the body is drawn, in the file's own materials and pictures, and the outfits and palettes below are empty.
    bool asMade = false;
    Real height = 0;                               // how tall it stands in the world (m); 0: the file's own size
    Real stride = 0;                               // the widest the thighs open in a movement made for others, whose clothes let
                                                   // them (degrees; ADR-0825); 0: as wide as it likes
    Real gives = 0;                                // ...and the widest they go at all, in a step to stay up (ADR-0834)
    // `materials` in the manifest: numbers that take the place of the file's own, by the material's name in the file.
    // Put into the bodies' meshes as they load, so whoever draws them reads one material.
    std::map<std::string, std::map<std::string, float>> materials;   // "Leather" -> "coat" -> 0.5
    // `sets` in the manifest: the sets of bones only this character has, by how the bones' names begin, one start or a list
    // (`hair = { bones = "Hair" }`). The bones every person shares are sorted in rigs.lua.
    std::map<std::string, std::vector<std::string>> ownSets;
    // ...and which of those go with the thighs where no clip moves them (`with_thighs = true`: a skirt; carrySkirt)
    std::vector<std::string> withThighs;
    // ...and which are parts that swing (`hangs = { ... }`: a zip's pull; loose.h)
    std::map<std::string, HangRule> hangs;
    // ...and which are nets that physics moves (`soft = { ... }`: hair, a skirt; loose.h)
    std::map<std::string, SoftRule> soft;
    std::map<std::string, Body> bodies;            // "adult" -> its rig, meshes, clips
    std::map<std::string, ClipSource> clips;       // by the engine's name for them
    // LOOPS ON THE SPOT by what the person is doing ("wait": stood still a while, alone): each the same length,
    // starting and ending on the stand, so a person cuts from one to another at a loop's end
    std::map<std::string, std::vector<std::string>> idleSets;
    std::vector<std::string> pieces;               // on everyone
    std::map<std::string, Outfit> tops, bottoms;
    std::vector<std::string> hairs;
    std::map<std::string, Vec3> shoes;             // shoe piece -> its sole colour
    std::map<std::string, std::vector<Vec3>> palettes;
    std::map<std::string, std::string> hairPalette;   // body type -> the palette its hair is dealt from

    KitPerson player;                              // who the player is until they choose (`player` in the manifest)

    bool valid() const { return !bodies.empty(); }
    const Clip* clip(const std::string& body, const std::string& name) const;
};

// Load assets/characters/<name>/ (character.lua + the bodies' .glb), or the folder itself where `name` is a full path.
// Invalid, with the reason logged, when the manifest is missing or broken or no body loads; a body whose rig lacks a
// needed role is left out, logged.
CharacterKit loadCharacterKit(const std::string& name);
// The same from an explicit folder (tests).
CharacterKit loadCharacterKitFrom(const std::string& dir);

// One of its bodies' arms, legs and skirt, and the places on its skin (ADR-0825)
BodyShape kitShape(const CharacterKit& kit, const std::string& body);
// ...what is loose of it (ADR-0826), and the body without that, as solid pieces (ADR-0827)
LooseParts kitLoose(const CharacterKit& kit, const std::string& body);
SolidBody kitSolid(const CharacterKit& kit, const std::string& body, const LooseParts& loose);

// ANOTHER KIT'S MOVEMENT, FITTED TO ONE OF THIS KIT'S BODIES (ADR-0824): "catherine/gabriela" is the clip `gabriela` of the
// kit `catherine`. From that kit's body of the same type, or its first. What it says nothing of (fingers, a skirt) stays
// as this body has it in its own `stand`.
struct BorrowedClip {
    Clip clip;
    CharacterKit::ClipSource source;   // its fade, and whether it blinks
};
bool isBorrowed(const std::string& clip);   // is the name another kit's
// `lenders`: the kits borrowed from so far, by name, so that several clips of one load it once. False, with the reason.
bool borrowClip(const CharacterKit& kit, const std::string& body, const std::string& name, std::map<std::string, CharacterKit>& lenders,
                BorrowedClip& out, std::string& why);

// THE PEOPLE'S KIT (assets/characters/lowpoly), loaded once: the crowd's, the riders' and the player's.
const CharacterKit& peopleKit();
// How tall a body type stands in its file, hair and all (m): what scales it to a 1.8 m person.
Real standingHeight(const CharacterKit& kit, const std::string& body);

// Deal a person of `body` type: every choice and colour from the seed (the same seed, the same person).
KitPerson dealKitPerson(const CharacterKit& kit, const std::string& body, uint64_t seed);

// The person's meshes on the body's skeleton, painted (linear colour): the body's regions coloured by the outfit
// (hidden regions left out) and the pieces (everyone's, the bottom's, the hair, the shoe) coloured by slot. An
// `as_made` kit's meshes come as the file has them.
std::vector<SkinnedMesh> kitPersonMeshes(const CharacterKit& kit, const KitPerson& person);

}  // namespace anim
}  // namespace engine

#endif
