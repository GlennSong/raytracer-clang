#include "tree_lods.h"

#include "branch_cards.h"
#include "foliage_kit.h"
#include "material_recipes.h"

#include <algorithm>
#include <cmath>

namespace engine {

namespace {
uint32_t nameHash(const std::string& s) {
    uint32_t h = 2166136261u;
    for (unsigned char ch : s) h = (h ^ ch) * 16777619u;
    return h;
}
}  // namespace

std::size_t heroBarkBudget(const TreeRecipe& r) {
    const BranchCardSpec& bc = r.branchCards;
    const bool twigBark = (r.leafKit.set && bc.twigs) || r.needles.set;
    return static_cast<std::size_t>(bc.heroWoodTris + (twigBark ? bc.nearTwigTris : 0));
}

LeafCardAtlas recipeLeafAtlas(const TreeRecipe& r, const TreeMesh& tm) {
    const uint32_t h = nameHash(r.name);
    if (tm.foliage == 3 || tm.foliage == 4) {   // BLADES, FRONDS: the strap leaf's veins (material_recipes.h)
        const BarkTextures bt = bladeTextures(h);
        LeafCardAtlas a;
        a.albedo = bt.albedo;
        a.normal = bt.normal;
        return a;
    }
    if (tm.foliage == 2)   // NEAR LEAVES: each leaf / blossom one whole picture of the species' (foliage_kit.h)
        return foliageElementAtlas(r.card, r.leafKit.blossomSize > 0.0, h);
    if (tm.foliage == 1)   // NEAR FOLIAGE: sprays wearing the species' strands (foliage_kit.h), tiles its shape
        return leafCardAtlas(r.strand, h, std::max(32, static_cast<int>(std::lround(436.0 * r.spray.aspect))), 436);
    if (r.card.set)        // the species' own leaf cards, drawn by its card grammar (leaf_card.h)
        return leafCardAtlas(r.card, h);
    return LeafCardAtlas{};
}

std::vector<RecipeTreeLevel> growRecipeLevels(const TreeRecipe& r, uint32_t seed, const std::map<std::string, double>& overrides,
                                              const RecipeLodBands& bands, bool lod, BranchCardSet* cardCache) {
    std::vector<RecipeTreeLevel> out;
    const bool nearKit = r.leafKit.set || (r.spray.set && r.strand.set);
    // THE BRANCH CARDS (branch_cards.h): every level the wood to sprigs and a card a sprig, the cards baked once
    // (or taken from the caller's cache: a forest's variants of a species wear one atlas) from a donor grown whole
    const BranchCardSpec& bc = r.branchCards;
    if (bc.set && lod && !overrides.count("foliage") && !overrides.count("sprigSize")) {
        // (the pictures of the nearest foliage the species has: leaves one by one, sprays, else its own cards)
        const double foliage = r.leafKit.set ? 2.0 : nearKit ? 1.0 : 0.0;
        BranchCardSet local;
        BranchCardSet& set = cardCache ? *cardCache : local;
        // (a species with near leaves wears TWIG SEGMENTS along its fine branching -- baked below from its hero's
        // internodes; the others pictures of their sprigs, baked from a donor)
        const bool twigs = r.leafKit.set && bc.twigs;
        const bool needles = r.needles.set;   // (a conifer: its needle shoots, at every level)
        if (set.empty() && needles) set = bakeNeedleCards(r, 3, nameHash(r.name));
        if (set.empty() && !twigs && !needles) {
            std::map<std::string, double> o = overrides;
            o["foliage"] = foliage;
            o["sprigSize"] = bc.sprig;
            o["sprigDonor"] = 1.0;
            const TreeMesh donor = growRecipeTree(r, seed, o);
            set = bakeBranchCards(donor, recipeLeafAtlas(r, donor), bc);
        }
        if (!set.empty() || twigs) {
            // each level: its wood's coarseness (sides apart, degrees a ring), joints, and the range it draws over
            // (the trunk zone, a recipe's: whole at the hero, a third of its triangles on a coarser cell at the mid,
            // none past -- tubes on the same limbs)
            const TreeParams drawn = drawTreeParams(r, seed);
            auto level = [&](double edge, double angle, bool joints, bool roots, double woodMin, double zone = 0.0, bool near = false) {
                std::map<std::string, double> o = overrides;
                if (drawn.trunkZone > 0.0f && !o.count("trunkZone")) {
                    if (zone <= 0.0) o["trunkZone"] = 0.0;
                    else if (zone < 1.0) {
                        o["trunkZoneTris"] = std::max(600.0, zone * drawn.trunkZoneTris);
                        o["trunkZoneCell"] = 1.5 * drawn.trunkZoneCell;
                    }
                }
                o["foliage"] = foliage;
                o["sprigSize"] = bc.sprig;
                if (!o.count("woodEdge")) o["woodEdge"] = edge;
                if (!o.count("ringAngle")) o["ringAngle"] = angle;
                if (!joints) o["joints"] = 0.0;
                else if (!o.count("jointMinRadius") && edge > bc.woodEdge) o["jointMinRadius"] = 0.10;   // (the trunk and main limbs)
                if (!roots && !o.count("rootCount")) o["rootCount"] = 0.0;
                if (woodMin > 0.0 && !o.count("woodMinRadius")) o["woodMinRadius"] = woodMin;
                RecipeTreeLevel L;
                L.tree = growRecipeTree(r, seed, o);
                if (!r.leafPalettes.empty()) L.tree.palette = static_cast<int>(seed % r.leafPalettes.size());
                // (the hero's bark is one budget: the limbs first, the fine twigs' bark what they leave -- heroBarkBudget)
                const int twigBark = near ? static_cast<int>(std::clamp<long>(static_cast<long>(heroBarkBudget(r)) -
                                                                                  static_cast<long>(L.tree.branches.indices.size() / 3),
                                                                              0, bc.nearTwigTris))
                                          : bc.nearTwigTris;
                if (needles) {   // (the hero all its side shoots; further, fewer)
                    const bool mid = !near && edge <= bc.woodEdge * 1.7, light = !near && !mid && edge < 0.2;
                    // (the cards are cheap one tree at a time, not a forest's: the mid's ring holds ten times the hero's
                    // trees, the light's forty -- Glenn, of recipe_forest, "the forest seems pretty heavy. The fps is
                    // around 27": 120M triangles a frame, the spruce's light level 48k. The fronds (ADR-0191) carry a
                    // far crown's mass in few planes, so the further levels thin hard)
                    const double share = near ? 1.0 : mid ? 0.55 : light ? 0.25 : 0.12;
                    const int wood = near ? twigBark : mid ? 3000 : light ? 800 : 0;
                    const int planes = static_cast<int>(2 * bc.nearLeaves * share);   // (a plane two triangles)
                    wearNeedles(L.tree, r, set, share, wood, planes, seed ^ 0x9e3779b9u);
                    L.atlas = set.atlas;
                    return L;
                }
                if (twigs && bc.tufts > 0 && !L.tree.lobes.empty()) {   // (a street tree: tufts at every level, fewer and larger further out)
                    if (set.empty()) set = bakeLeafTufts(r, bc.tuftSize, 3, nameHash(r.name));
                    const bool mid = !near && edge <= bc.woodEdge * 1.7, light = !near && !mid && edge < 0.2;
                    const double share = near ? 1.0 : mid ? 0.55 : light ? 0.28 : 0.14;
                    wearLeafTufts(L.tree, set, static_cast<int>(bc.tufts * share), std::pow(share, -0.42), seed ^ 0x7f4a7c15u);
                    L.atlas = set.atlas;
                    return L;
                }
                if (twigs && near && drawn.colonize == 0) {   // (the hero: twigs of bark and leaves one by one)
                    wearNearLeaves(L.tree, r, bc.nearLeaves, twigBark, bc.fillRadius, bc.fillSpacing, seed ^ 0x51ed27u);
                    L.atlas = recipeLeafAtlas(r, L.tree);
                    return L;
                }
                if (twigs) {
                    if (set.empty()) {   // (the segments as long as this tree's fine internodes, by their median)
                        std::vector<double> lens;
                        for (const TreeMesh::Twig& t : L.tree.twigs) lens.push_back((t.b - t.a).length());
                        std::sort(lens.begin(), lens.end());
                        const double med = lens.empty() ? 0.3 : lens[lens.size() / 2];
                        set = bakeTwigCards(r, std::clamp(med * 1.15, 0.15, 0.6), bc.variants, nameHash(r.name));
                    }
                    // (a crown grown to its shape -- an old tree's, big -- wears leafy CLUSTERS even near: leaves one by
                    // one cannot fill a shell that size; three segments a leafy twig at the hero, two at the mid)
                    // (and further out fewer, a forest's rings holding ever more trees: the mature oak's far level wore the
                    // mid's 85k triangles -- each level's clusters and lobe sprays thinned as the needles are, ADR-0195)
                    const bool midL = !near && edge <= bc.woodEdge * 1.7, lightL = !near && !midL && edge < 0.2;
                    const int per = drawn.colonize ? (near ? 4 : midL ? 2 : 1) : 1;
                    const double sprays = near ? 1.0 : midL ? 0.55 : lightL ? 0.3 : 0.15;
                    // (the clusters to the crown: its step between nodes is the spacing they fill)
                    const double cluster = drawn.colonize ? std::clamp(2.2 * drawn.colonizeStep / std::max(0.05, set.twigLength * 1.0), 1.0, 3.0) : 1.0;
                    const int most = near ? 0 : midL ? kMidLeafTris : lightL ? kLightLeafTris : kFarLeafTris;
                    wearTwigCards(L.tree, set, bc, bc.fillRadius, bc.fillSpacing, seed ^ 0x9e3779b9u, per, cluster, sprays, most);
                } else {
                    wearBranchCards(L.tree, set, bc, seed ^ 0x9e3779b9u);
                }
                L.atlas = set.atlas;
                return L;
            };
            auto fadeInto = [&](RecipeTreeLevel& next, double b0, double b1) {
                RecipeTreeLevel& prev = out.back();
                prev.out0 = static_cast<float>(b0); prev.out1 = static_cast<float>(b1);
                prev.maxDistance = b1 + 4.0;
                next.in0 = static_cast<float>(b0); next.in1 = static_cast<float>(b1);
                next.minDistance = std::max(0.0, b0 - 4.0);
                out.push_back(std::move(next));
            };
            RecipeTreeLevel H = level(bc.woodEdge, bc.ringAngle, true, true, 0.0, 1.0, true);         // hero
            const std::size_t budget = heroBarkBudget(r);
            for (double k = 1.4; k < 3.0 && H.tree.branches.indices.size() / 3 > budget; k *= 1.4)   // (held to it)
                H = level(bc.woodEdge * k, bc.ringAngle * k, true, true, 0.0, 1.0, true);
            out.push_back(std::move(H));
            if (bands.hero1 > bands.hero0) {
                RecipeTreeLevel M = level(bc.woodEdge * 1.6, bc.ringAngle * 1.5, true, true, 0.0, 0.3);   // mid
                fadeInto(M, bands.hero0, bands.hero1);
            }
            if (bands.mid1 > bands.mid0) {
                RecipeTreeLevel Lt = level(bc.woodEdge * 2.5, bc.ringAngle * 2.0, false, false, 0.0);   // light
                fadeInto(Lt, bands.mid0, bands.mid1);
                if (bands.light1 > bands.light0) {
                    RecipeTreeLevel F = level(0.25, 30.0, false, false, 0.06);                       // far
                    fadeInto(F, bands.light0, bands.light1);
                }
            }
            return out;
        }
    }
    const bool heroMid = lod && nearKit && !overrides.count("foliage") && bands.hero1 > bands.hero0;
    const bool light = bands.mid1 > bands.mid0 && !r.blades.set;
    auto grow = [&](std::map<std::string, double> o) {
        RecipeTreeLevel L;
        L.tree = growRecipeTree(r, seed, o);
        L.atlas = recipeLeafAtlas(r, L.tree);
        return L;
    };
    if (heroMid) {
        std::map<std::string, double> hero = overrides, mid = overrides;
        hero["foliage"] = r.leafKit.set ? 2.0 : 1.0;
        // the mid wears the same leaves, coarser (TreeParams::leafLod): crossed cards showed as cards even at 70 m
        // (Glenn, 2026-10-17); a spray species keeps its cards for now
        mid["foliage"] = r.leafKit.set ? 2.0 : 0.0;
        if (r.leafKit.set && !mid.count("leafLod")) mid["leafLod"] = 2.2;
        // ...and its finest twigs (under a pixel from 20 m) go, the rest on 0.6 of the sides: the mid's cost was its bark
        if (!mid.count("woodMinRadius")) mid["woodMinRadius"] = 0.015;
        if (!mid.count("ringSegments"))
            mid["ringSegments"] = std::max(5.0, std::round(0.6 * drawTreeParams(r, seed).ringSegments));
        if (!mid.count("jointMinRadius")) mid["jointMinRadius"] = 0.10;   // (the trunk and main limbs)
        RecipeTreeLevel H = grow(hero), M = grow(mid);
        H.out0 = static_cast<float>(bands.hero0); H.out1 = static_cast<float>(bands.hero1); H.maxDistance = bands.hero1 + 4.0;
        M.in0 = static_cast<float>(bands.hero0); M.in1 = static_cast<float>(bands.hero1); M.minDistance = std::max(0.0, bands.hero0 - 4.0);
        out.push_back(std::move(H));
        out.push_back(std::move(M));
    } else {
        out.push_back(grow(overrides));
    }
    // the LIGHT tree (and past it the FAR one): the same skeleton (the same seed, the same draw) without joints, twigs or
    // most of its sides, the leaves coarser still (or fewer cards)
    auto lighter = [&](double leafLod, double wood, double woodShrub, double sides, double cards, double cardsShrub,
                       double b0, double b1) {
        std::map<std::string, double> o = overrides;
        if (!r.fronds.set) o["foliage"] = r.leafKit.set ? 2.0 : 0.0;
        if ((r.leafKit.set || r.fronds.set) && !o.count("leafLod")) o["leafLod"] = leafLod;
        o["joints"] = 0.0;
        if (!o.count("woodMinRadius")) o["woodMinRadius"] = r.shrub ? woodShrub : wood;
        if (!o.count("ringSegments")) o["ringSegments"] = sides;
        if (!o.count("rootCount")) o["rootCount"] = 0.0;
        if (!o.count("maxLeafCards") && !r.leafKit.set) o["maxLeafCards"] = r.shrub ? cardsShrub : cards;   // (cards)
        RecipeTreeLevel F = grow(o);
        RecipeTreeLevel& prev = out.back();
        prev.out0 = static_cast<float>(b0); prev.out1 = static_cast<float>(b1);
        prev.maxDistance = b1 + 4.0;
        F.in0 = static_cast<float>(b0); F.in1 = static_cast<float>(b1);
        F.minDistance = std::max(0.0, b0 - 4.0);
        out.push_back(std::move(F));
    };
    // (a palm's leaflets, half of them and then a quarter: it wore its nearest level's 19,000 triangles at any distance)
    const bool palm = r.fronds.set;
    if (light) lighter(palm ? 2.0 : 3.5, 0.035, 0.012, 5.0, 4000.0, 500.0, bands.mid0, bands.mid1);
    if (light && bands.light1 > bands.light0) lighter(palm ? 4.0 : 6.0, 0.07, 0.025, 4.0, 1500.0, 200.0, bands.light0, bands.light1);
    return out;
}

}  // namespace engine
