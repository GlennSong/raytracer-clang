#include "city_brain_system.h"

#include "city_brain.h"
#include "city_render.h"
#include "city_sim.h"
#include "city_spectate.h"
#include "screen_project.h"
#include "../../engine/prefab_batch.h"
#include "../../log.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace citysim {

using engine::Mat4;
using engine::Vec3;

namespace {
const char* kOwner = "CityBrainSystem";
constexpr Real kPostHeight = 9.0;        // a marker's post (m)
// (the ring is round the spot where a person at the marker stands, and the post beside it: kMarkerRingRadius and
// kMarkerPostOffset, city_brain.h)
constexpr Real kLift = 0.4;              // lines drawn this far above the surface they follow (m)
// A DRAWN LINE IS LAID IN PIECES NO LONGER THAN THIS (m). The debug lines are ribbons whose width is worked out from the
// camera's distance to each piece's middle (engine/debug_draw.h), so they stay a few pixels wide only while a piece is
// short beside that distance: one 700 m piece starting at the camera was drawn 1.4 m wide where it began.
constexpr Real kLineStep = 2.0;
// A leg that has no route yet (a walk or a drive to come, a car that has not left its space) is a straight DASHED line
// between its ends: this many metres drawn, then as many left out.
constexpr Real kDash = 4.0;
// Where a drive's line begins on its route: the route's point nearest the car's front, looked for no further on than
// the leg the car is on and the one after it (so a route that comes back past the car is not cut short).
constexpr std::size_t kLegsLookedAtForTheCar = 2;
constexpr Real kLabelRange = 450.0;      // a marker's name is drawn within this of the camera (m)
constexpr Real kNameRange = 120.0;       // ...and a resident's within this
constexpr Real kNameHeight = 2.1;        // a resident's name is drawn this far above their feet (m)
// INSPECT BY LOOKING (city_brain_system.h): a resident or a household car counts as looked at when it is within
// kLookWithin of the line through the middle of the view and no farther than kLookRange from the camera; failing
// that, the resident within kLookNear of the camera. Measured to a point kLookHeight above the ground (a chest, a
// car's roof line).
constexpr Real kLookWithin = 1.5;
constexpr Real kLookRange = 80.0;
// THE MARKERS DRAWN: those within this of the camera, in plan (the island has 7,698; ringing every one each frame, three
// ground lookups apiece and the debug line mesh rebuilt from them, held its viewer at half a frame a second)
constexpr Real kMarkerDrawRange = 250.0;
constexpr Real kLookNear = 6.0;
constexpr Real kLookHeight = 1.0;
const Vec3 kMarkerColour(1.00, 0.78, 0.16);   // the waypoint's gold (the trip lab's destination post)
const Vec3 kWantedColour(1.00, 1.00, 1.00);   // the marker the followed resident wants to be at
const Vec3 kWayHadColour(0.95, 0.15, 0.15);   // the way the last driver to take another way had (red, dashed)
const Vec3 kWayTakenColour(0.20, 0.95, 0.30); // ...and the way it took (green)

// A straight line from `a` to `b` in pieces no longer than kLineStep; `dashed`: kDash drawn, kDash left out.
void pieces(engine::DebugDraw& debug, const Vec3& a, const Vec3& b, const Vec3& colour, bool dashed) {
    const Real length = (b - a).length();
    if (!(length > 0)) return;
    const Vec3 way = (b - a) * (1.0 / length);
    for (Real s = 0; s < length; s += kLineStep) {
        if (dashed && static_cast<long>(s / kDash) % 2 == 1) continue;
        debug.line(a + way * s, a + way * std::min(length, s + kLineStep), colour);
    }
}

std::string lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}
std::string fmt(const char* f, double a) {
    char b[64];
    std::snprintf(b, sizeof(b), f, a);
    return b;
}
// A `brain?` line as the lines of a panel: one for each part between its " | " marks.
std::vector<std::string> parts(const std::string& line) {
    std::vector<std::string> out;
    const std::string mark = " | ";
    std::size_t from = 0;
    while (from <= line.size()) {
        const std::size_t at = line.find(mark, from);
        out.push_back(line.substr(from, at == std::string::npos ? std::string::npos : at - from));
        if (at == std::string::npos) break;
        from = at + mark.size();
    }
    return out;
}
const char* const kNoBrain = "err this level states no residents (citysim.residents, citysim.households)";
}  // namespace

void CityBrainSystem::onStart(engine::FrameContext& ctx) {
    if (!ctx.commands) return;
    ctx.commands->add("brain?", "brain? [who]",
                      "A resident with the agent brain in one line (the followed one, or the one named): what they want, the "
                      "plan, the leg under way, the state and since when, what they wait for, where they and their "
                      "household's cars are, and why the plan was chosen.",
                      [this](const engine::ControlCommand& c) {
                          const CityBrain* b = city_.built() ? city_.sim().brain() : nullptr;
                          if (!b) return std::string("err this level states no markers and no residents (citysim.markers, citysim.residents)");
                          if (c.args.empty()) return "ok " + b->describe(followed_);
                          const int who = b->residentNamed(c.args[0]);
                          return who < 0 ? "err no resident \"" + c.args[0] + "\" (residents?)" : "ok " + b->describe(who);
                      },
                      kOwner);
    ctx.commands->add("residents?", "residents?",
                      "Every resident with the agent brain: name, household, what they are doing and where.",
                      [this](const engine::ControlCommand&) { return residentsLine(); }, kOwner);
    ctx.commands->add("needs?", "needs?",
                      "Everyone's meters (needs.lua, ADR-0679): each one's mean and how many are low, each trait's mean "
                      "and range. One person's: brain? <who>.",
                      [this](const engine::ControlCommand&) {
                          const CityBrain* b = city_.built() ? city_.sim().brain() : nullptr;
                          return b && b->hasResident() ? "ok " + b->needsText() : std::string(kNoBrain);
                      }, kOwner);
    ctx.commands->add("parking?", "parking?",
                      "How the residents' drives ended so far: parked in a space, the next free space asked for (a space "
                      "taken, or chosen nearing the door), of them found only further out than the parking reach, none "
                      "free anywhere, cars left standing on the road (should be none), and cars on an outing now (ADR-0714).",
                      [this](const engine::ControlCommand&) {
                          const CityBrain* b = city_.built() ? city_.sim().brain() : nullptr;
                          if (!b || !b->hasResident()) return std::string(kNoBrain);
                          const CityBrainCounts& c = b->counts();
                          char buf[512];
                          std::snprintf(buf, sizeof buf,
                                        "ok parked in a space %u (far, by the clock %u); next free space asked %u, found "
                                        "only further out %u, none free anywhere %u; left on the road %u; cars on an "
                                        "outing now %d of %zu, drawn far on their way %zu; driveways: %zu cars in one now, turned in %u, backed out %u, held "
                                        "for someone on foot %u ticks; garage doors raised %u, up for a car %u",
                                        c.parkedInSpace, c.farParked, c.nextSpaces, c.spacesFurtherOut, c.noSpaceAnywhere,
                                        c.leftInLane, b->carsOnOutings(), b->cars().size(), b->carsOnClock(), b->carsInDriveways(), c.turnedIn,
                                        c.backedOut, c.heldForWalker, doorsRaised_, carsUnderDoors_);
                          return std::string(buf);
                      }, kOwner);
    ctx.commands->add("driveways?", "driveways?",
                      "Every house driveway (ADR-0731): where its stall is, whether it is in a garage and the door is up, "
                      "and the car that stands in it: what it is doing and which resident holds it.",
                      [this](const engine::ControlCommand&) {
                          const CityBrain* b = city_.built() ? city_.sim().brain() : nullptr;
                          if (!b || !b->hasResident()) return std::string(kNoBrain);
                          return "ok " + b->drivewaysLine();
                      }, kOwner);
    ctx.commands->add("markers?", "markers?",
                      "Every marker of the level: its name, street, station, kerb and where a person stands at it.",
                      [this](const engine::ControlCommand&) { return markersLine(); }, kOwner);
    ctx.commands->add("goto", "goto [who] <marker>",
                      "A resident with the agent brain (the followed one, or the one named) wants to be at that marker from "
                      "now: they plan the trip and make it. Stops their day table (brain day on resumes it). Poll brain?.",
                      [this](const engine::ControlCommand& c) { return gotoVerb(c); }, kOwner);
    ctx.commands->add("brain", "brain trait [who] <name> on|off | day [who|all] on|off | follow [who|car <n>|off] | labels on|off | attention",
                      "Give or take one of a resident's traits (travel.lua: has_board, has_scooter), used from their next "
                      "plan; switch a day table; put the camera on the next resident, the one named or the one driving car "
                      "<n> (a car nobody drives: the car), or let it go (then `camera` places it); drag to swing round, "
                      "scroll to zoom; show or hide the places' and residents' names. With no name: the followed "
                      "resident.",
                      [this](const engine::ControlCommand& c) { return brainVerb(c); }, kOwner);
}

void CityBrainSystem::onStop(engine::FrameContext& ctx) {
    if (ctx.commands) ctx.commands->removeOwnedBy(kOwner);
    ui_.release(ctx.renderer);
}

std::string CityBrainSystem::markersLine() const {
    const CityBrain* b = city_.built() ? city_.sim().brain() : nullptr;
    if (!b) return "err this level states no markers (citysim.markers)";
    const engine::RoadModel* model = city_.sim().drivingV2() ? city_.sim().drivingV2()->model() : nullptr;
    std::string s = "ok " + std::to_string(b->markers().size()) + " markers:";
    for (const BrainMarker& m : b->markers()) {
        const std::string street = model && m.frontage.street.index < model->streets.size()
                                       ? model->streets[m.frontage.street.index].id : std::string("?");
        s += " " + m.name + " (street " + street + ", station " + fmt("%.1f", m.frontage.station) + ", the kerb of the traffic running " +
             (m.frontage.dir > 0 ? "along" : "against") + " the centre line, " + (m.stated ? "stated" : "looked up from a point") +
             "; stand at " + fmt("%.1f", m.stand.x) + " " + fmt("%.1f", m.stand.y) + ");";
    }
    return s;
}

std::string CityBrainSystem::residentsLine() const {
    const CityBrain* b = city_.built() ? city_.sim().brain() : nullptr;
    if (!b || !b->hasResident()) return kNoBrain;
    std::string s = "ok " + std::to_string(b->residentCount()) + " residents:";
    for (int who = 0; who < b->residentCount(); ++who) {
        const Vec2 pos = city_.sim().agents()[static_cast<std::size_t>(b->residentAgent(who))].pos;   // (in a car: the car's)
        const int wants = b->wantedMarker(who);
        const std::string at = b->standingAt(who);
        s += " " + std::to_string(who) + " " + b->residentName(who) + " (household " +
             (b->householdName(who).empty() ? std::string("none") : b->householdName(who)) + "; " + b->stateLabel(who) +
             (at.empty() ? std::string() : " at " + at) + "; wants " +
             (wants >= 0 ? b->markers()[static_cast<std::size_t>(wants)].name : std::string("?")) + "; at " + fmt("%.1f", pos.x) +
             " " + fmt("%.1f", pos.y) + (b->inCar(who) ? " in the car" : "") + (who == followed_ ? "; followed" : "") + ");";
    }
    return s;
}

std::string CityBrainSystem::gotoVerb(const engine::ControlCommand& cmd) {
    CityBrain* b = city_.built() ? city_.simMutable().brain() : nullptr;
    if (!b || !b->hasResident()) return kNoBrain;
    if (cmd.args.empty() || cmd.args.size() > 2) return "err usage: goto [who] <marker>";
    const int who = cmd.args.size() == 2 ? b->residentNamed(cmd.args[0]) : followed_;
    if (who < 0) return "err no resident \"" + cmd.args[0] + "\" (residents?)";
    std::string why;
    if (!b->goTo(who, cmd.args.back(), &why)) return "err " + why;
    return "ok " + b->residentName(who) + " wants to be at " + cmd.args.back() + " (poll brain? " + b->residentName(who) + ")";
}

std::string CityBrainSystem::brainVerb(const engine::ControlCommand& cmd) {
    const std::string usage =
        "err usage: brain trait [who] <name> on|off | day [who|all] on|off | follow [who|car <n>|off] | labels on|off | attention";
    CityBrain* b = city_.built() ? city_.simMutable().brain() : nullptr;
    if (!b || !b->hasResident()) return kNoBrain;
    if (cmd.args.empty()) return usage;
    const std::string what = lower(cmd.args[0]);
    const auto onOff = [&](const std::string& word, bool& on) {
        const std::string w = lower(word);
        on = w == "on";
        return w == "on" || w == "off";
    };
    const std::string noSuch = "err no resident \"" + (cmd.args.size() > 1 ? cmd.args[1] : std::string()) + "\" (residents?)";
    bool on = false;
    // the places' names and the residents' names over the view (#299: a probe's pictures turn them off)
    // who is far, and why each near person is near (ADR-0493)
    if (what == "attention" && cmd.args.size() == 1) return "ok " + b->attentionText();
    if (what == "labels" && cmd.args.size() == 2 && onOff(cmd.args[1], on)) {
        labels_ = on;
        return std::string("ok labels ") + (on ? "on" : "off");
    }
    if (what == "trait" && (cmd.args.size() == 3 || cmd.args.size() == 4) && onOff(cmd.args.back(), on)) {
        const int who = cmd.args.size() == 4 ? b->residentNamed(cmd.args[1]) : followed_;
        if (who < 0) return noSuch;
        const std::string& trait = cmd.args[cmd.args.size() - 2];
        std::string why;
        if (!b->setTrait(who, trait, on, &why)) return "err " + why;
        return "ok " + b->residentName(who) + (on ? " has " : " no longer has ") + trait + " (used from their next plan)";
    }
    if (what == "day" && (cmd.args.size() == 2 || cmd.args.size() == 3) && onOff(cmd.args.back(), on)) {
        if (cmd.args.size() == 3 && lower(cmd.args[1]) == "all") {
            b->setDay(on);
            return std::string("ok every resident's day table is ") + (on ? "on (where the level states one)" : "off");
        }
        const int who = cmd.args.size() == 3 ? b->residentNamed(cmd.args[1]) : followed_;
        if (who < 0) return noSuch;
        b->setDay(who, on);
        return "ok " + b->residentName(who) + "'s day table is " + (b->dayOn(who) ? "on" : on ? "off: the level states no day for them" : "off");
    }
    if (what == "follow" && cmd.args.size() == 1) {
        // the next resident, round and round
        followed_ = (followed_ + 1) % b->residentCount();
        followAsked_ = true;
        return "ok following " + b->residentName(followed_) + " (resident " + std::to_string(followed_) + " of " +
               std::to_string(b->residentCount()) + ")";
    }
    if (what == "follow" && cmd.args.size() == 2 && lower(cmd.args[1]) == "off") {
        spectate_.letGo();
        return "ok the camera is let go (`camera <x> <y> <z> <pitch> <yaw>` places it; `brain follow <who>` takes it back)";
    }
    if (what == "follow" && cmd.args.size() == 3 && lower(cmd.args[1]) == "car") {
        // a car by its number (driver?, traffic?): its driver when it has one, else the car itself (ADR-0717)
        if (cmd.args[2].empty() || cmd.args[2].find_first_not_of("0123456789") != std::string::npos) return usage;
        spectate_.followCar(static_cast<uint32_t>(std::strtoul(cmd.args[2].c_str(), nullptr, 10)));
        return "ok following car " + cmd.args[2] + " from the next frame: the person at its wheel when it has one, else "
               "the car (no such car: nothing changes)";
    }
    if (what == "follow" && cmd.args.size() == 2) {
        const int who = b->residentNamed(cmd.args[1]);
        if (who < 0) return noSuch;
        followed_ = who;
        followAsked_ = true;
        return "ok following " + b->residentName(who);
    }
    return usage;
}

void CityBrainSystem::update(engine::FrameContext& ctx) {
    CityBrain* b = city_.built() ? city_.sim().brain() : nullptr;
    if (!b) {
        camOnce_ = false;
        followed_ = 0;
        return;
    }
    if (b->hasResident() && followed_ >= b->residentCount()) followed_ = 0;
    // the camera on the followed resident: once when the level comes up (a lab that asks: followOnLoad), and when asked
    if (b->hasResident() && ((!camOnce_ && city_.params().followOnLoad) || followAsked_)) {
        spectate_.follow(b->residentAgent(followed_));
        camOnce_ = true;
        followAsked_ = false;
    }
    // ONE FOLLOW (ADR-0724): whoever the camera is on ([ ], K, follow car) is the followed resident -- the panels, the
    // label and brain? show them -- and while the camera follows them they are run near, wherever they are.
    if (b->hasResident() && !followAsked_ && !spectate_.pending() && spectate_.spectating() && !spectate_.followedCar().valid()) {
        const int r = b->residentOfAgent(spectate_.followedAgent());
        if (r >= 0) followed_ = r;
    }
    b->setWatched(b->hasResident() && spectate_.spectating() && !spectate_.followedCar().valid() &&
                          b->residentOfAgent(spectate_.followedAgent()) == followed_
                      ? followed_
                      : -1);
    garageDoors(ctx, *b);
    if (city_.brainOverlay()) draw(ctx);   // (debug: off until asked, `overlay brain on` or the / key)
}

// GARAGE DOORS (ADR-0731): the brain says which doors its cars want up; each is raised or lowered by its own use (the
// prefab's "raise"/"lower", woken to move as the player's switch would move it), and the brain is told when one is up
// far enough for a car to pass under it.
void CityBrainSystem::garageDoors(engine::FrameContext& ctx, CityBrain& b) {
    constexpr const char* kDoorPrefab = "house_garage_door";
    constexpr Real kFindWithin = 1.5;     // the door copy stands within this of the driveway's doorway
    constexpr Real kCarClears = 1.8;      // the door's bottom this high: a car passes under it
    engine::World& world = ctx.world;
    if (doorsOf_ != &b) {
        doorsOf_ = &b;
        doors_.assign(b.drivewayCount(), GarageDoor());
        std::size_t found = 0, wanted = 0;
        for (std::size_t i = 0; i < doors_.size(); ++i) {
            Vec2 at;
            if (!b.garageDoorAt(static_cast<int>(i), at)) continue;
            ++wanted;
            Real best = kFindWithin;
            world.each<engine::PrefabBatches>([&](engine::Entity holder, engine::PrefabBatches& pb) {
                for (std::size_t k = 0; k < pb.copies.size(); ++k) {
                    const engine::PrefabBatches::Copy& c = pb.copies[k];
                    if (c.gone || c.prefab != kDoorPrefab || c.uses.empty()) continue;
                    const Real d = (Vec2(c.at.position.x, c.at.position.z) - at).length();
                    if (d < best) {
                        best = d;
                        doors_[i] = GarageDoor{holder, static_cast<uint32_t>(k)};
                    }
                }
            });
            if (doors_[i].holder.valid()) ++found;
        }
        if (wanted > 0) LOG_INFO << "[citysim] garage doors: " << found << " of " << wanted << " garages' doors found";
    }
    for (std::size_t i = 0; i < doors_.size(); ++i) {
        const GarageDoor& g = doors_[i];
        if (!g.holder.valid() || !world.alive(g.holder)) {
            b.setGarageDoorUp(static_cast<int>(i), true);   // (no door to wait for)
            continue;
        }
        engine::PrefabBatches* pb = world.get<engine::PrefabBatches>(g.holder);
        if (pb == nullptr || g.copy >= pb->copies.size()) continue;
        const bool want = b.garageDoorWanted(static_cast<int>(i));
        if (engine::batchUseOn(world, pb->copies[g.copy], 0) != want) {
            engine::wakeBatchCopy(world, g.holder, g.copy);   // (it moves awake; it goes back once it is still)
            engine::setBatchUseOn(world, g.holder, g.copy, 0, want);
            if (want) ++doorsRaised_;
            pb = world.get<engine::PrefabBatches>(g.holder);
        }
        const engine::PrefabBatches::Copy& c = pb->copies[g.copy];
        const engine::ProcPose* pose = &c.pose;
        if (c.awake.valid() && world.alive(c.awake))
            if (const engine::ModelInstance* mi = world.get<engine::ModelInstance>(c.awake)) pose = &mi->pose;
        const std::map<std::string, Real>::const_iterator s1 = pose->values.find("section_1");
        const bool up = want && s1 != pose->values.end() && s1->second >= kCarClears;
        if (up && !b.garageDoorIsUp(static_cast<int>(i))) ++carsUnderDoors_;
        b.setGarageDoorUp(static_cast<int>(i), up);
    }
}

void CityBrainSystem::draw(engine::FrameContext& ctx) {
    const CitySim& sim = city_.sim();
    const CityBrain& b = *sim.brain();
    const auto on = [&](Vec2 p) { return Vec3(p.x, city_.surfaceY(p) + kLift, p.y); };
    // THE MARKERS: a ring round the spot where a person at the marker stands, and the post beside the ring (city_brain.h
    // says where and why: a post at the spot itself was drawn through the person)
    const int wanted = b.hasResident() ? b.wantedMarker(followed_) : -1;
    const Vec2 eye(ctx.view.camera.position.x, ctx.view.camera.position.z);
    for (std::size_t i = 0; i < b.markers().size(); ++i) {
        if ((b.markers()[i].post - eye).lengthSquared() > kMarkerDrawRange * kMarkerDrawRange && static_cast<int>(i) != wanted) continue;
        const Vec3 colour = static_cast<int>(i) == wanted ? kWantedColour : kMarkerColour;
        const Vec3 foot = on(b.markers()[i].post);
        ctx.debug.circle(on(b.markers()[i].stand), Vec3(0, 1, 0), kMarkerRingRadius, colour);
        ctx.debug.line(foot, foot + Vec3(0, kPostHeight, 0), colour);
        ctx.debug.circle(foot + Vec3(0, kPostHeight, 0), Vec3(0, 1, 0), kMarkerRingRadius * 0.5, colour);
    }
    // THE LAST DRIVER WHO TOOK ANOTHER WAY (ADR-0712): the way it had, red and dashed, and the way it took, green, from
    // its front; a post over the car
    if (const driving::Driving* d = sim.drivingV2(); d && !d->wayChoiceCounts().recent.empty()) {
        const driving::Driving::WayChoiceCounts::Switch& sw = d->wayChoiceCounts().recent.back();
        for (std::size_t i = 1; i < sw.before.size(); ++i)
            pieces(ctx.debug, on(sw.before[i - 1]) + Vec3(0, 0.3, 0), on(sw.before[i]) + Vec3(0, 0.3, 0), kWayHadColour, true);
        for (std::size_t i = 1; i < sw.after.size(); ++i)
            pieces(ctx.debug, on(sw.after[i - 1]) + Vec3(0, 0.6, 0), on(sw.after[i]) + Vec3(0, 0.6, 0), kWayTakenColour, false);
        if (const driving::Car* car = d->car(sw.car); car && d->roads()) {
            const Vec3 foot = on(d->roads()->pointAt(car->path, car->along));
            ctx.debug.line(foot, foot + Vec3(0, 2 * kPostHeight, 0), kWayTakenColour);
        }
    }
    if (!b.hasResident()) return;

    // THE FOLLOWED RESIDENT'S PLAN, each leg in its way's colour: along its route once it has one, and until then a
    // straight dashed line
    const int who = b.residentAgent(followed_);
    const Agent& a = sim.agents()[static_cast<std::size_t>(who)];
    const bool onFoot = !b.inCar(followed_);
    const Vec2 at = a.pos;   // (in a car: the car's)
    const std::vector<BrainPlanLeg> legs = b.planLegs(followed_);
    for (const BrainPlanLeg& leg : legs) {
        if (leg.done) continue;
        std::vector<Vec3> pts;
        if (leg.underWay && onFoot && a.moving && a.route.found) {
            // on foot: the pavements they will take, then straight to where the walk ends
            // (joined to the route a couple of metres on: a walker stepping round something -- a street tree -- stands
            // off its line, and joining their place to the pose beside them drew a hook back toward the kerb)
            constexpr Real kJoinAhead = 2.0;
            pts.push_back(on(a.pos));
            sim.walkPoses(who, kLineStep, [&](const Agent& c) {
                if (pts.size() == 1 && (c.pos - a.pos).length() < kJoinAhead) return;
                pts.push_back(on(c.pos));
            });
            pts.push_back(on(leg.to));
        } else if (leg.underWay && onFoot) {
            // the last steps off the pavements, walked straight
            pts.push_back(on(a.pos));
            pts.push_back(on(leg.to));
        } else if (leg.underWay && b.residentCar(followed_) >= 0) {
            // at the wheel, once the driving has a route for the trip: its lanes and the turns between them, from the
            // car's front bumper on (so the line does not lie over the car)
            const driving::Driving* d = sim.drivingV2();
            const driving::CarId car(static_cast<uint32_t>(b.residentCar(followed_)));
            const driving::Trip* trip = d ? d->trip(d->tripOf(car)) : nullptr;
            const driving::Car* placed = d ? d->car(car) : nullptr;
            if (trip && placed && d->roads()) {
                const engine::LaneGraph& roads = *d->roads();
                std::vector<Vec2> line;
                const auto along = [&](engine::PathId path, Real from, Real to) {
                    if (path.index >= roads.paths.size()) return;
                    for (Real s = from; s < to; s += kLineStep) line.push_back(roads.pointAt(path, s));
                    line.push_back(roads.pointAt(path, to));
                };
                std::size_t nearCar = 0;   // how many of `line` are near enough the start to be where the car is
                for (std::size_t k = trip->legReached; k < trip->route.legs.size(); ++k) {
                    const driving::RouteLeg& rl = trip->route.legs[k];
                    if (rl.lane.index >= roads.paths.size()) continue;
                    const Real length = roads.paths[rl.lane.index].length;
                    along(rl.lane, rl.enterFraction * length, rl.leaveFraction * length);
                    if (k < trip->route.turns.size()) {
                        const engine::PathId turn = trip->route.turns[k].connector;
                        if (turn.index < roads.paths.size()) along(turn, 0, roads.paths[turn.index].length);
                    }
                    if (k < trip->legReached + kLegsLookedAtForTheCar) nearCar = line.size();
                }
                const Vec2 front = roads.pointAt(placed->path, placed->along);
                std::size_t from = 0;
                for (std::size_t i = 1; i < nearCar; ++i)
                    if ((line[i] - front).lengthSquared() < (line[from] - front).lengthSquared()) from = i;
                pts.push_back(on(front));
                for (std::size_t i = from + 1; i < line.size(); ++i) pts.push_back(on(line[i]));
                pts.push_back(on(leg.to));
            }
        }
        if (pts.empty()) {
            // no route yet (a leg to come, or a car that has not left its space): straight, and dashed
            pieces(ctx.debug, on(leg.underWay ? at : leg.from), on(leg.to), leg.colour, true);
            continue;
        }
        for (std::size_t i = 1; i < pts.size(); ++i) pieces(ctx.debug, pts[i - 1], pts[i], leg.colour, false);
    }
}

void CityBrainSystem::lookedAt(const engine::FrameContext& ctx, const CityBrain& b, int& who, int& car) const {
    who = -1;
    car = -1;
    const CitySim& sim = city_.sim();
    const engine::CameraState& cam = ctx.view.camera;
    const Vec3 toward = cam.target - cam.position;
    const Real reach = toward.length();
    if (!(reach > 0)) return;
    const Vec3 way = toward * (1.0 / reach);
    // how far `p` is from the line through the middle of the view (past kLookRange, or behind the camera: not on it).
    // Further than that in plan is never on it: asked first, so the ground is looked up only for the few near (the
    // island's 115,000 people, each its ground height a frame, were most of a frame)
    const Vec2 eye(cam.position.x, cam.position.z);
    const auto offLine = [&](Vec2 p, Real& out) {
        if ((p - eye).lengthSquared() > kLookRange * kLookRange) return false;
        const Vec3 at(p.x, city_.surfaceY(p) + kLookHeight, p.y);
        const Real along = engine::dot(at - cam.position, way);
        if (along < 0 || along > kLookRange) return false;
        out = (at - (cam.position + way * along)).length();
        return true;
    };
    Real best = kLookWithin;
    for (int r = 0; r < b.residentCount(); ++r) {
        const Agent& a = sim.agents()[static_cast<std::size_t>(b.residentAgent(r))];
        Real off = 0;
        // (a person at the wheel is where their car is: the car is what is looked at)
        if (b.inCar(r) || !offLine(a.pos, off) || off > best) continue;
        best = off;
        who = r;
        car = -1;
    }
    for (const int v : b.cars()) {
        Vec2 pos, heading;
        Real off = 0;
        // (the car's own pose: its entity; a car the player has as their own is not here to look at)
        if (!b.carPose(v, pos, heading) || !offLine(pos, off) || off > best) continue;
        best = off;
        who = -1;
        car = v;
    }
    if (who >= 0 || car >= 0) return;
    // nothing on the line: the resident nearest the camera, when one is within a few metres
    Real nearest = kLookNear;
    for (int r = 0; r < b.residentCount(); ++r) {
        const Agent& a = sim.agents()[static_cast<std::size_t>(b.residentAgent(r))];
        if ((a.pos - eye).lengthSquared() > kLookNear * kLookNear) continue;   // (in plan: never nearer in 3D)
        const Real away = (Vec3(a.pos.x, city_.surfaceY(a.pos) + kLookHeight, a.pos.y) - cam.position).length();
        if (b.inCar(r) || away > nearest) continue;
        nearest = away;
        who = r;
    }
}

// THE NAMES, the followed resident in a few lines, and whoever is looked at (the game UI layer).
void CityBrainSystem::render(engine::FrameContext& ctx) {
    const CityBrain* b = city_.built() ? city_.sim().brain() : nullptr;
    if (!b || ctx.actions.layerUp() || !city_.brainOverlay()) return;
    const float W = static_cast<float>(ctx.framebufferWidth), H = static_cast<float>(ctx.framebufferHeight);
    const float k = ctx.windowWidth > 0 ? W / static_cast<float>(ctx.windowWidth) : 1.0f;
    const float white[4] = {1, 1, 1, 0.95f}, gold[4] = {1.0f, 0.82f, 0.3f, 1.0f}, back[4] = {0, 0, 0, 0.6f};
    const float pale[4] = {0.75f, 0.9f, 1.0f, 1.0f};
    std::vector<engine::Renderer::UiQuad> q;

    const engine::CameraState& cam = ctx.view.camera;
    const Mat4 vp = Mat4::perspective(cam.fovDegrees * engine::DEG_TO_RAD, cam.aspectRatio, cam.nearPlane, cam.farPlane) *
                    Mat4::lookAt(cam.position, cam.target, cam.up);
    for (const BrainMarker& m : b->markers()) {
        if (!labels_ || (m.post - Vec2(cam.position.x, cam.position.z)).lengthSquared() > kLabelRange * kLabelRange) continue;   // (plan first)
        const Vec3 top(m.post.x, city_.surfaceY(m.post) + kPostHeight, m.post.y);
        if ((top - cam.position).length() > kLabelRange) continue;
        Vec2 px;
        if (!worldToScreen(vp, top, W, H, px)) continue;
        ui_.label(ctx.renderer, q, static_cast<float>(px.x), static_cast<float>(px.y) - 30.0f * k, m.name, 16.0f * k, gold, back, 5.0f * k);
    }
    // each resident's name above their head (on foot) or their car (at its wheel)
    for (int who = 0; labels_ && who < b->residentCount(); ++who) {
        const Agent& body = city_.sim().agents()[static_cast<std::size_t>(b->residentAgent(who))];
        if (body.indoors && body.inCar < 0) continue;   // (out of sight: indoors, or far on a leg, ADR-0493)
        const Vec2 at = body.pos;   // (at the wheel: the car's)
        if ((at - Vec2(cam.position.x, cam.position.z)).lengthSquared() > kNameRange * kNameRange) continue;   // (plan first)
        const Vec3 head(at.x, city_.surfaceY(at) + kNameHeight, at.y);
        if ((head - cam.position).length() > kNameRange) continue;
        Vec2 px;
        if (!worldToScreen(vp, head, W, H, px)) continue;
        ui_.label(ctx.renderer, q, static_cast<float>(px.x), static_cast<float>(px.y) - 22.0f * k, b->residentName(who), 14.0f * k,
                  who == followed_ ? white : pale, back, 4.0f * k);
    }
    // WHERE THE FOLLOWED PERSON IS GOING, over the place itself at any distance: its name or kind, and how far
    if (b->hasResident()) {
        const int to = b->wantedMarker(followed_);
        if (to >= 0) {
            const BrainMarker& m = b->markers()[static_cast<std::size_t>(to)];
            const Vec3 top(m.post.x, city_.surfaceY(m.post) + kPostHeight, m.post.y);
            Vec2 px;
            if (worldToScreen(vp, top, W, H, px)) {
                const std::string title = b->markerTitle(to);
                const std::string text = b->residentName(followed_) + " is going to " + (title.empty() ? m.name : title) +
                                         fmt("  (%.0f m)", static_cast<double>((top - cam.position).length()));
                ui_.label(ctx.renderer, q, static_cast<float>(px.x), static_cast<float>(px.y) - 30.0f * k, text, 17.0f * k, gold, back, 5.0f * k);
            }
        }
    }
    const float fs = 17.0f * k, gap = fs * 1.35f, pad = 10.0f * k, x0 = 16.0f * k, y0 = 16.0f * k;
    if (b->hasResident()) {
        std::vector<std::string> lines;
        const brain::AgentBrain& a = b->machine()->agent(static_cast<brain::AgentId>(followed_));
        const int wants = b->wantedMarker(followed_);
        const std::string title = b->markerTitle(wants);
        const std::string want = wants >= 0 ? b->markers()[static_cast<std::size_t>(wants)].name + (title.empty() ? std::string() : " (" + title + ")")
                                            : std::string("?");
        const std::string house = b->householdName(followed_);
        lines.push_back("Following: " + b->residentName(followed_) + (house.empty() ? std::string() : ", household " + house) +
                        "   (resident " + std::to_string(followed_ + 1) + " of " + std::to_string(b->residentCount()) +
                        "; brain follow, brain? " + b->residentName(followed_) + ")");
        lines.push_back("Wants to be at: " + want + "   (goto " + b->residentName(followed_) + " <marker>)");
        lines.push_back("Plan: " + (b->planText(followed_).empty() ? std::string("none") : b->planText(followed_)));
        // what they are doing, in the data's words (brain.lua `label`), and the marker they stand at, when at one
        const std::string at = b->standingAt(followed_);
        lines.push_back("Now: " + b->stateLabel(followed_) + (at.empty() ? std::string() : ", at " + at) +
                        (a.travelling() ? ", leg " + std::to_string(a.legNow + 1) + " of " + std::to_string(a.legCount) : std::string()) +
                        ", since " + fmt("%.0f s", static_cast<double>(b->now() - a.stateEntered) / 1000.0) + " ago" +
                        (b->dayOn(followed_) ? "   (day table on)" : ""));
        // (why there is no plan, when there is none and they want to be somewhere else)
        if (!a.travelling() && b->stateName(followed_) != b->machine()->table().states[b->machine()->table().intents[a.intentKind].arrive].name &&
            !b->planReason(followed_).empty())
            lines.push_back("Why: " + b->planReason(followed_));
        float wide = 0;
        for (const std::string& l : lines) wide = std::max(wide, ui_.measure(l, fs));
        engine::UiText::rect(q, x0, y0, x0 + wide + 2 * pad, y0 + gap * static_cast<float>(lines.size()) + pad, back);
        for (std::size_t i = 0; i < lines.size(); ++i)
            ui_.text(ctx.renderer, q, x0 + pad, y0 + pad + gap * static_cast<float>(i) + ui_.ascent(fs) * 0.8f, lines[i], fs,
                     i == 0 ? gold : white);
    }
    // WHOEVER IS LOOKED AT: their `brain?` line (or the car's own), a part to a row, at the foot of the screen
    int looked = -1, lookedCar = -1;
    if (b->hasResident()) lookedAt(ctx, *b, looked, lookedCar);
    if (looked >= 0 || lookedCar >= 0) {
        std::vector<std::string> lines = parts(looked >= 0 ? b->describe(looked) : b->describeCar(lookedCar));
        lines.insert(lines.begin(), looked >= 0 ? "Looking at: " + b->residentName(looked) : std::string("Looking at: a household's car"));
        const float small = 13.0f * k, row = small * 1.3f;
        float wide = 0;
        for (const std::string& l : lines) wide = std::max(wide, ui_.measure(l, small));
        const float top = H - y0 - row * static_cast<float>(lines.size()) - pad;
        engine::UiText::rect(q, x0, top, std::min(W - x0, x0 + wide + 2 * pad), H - y0, back);
        for (std::size_t i = 0; i < lines.size(); ++i)
            ui_.text(ctx.renderer, q, x0 + pad, top + pad * 0.5f + row * static_cast<float>(i) + ui_.ascent(small) * 0.8f, lines[i], small,
                     i == 0 ? gold : white);
    }
    if (!q.empty()) ctx.renderer.submitUi(q);
}

}  // namespace citysim
