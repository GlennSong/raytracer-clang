#include "city_spectate.h"

#include "city_render.h"
#include "city_brain.h"
#include "../../renderer/event.h"   // KeyCode

#include <algorithm>
#include <cmath>
#include <utility>

namespace citysim {

using engine::Real;
using engine::Vec2;
using engine::Vec3;

SpectateFraming spectateFraming(const Agent& a) { return a.inCar >= 0 ? SpectateFraming::Car : SpectateFraming::OnFoot; }

bool isSpectatable(const Agent& agent) {
    // A released agent's ghost is parked (its physical car is player-driven), and
    // the player ghost isn't an NPC to watch — skip both when cycling.
    return !agent.released && !agent.playerControlled;
}

int nextSpectatable(const std::vector<Agent>& agents, int current, int dir) {
    return nextSpectateTarget(agents, 0, current, dir);
}

int nextSpectateTarget(const std::vector<Agent>& agents, std::size_t cars, int current, int dir) {
    const int agentCount = static_cast<int>(agents.size());
    const int n = agentCount + static_cast<int>(cars);
    if (n == 0) return -1;
    const int step = dir < 0 ? -1 : 1;
    // Normalize the starting point so the first index examined is `current`'s
    // neighbour, or index 0 / n-1 when nothing valid is selected yet.
    const int base = (current >= 0 && current < n) ? current
                                                   : (step > 0 ? -1 : n);
    for (int i = 1; i <= n; ++i) {
        const int idx = ((base + step * i) % n + n) % n;
        if (idx >= agentCount || isSpectatable(agents[idx])) return idx;
    }
    return -1;
}

bool isSpectatableCar(engine::World& world, engine::Entity car) {
    const CityCarLink* link = world.get<CityCarLink>(car);
    return link && world.has<CityCarBody>(car) && world.has<CityCarRoams>(car) && link->driver < 0 && !link->away &&
           !carNowhere(world, car);
}

std::vector<engine::Entity> CitySpectateSystem::spectatableCars(engine::World& world) const {
    std::vector<std::pair<uint32_t, engine::Entity>> byNumber;
    world.each<CityCarBody>([&](engine::Entity e, CityCarBody& body) {
        if (isSpectatableCar(world, e)) byNumber.push_back({body.id, e});
    });
    std::sort(byNumber.begin(), byNumber.end(),
              [](const std::pair<uint32_t, engine::Entity>& a, const std::pair<uint32_t, engine::Entity>& b) {
                  return a.first < b.first;
              });
    std::vector<engine::Entity> out;
    for (const std::pair<uint32_t, engine::Entity>& c : byNumber) out.push_back(c.second);
    return out;
}

bool CitySpectateSystem::advanceResident(int dir) {
    const CityBrain* brain = render_.sim().brain();
    const std::vector<Agent>& agents = render_.sim().agents();
    const int n = static_cast<int>(agents.size());
    if (!brain || n == 0) return false;
    // round the residents in their own order, from the one followed now (or the start)
    const int count = brain->residentCount();
    const int now = car_.valid() || current_ < 0 ? -1 : brain->residentOfAgent(current_);
    const int step = dir < 0 ? -1 : 1;
    const int base = now >= 0 ? now : (step > 0 ? -1 : count);
    for (int i = 1; i <= count; ++i) {
        const int r = ((base + step * i) % count + count) % count;
        const int agent = brain->residentAgent(r);
        if (agent < 0 || agent >= n || !isSpectatable(agents[static_cast<std::size_t>(agent)])) continue;
        current_ = agent;
        car_ = engine::Entity{};
        configureFollowFor(spectateFraming(agents[static_cast<std::size_t>(agent)]));
        return true;
    }
    return false;
}

bool CitySpectateSystem::startNearest() {
    const CityBrain* brain = render_.sim().brain();
    const std::vector<Agent>& agents = render_.sim().agents();
    if (!brain || brain->residentCount() == 0) return false;
    const Vec2 from = render_.sim().tierCenter();
    int best = -1;
    Real bestD = 0;
    for (int r = 0; r < brain->residentCount(); ++r) {
        const int agent = brain->residentAgent(r);
        if (agent < 0 || agent >= static_cast<int>(agents.size())) continue;
        const Agent& a = agents[static_cast<std::size_t>(agent)];
        if (!isSpectatable(a) || a.indoors) continue;   // (someone to see)
        const Real d = (a.pos - from).length();
        if (best < 0 || d < bestD) {
            best = agent;
            bestD = d;
        }
    }
    if (best < 0) return advanceResident(+1);
    current_ = best;
    car_ = engine::Entity{};
    configureFollowFor(spectateFraming(agents[static_cast<std::size_t>(best)]));
    return true;
}

bool CitySpectateSystem::advance(engine::World& world, int dir) {
    const CityBrain* brain = render_.sim().brain();
    if (brain && brain->residentCount() > 0) return advanceResident(dir);
    const std::vector<Agent>& agents = render_.sim().agents();
    const std::vector<engine::Entity> cars = spectatableCars(world);
    // where the followed target stands in the cycle: an agent by its index, a car after every agent
    int at = current_;
    if (car_.valid()) {
        at = -1;
        for (std::size_t k = 0; k < cars.size(); ++k)
            if (cars[k] == car_) at = static_cast<int>(agents.size() + k);
    }
    const int sel = nextSpectateTarget(agents, cars.size(), at, dir);
    if (sel < 0) return false;
    if (sel < static_cast<int>(agents.size())) {
        current_ = sel;
        car_ = engine::Entity{};
        configureFollowFor(spectateFraming(agents[static_cast<std::size_t>(sel)]));
    } else {
        current_ = -1;
        car_ = cars[static_cast<std::size_t>(sel) - agents.size()];
        configureFollowFor(SpectateFraming::Car);
    }
    return true;
}

int clampSpectateIndex(int index, int count) {
    if (count <= 0) return -1;
    if (index < 0) return -1;
    if (index >= count) return count - 1;
    return index;
}

Real spectateHeadingDegrees(Vec2 heading) {
    // forward = (heading.x, 0, heading.y); FlyCamera yaw = atan2(fwd.x, -fwd.z).
    return engine::radiansToDegrees(std::atan2(heading.x, -heading.y));
}

void CitySpectateSystem::onStart(engine::FrameContext& ctx) {
    ctx.actions.bindButton("spectate_toggle", engine::KeyCode::K);
    ctx.actions.bindButton("spectate_prev", engine::KeyCode::LeftBracket);
    ctx.actions.bindButton("spectate_next", engine::KeyCode::RightBracket);
}

void CitySpectateSystem::configureFollowFor(SpectateFraming framing) {
    // Behind and above; the swing round them is the viewer's (drag, the stick), the zoom the scroll's, with room to
    // pull right out over the street.
    if (framing == SpectateFraming::Car) cameras_.setWatchFraming(8.0, 3.0, 40.0, 1.5, -14.0);
    else cameras_.setWatchFraming(5.0, 2.0, 30.0, 1.2, -12.0);
    framedFor_ = framing;
}

void CitySpectateSystem::stopSpectating(engine::FrameContext& /*ctx*/) {
    spectating_ = false;
    cameras_.stopWatching();
    render_.setDebugWidgets(widgetsWereOn_);   // hand the HUD back as we found it
    // Keep current_ so a re-toggle resumes near the last agent watched.
}

void CitySpectateSystem::update(engine::FrameContext& ctx) {
    const std::vector<Agent>& agents = render_.sim().agents();
    const int count = static_cast<int>(agents.size());

    // K toggles spectate. Turning ON forces the debug widgets on (so the followed
    // agent shows its ring/cone) after stashing the prior state; a city with no
    // spectatable agent stays off (a no-op).
    if (ctx.actions.pressed("spectate_toggle")) {
        if (!spectating_) {
            const CityBrain* brain = render_.sim().brain();
            if (brain && brain->residentCount() > 0 ? startNearest() : advance(ctx.world, +1)) {
                spectating_ = true;
                widgetsWereOn_ = render_.debugWidgets();
                render_.setDebugWidgets(true);
            }
        } else {
            stopSpectating(ctx);
        }
        held_ = false;
    }
    // follow(): this agent, from now. Unlike K it leaves the debug widgets as they are: the caller draws its own
    // (the trip's plan line), and the nav graph's lines all round would bury it -- J still shows them.
    if (pendingFollow_ >= 0 && pendingFollow_ < count) {
        if (!spectating_) {
            spectating_ = true;
            widgetsWereOn_ = render_.debugWidgets();
        }
        current_ = pendingFollow_;
        car_ = engine::Entity{};
        configureFollowFor(spectateFraming(agents[static_cast<std::size_t>(current_)]));
        held_ = true;
    }
    pendingFollow_ = -1;
    // followCar(): the person at its wheel, or the car itself
    engine::Entity asked;
    if (pendingCar_ >= 0)
        ctx.world.each<CityCarBody>([&](engine::Entity e, CityCarBody& body) {
            if (static_cast<int64_t>(body.id) == pendingCar_) asked = e;
        });
    pendingCar_ = -1;
    if (asked.valid()) {
        const CityCarLink* link = ctx.world.get<CityCarLink>(asked);
        if (!spectating_) {
            spectating_ = true;
            widgetsWereOn_ = render_.debugWidgets();
        }
        if (link && link->driver >= 0 && link->driver < count) {
            current_ = link->driver;
            car_ = engine::Entity{};
            configureFollowFor(spectateFraming(agents[static_cast<std::size_t>(current_)]));
        } else {
            current_ = -1;
            car_ = asked;
            configureFollowFor(SpectateFraming::Car);
        }
        held_ = true;
    }
    // letGo(): as K, when something is followed.
    if (pendingLetGo_) {
        if (spectating_) stopSpectating(ctx);
        held_ = false;
        pendingLetGo_ = false;
    }

    // THE VIEW'S FOCUS: who is drawn with a body is chosen round the player (the tier centre), so a person followed
    // away from the player had none -- the camera trailed nobody (Glenn, 2026-12-14: "there's no agent on the
    // screen"). While a person is followed, they are the centre; let go, the player is again.
    if (!spectating_ || car_.valid() || current_ < 0 || current_ >= count) render_.clearViewFocus();
    else render_.setViewFocus(agents[static_cast<std::size_t>(current_)].pos);

    if (!spectating_) return;   // OFF: PlayerSystem / CameraSystem own the view.

    // [ / ] cycle prev / next (skips released agents, wraps).
    if (ctx.actions.pressed("spectate_next")) {
        advance(ctx.world, +1);
        held_ = false;
    }
    if (ctx.actions.pressed("spectate_prev")) {
        advance(ctx.world, -1);
        held_ = false;
    }

    // Stale-selection guard: the agent vector may have changed, the followed
    // agent may have been released, or the followed car taken off the road or by
    // the player. Clamp, then move to the next spectatable one; if none remain,
    // drop spectate and hand the view back.
    if (car_.valid()) {
        // (one asked for by number is kept while it is in the world; one the cycle reached, while it roams)
        const bool keep = held_ ? ctx.world.alive(car_) && ctx.world.has<engine::Transform>(car_) : isSpectatableCar(ctx.world, car_);
        if (!keep && !advance(ctx.world, +1)) { stopSpectating(ctx); return; }
    } else {
        current_ = clampSpectateIndex(current_, count);
        if ((current_ < 0 || !isSpectatable(agents[current_])) && !advance(ctx.world, +1)) {
            stopSpectating(ctx);
            return;
        }
    }

    // WHERE THE TARGET IS, handed to the watch. A car (followed as itself, or the one a followed person sits in: at the
    // wheel or not) is watched as the entity it is, at the pose it is drawn at. A person anywhere else is their pose:
    // the real body when one is drawn, else where the sim has them -- on a bus or a train that is where it carries
    // them; indoors, their building, where the watch waits for them to come out.
    if (car_.valid()) {
        cameras_.watchEntity(car_);
        return;
    }
    const Agent& a = agents[static_cast<std::size_t>(current_)];
    if (spectateFraming(a) != framedFor_) configureFollowFor(spectateFraming(a));   // in or out of a car
    if (a.inCar >= 0) {
        const CityBrain* brain = render_.sim().brain();
        const engine::Entity car = brain ? brain->carEntity(a.inCar) : engine::Entity{};
        if (car.valid() && ctx.world.has<engine::Transform>(car)) {
            cameras_.watchEntity(car);
            return;
        }
    }
    Vec3 worldPos;
    Vec2 heading;
    if (!render_.agentWorldPose(current_, worldPos, heading)) {
        // no body drawn (indoors, far off): the cycle moves on; someone asked for is followed where the sim has them, and
        // so is a resident (ADR-0724: the followed resident is who the panels show -- the camera does not leave them for
        // a stranger when they go in)
        const CityBrain* brain = render_.sim().brain();
        if (!held_ && !(brain && brain->residentOfAgent(current_) >= 0)) {
            advance(ctx.world, +1);
            return;
        }
        if (!render_.agentGhostPose(current_, worldPos, heading)) return;
    }
    cameras_.watchPose(worldPos, spectateHeadingDegrees(heading));
}

}  // namespace citysim
