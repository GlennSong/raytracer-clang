#include "apps/driving/things.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace driving {

namespace {

FactNeed need(const char* name, UnitFamily family) {
    FactNeed n;
    n.name = name;
    n.family = family;
    return n;
}

FactSpec spec(const char* name, FactKind kind, UnitFamily unit, NoticeFn fn, const char* meaning) {
    FactSpec s;
    s.name = name;
    s.kind = kind;
    s.unit = unit;
    s.notice = fn;
    s.meaning = meaning;
    return s;
}

// (what each fact is about: the thing's path, and how far ahead it is)
void about(const ThingView& t, NoticedFact& out) {
    out.aboutPath = t.thing.path;
    out.hasMetres = true;
    out.metres = t.thing.distance;
}

void noticeThingAhead(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things) return;
    out.present = true;
    out.yes = v.things->thing.found;
    if (out.yes) about(*v.things, out);
}

void noticeThingGap(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things || !v.things->thing.found) return;
    out.present = true;
    out.number = std::max(Real(0), v.things->thing.distance);
    about(*v.things, out);
}

void noticeThingStop(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things || !v.things->thing.found) return;
    const ThingView& t = *v.things;
    Real at = t.thing.distance - t.standOff;
    // A thing just beyond a junction, leaving me no room to stand clear of the box behind it: I stop at the line, where
    // I can still choose another way, not in the box.
    if (t.lineAt > 0 && t.thing.distance > t.lineAt && t.thing.distance - t.boxEndsAt < t.myLength + t.standOff)
        at = std::min(at, t.lineAt);
    out.present = true;
    out.number = std::max(Real(0), at);
    about(t, out);
}

void noticeThingSpeed(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things || !v.things->thing.found) return;
    out.present = true;
    out.number = v.things->thing.speed;
    about(*v.things, out);
}

void noticeThingStood(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things || !v.things->thing.found) return;
    out.present = true;
    out.number = v.things->stood;
    out.hasSeconds = true;
    out.seconds = v.things->stood;
    about(*v.things, out);
}

void noticeWaited(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things || !v.things->thing.found) return;
    out.present = true;
    out.number = v.things->waited;
    out.hasSeconds = true;
    out.seconds = v.things->waited;
    about(*v.things, out);
}

void noticeThingStays(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things || !v.things->thing.found) return;
    out.present = true;
    // standing still, and something (a crate, a road block, a car nobody drives) -- or someone who did not move for my
    // horn (ADR-0710: a person moves on by themselves, so I wait for them; one who will not, I go round)
    const ThingAhead& t = v.things->thing;
    out.yes = t.moves < kThingStillBelow && (!t.person || v.things->honkedAt);
    about(*v.things, out);
}

void noticeRoomToPass(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things || !v.things->thing.found) return;
    out.present = true;
    out.yes = v.things->thing.roomToPass;
    about(*v.things, out);
}

// (what a crosswalk fact is about: the path its stretch is on, and how far ahead it begins)
void aboutCrosswalk(const ThingView& t, NoticedFact& out) {
    out.aboutPath = t.crosswalk.path;
    out.hasMetres = true;
    out.metres = t.crosswalk.stopAt;
}

void noticeCrosswalkPerson(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things) return;
    out.present = true;
    out.yes = v.things->crosswalk.found;
    if (out.yes) aboutCrosswalk(*v.things, out);
}

void noticeCrosswalkStop(const DriverView& v, NoticeScratch&, NoticedFact& out) {
    if (!v.things || !v.things->crosswalk.found) return;
    out.present = true;
    out.number = std::max(Real(0), v.things->crosswalk.stopAt - v.things->crosswalkStandOff);
    aboutCrosswalk(*v.things, out);
}

constexpr const char* kThingReaderName = "the things in a driver's way";

}  // namespace

void CrosswalkPeople::fill(const std::vector<RoadThing>& things, std::size_t crosswalks) {
    on.assign(crosswalks, 0);
    waiting.assign(crosswalks, 0);
    for (const RoadThing& t : things) {
        if (t.crosswalk >= crosswalks) continue;
        (t.onCrosswalk ? on : waiting)[t.crosswalk] = 1;
    }
}

CrosswalkAhead findCrosswalkAhead(const engine::RoadModel& model, engine::PathId path, Real along,
                                  const std::vector<engine::PathId>& pathsAfter, Real reach, Real mySpeed, Real comfortDecel,
                                  const CrosswalkPeople& people) {
    CrosswalkAhead best;
    const engine::LaneGraph& roads = model.laneLevel;
    // (how far I need to stop braking no harder than that, for a person who is only waiting)
    const Real stopping = comfortDecel > 0 ? mySpeed * mySpeed / (2 * comfortDecel) : Real(0);
    Real start = -along;   // where the path begins, from my front
    for (std::size_t k = 0; k <= pathsAfter.size(); ++k) {
        const engine::PathId pid = k == 0 ? path : pathsAfter[k - 1];
        if (!pid.valid() || pid.index >= roads.paths.size()) break;
        if (start > reach) break;
        const engine::Path& P = roads.paths[pid.index];
        for (uint32_t i = P.crossings.first; i < P.crossings.end() && i < roads.pathCrossings.size(); ++i) {
            const engine::CrossingPoint& x = roads.crossings[roads.pathCrossings[i].index];
            if (x.otherSide != engine::OtherSide::Crosswalk || x.a != pid) continue;
            const Real begins = start + x.aFrom;
            if (begins < 0 || begins > reach) continue;   // already over it (committed), or beyond my look
            if (best.found && begins >= best.stopAt) continue;
            const uint32_t id = model.crosswalkOfLane(x.other);
            const engine::ModelCrosswalk* cw = model.crosswalk(id);
            if (!cw || id >= people.on.size()) continue;
            const bool on = people.on[id] != 0;
            const bool waiting = people.waiting[id] != 0 && cw->control != engine::CrosswalkControl::Lights &&
                                 begins >= stopping;
            if (!on && !waiting) continue;
            best.found = true;
            best.crosswalk = id;
            best.stopAt = begins;
            best.path = pid;
            best.someoneOn = on;
        }
        start += P.length;
    }
    return best;
}

// A HAIR OF SLACK in nearestOn and ThingGrid::beyond (ADR-0534): a point the centre line itself would measure exactly at
// the reach is never passed over by the box's test (relative, and absolute for a reach of 0)
constexpr Real kBeyondSlack = 1e-9;

OnLine nearestOn(const engine::LaneGraph& roads, engine::PathId path, const engine::Vec2& p, Real within) {
    OnLine best;
    best.away = -1;
    const engine::Path& P = roads.paths[path.index];
    // (a segment's box farther than `within` holds no point within it; a hair of slack, so one measured at exactly
    // `within` is never passed over)
    const Real farD2 = within >= 0 ? within * within * (Real(1) + kBeyondSlack) + kBeyondSlack : Real(-1);
    for (uint32_t k = P.curve.first; k + 1 < P.curve.end(); ++k) {
        const engine::Vec2 a = roads.points[k], b = roads.points[k + 1];
        if (farD2 >= 0) {
            const Real dx = std::max(Real(0), std::max(std::min(a.x, b.x) - p.x, p.x - std::max(a.x, b.x)));
            const Real dy = std::max(Real(0), std::max(std::min(a.y, b.y) - p.y, p.y - std::max(a.y, b.y)));
            if (dx * dx + dy * dy > farD2) continue;
        }
        const engine::Vec2 ab = b - a;
        const Real len2 = ab.lengthSquared();
        const Real s = len2 > 0 ? std::clamp(((p - a).x * ab.x + (p - a).y * ab.y) / len2, Real(0), Real(1)) : Real(0);
        const engine::Vec2 q = a + ab * s;
        const Real away = (p - q).length();
        if (best.away >= 0 && away >= best.away) continue;
        const Real len = std::sqrt(len2);
        const engine::Vec2 dir = len > 0 ? ab * (1 / len) : engine::Vec2(1, 0);
        best.away = away;
        best.along = roads.along[k] + s * len;
        // (facing +z the driver's left is +x: the left of a heading (x, z) is (z, -x))
        best.side = (p - q).x * dir.y - (p - q).y * dir.x;
    }
    return best;
}

void ThingGrid::build(const std::vector<RoadThing>& things, const engine::LaneGraph& roads, Real driverReach,
                      const std::vector<engine::Vec2>* around, Real aroundReach) {
    if (roads_ != &roads || pathCount_ != roads.paths.size()) {
        roads_ = &roads;
        pathCount_ = roads.paths.size();
        pathBoxes_.resize(pathCount_);
        pathCells_.clear();
        pathCoarse_.clear();
        for (std::size_t i = 0; i < pathCount_; ++i) {
            const engine::Path& P = roads.paths[i];
            PathBox b;
            for (uint32_t k = P.curve.first; k < P.curve.end(); ++k) {
                const engine::Vec2 q = roads.points[k];
                b.lo = engine::Vec2(std::min(b.lo.x, q.x), std::min(b.lo.y, q.y));
                b.hi = engine::Vec2(std::max(b.hi.x, q.x), std::max(b.hi.y, q.y));
            }
            pathBoxes_[i] = b;
            if (P.curve.count < 2) continue;
            // (its segments' cells, each path once in a cell)
            std::vector<uint64_t> keys;
            for (uint32_t k = P.curve.first; k + 1 < P.curve.end(); ++k) {
                const engine::Vec2 a = roads.points[k], e = roads.points[k + 1];
                boxCells(static_cast<int64_t>(std::floor(std::min(a.x, e.x) / kCell)),
                         static_cast<int64_t>(std::floor(std::max(a.x, e.x) / kCell)),
                         static_cast<int64_t>(std::floor(std::min(a.y, e.y) / kCell)),
                         static_cast<int64_t>(std::floor(std::max(a.y, e.y) / kCell)), keys);
            }
            std::sort(keys.begin(), keys.end());
            keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
            for (const uint64_t key : keys) pathCells_[key].push_back(static_cast<uint32_t>(i));
            // ...and in the coarse cells, for choosing which paths get lists (`around`)
            keys.clear();
            for (uint32_t k = P.curve.first; k + 1 < P.curve.end(); ++k) {
                const engine::Vec2 a = roads.points[k], e = roads.points[k + 1];
                boxCells(static_cast<int64_t>(std::floor(std::min(a.x, e.x) / kAroundCell)),
                         static_cast<int64_t>(std::floor(std::max(a.x, e.x) / kAroundCell)),
                         static_cast<int64_t>(std::floor(std::min(a.y, e.y) / kAroundCell)),
                         static_cast<int64_t>(std::floor(std::max(a.y, e.y) / kAroundCell)), keys);
            }
            std::sort(keys.begin(), keys.end());
            keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
            for (const uint64_t key : keys) pathCoarse_[key].push_back(static_cast<uint32_t>(i));
        }
        onPath_.assign(pathCount_, {});
        listed_.clear();
        stamp_.assign(pathCount_, 0);
        stampNow_ = 0;
        pathListed_.assign(pathCount_, 0);
        buildNo_ = 0;
    }
    std::chrono::steady_clock::time_point clock = std::chrono::steady_clock::now();
    const auto lap = [&clock]() {
        const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(now - clock).count();
        clock = now;
        return ms;
    };
    lastListsMs_ = 0;
    for (std::pair<const uint64_t, std::vector<uint32_t>>& c : cells_) c.second.clear();
    count_ = things.size();
    widest_ = 0;
    for (uint32_t i = 0; i < things.size(); ++i) {
        const RoadThing& th = things[i];
        widest_ = std::max(widest_, th.halfAcross);
        cells_[key(static_cast<int64_t>(std::floor(th.at.x / kCell)), static_cast<int64_t>(std::floor(th.at.y / kCell)))].push_back(i);
    }
    // THE LISTS (onPath): each thing measured once against each path whose line comes within reach of it
    for (const uint32_t p : listed_) onPath_[p].clear();
    listed_.clear();
    lastIndexMs_ = lap();
    driverReach_ = driverReach;
    if (driverReach < 0) return;
    // WHICH PATHS GET LISTS: every one, or those with a cell near where the drivers are (around)
    everyPath_ = around == nullptr;
    if (++buildNo_ == 0) {   // (the numbers wrapped: start them again)
        std::fill(pathListed_.begin(), pathListed_.end(), 0);
        buildNo_ = 1;
    }
    if (around) {
        // (the drivers' coarse cells, each once, and those within aroundReach of them: in a full city hundreds of cars
        // share a few dozen)
        std::vector<uint64_t> at, keys;
        for (const engine::Vec2 p : *around)
            at.push_back(key(static_cast<int64_t>(std::floor(p.x / kAroundCell)), static_cast<int64_t>(std::floor(p.y / kAroundCell))));
        std::sort(at.begin(), at.end());
        at.erase(std::unique(at.begin(), at.end()), at.end());
        const int64_t pad = static_cast<int64_t>(std::ceil(aroundReach / kAroundCell));
        for (const uint64_t c : at) {
            const int64_t cx = static_cast<int64_t>(static_cast<int32_t>(c >> 32)), cz = static_cast<int64_t>(static_cast<int32_t>(c & 0xffffffff));
            boxCells(cx - pad, cx + pad, cz - pad, cz + pad, keys);
        }
        std::sort(keys.begin(), keys.end());
        keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
        for (const uint64_t k : keys) {
            const std::unordered_map<uint64_t, std::vector<uint32_t>>::const_iterator cell = pathCoarse_.find(k);
            if (cell == pathCoarse_.end()) continue;
            for (const uint32_t p : cell->second) pathListed_[p] = buildNo_;
        }
    }
    for (uint32_t i = 0; i < things.size(); ++i) {
        const RoadThing& th = things[i];
        const Real reach = driverReach + th.halfAcross + kComingWiden;
        if (++stampNow_ == 0) {   // (the stamps wrapped: start them again)
            std::fill(stamp_.begin(), stamp_.end(), 0);
            stampNow_ = 1;
        }
        const int64_t x0 = static_cast<int64_t>(std::floor((th.at.x - reach) / kCell)), x1 = static_cast<int64_t>(std::floor((th.at.x + reach) / kCell));
        const int64_t z0 = static_cast<int64_t>(std::floor((th.at.y - reach) / kCell)), z1 = static_cast<int64_t>(std::floor((th.at.y + reach) / kCell));
        for (int64_t x = x0; x <= x1; ++x)
            for (int64_t z = z0; z <= z1; ++z) {
                const std::unordered_map<uint64_t, std::vector<uint32_t>>::const_iterator cell = pathCells_.find(key(x, z));
                if (cell == pathCells_.end()) continue;
                for (const uint32_t p : cell->second) {
                    if (stamp_[p] == stampNow_ || !listedThisBuild(p)) continue;
                    stamp_[p] = stampNow_;
                    if (beyond(engine::PathId{p}, th.at, reach)) continue;
                    const OnLine on = nearestOn(roads, engine::PathId{p}, th.at, reach);
                    if (on.away < 0 || on.away > reach) continue;
                    if (onPath_[p].empty()) listed_.push_back(p);
                    onPath_[p].push_back({i, on});
                }
            }
    }
    lastListsMs_ = lap();
}

const std::vector<ThingGrid::OnPath>* ThingGrid::onPath(engine::PathId path, Real reach) const {
    if (driverReach_ < 0 || reach > driverReach_ || path.index >= onPath_.size() || !listedThisBuild(path.index))
        return nullptr;
    return &onPath_[path.index];
}

// m: the slack over the reach a thing is looked for near a path's line by (ADR-0564)
constexpr Real kNearPathSlack = 1.0;

bool ThingGrid::beyond(engine::PathId path, engine::Vec2 p, Real reach) const {
    if (path.index >= pathBoxes_.size()) return false;
    const PathBox& b = pathBoxes_[path.index];
    if (b.lo.x > b.hi.x) return false;
    const Real dx = std::max(Real(0), std::max(b.lo.x - p.x, p.x - b.hi.x));
    const Real dy = std::max(Real(0), std::max(b.lo.y - p.y, p.y - b.hi.y));
    const Real r = reach * (Real(1) + kBeyondSlack) + kBeyondSlack;
    return dx * dx + dy * dy > r * r;
}

void ThingGrid::boxCells(int64_t x0, int64_t x1, int64_t z0, int64_t z1, std::vector<uint64_t>& keys) {
    for (int64_t x = x0; x <= x1; ++x)
        for (int64_t z = z0; z <= z1; ++z) keys.push_back(key(x, z));
}

void ThingGrid::thingsIn(std::vector<uint64_t>& keys, std::vector<uint32_t>& out) const {
    std::sort(keys.begin(), keys.end());
    keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
    out.clear();
    for (const uint64_t k : keys) {
        const std::unordered_map<uint64_t, std::vector<uint32_t>>::const_iterator c = cells_.find(k);
        if (c != cells_.end()) out.insert(out.end(), c->second.begin(), c->second.end());
    }
    std::sort(out.begin(), out.end());
}

bool ThingGrid::nearPath(engine::PathId path, Real reach, std::vector<uint32_t>& out) const {
    if (!roads_ || path.index >= roads_->paths.size()) return false;
    const engine::Path& P = roads_->paths[path.index];
    std::vector<uint64_t> keys;
    for (uint32_t k = P.curve.first; k + 1 < P.curve.end(); ++k) {
        const engine::Vec2 a = roads_->points[k], b = roads_->points[k + 1];
        boxCells(static_cast<int64_t>(std::floor((std::min(a.x, b.x) - reach) / kCell)),
                 static_cast<int64_t>(std::floor((std::max(a.x, b.x) + reach) / kCell)),
                 static_cast<int64_t>(std::floor((std::min(a.y, b.y) - reach) / kCell)),
                 static_cast<int64_t>(std::floor((std::max(a.y, b.y) + reach) / kCell)), keys);
        if (keys.size() > count_) return false;
    }
    thingsIn(keys, out);
    return true;
}

ThingAhead findThingAhead(const engine::LaneGraph& roads, engine::PathId path, Real along,
                          const std::vector<engine::PathId>& pathsAfter, Real reach, Real myHalfWidth, Real myOffset,
                          Real clearance, const std::vector<RoadThing>& things, Real mySpeed, const ThingGrid* grid) {
    ThingAhead best;
    std::vector<uint32_t> nearby;
    if (things.empty() || !path.valid() || path.index >= roads.paths.size()) return best;
    Real start = -along;   // my front to the start of the path looked along
    for (std::size_t k = 0; k <= pathsAfter.size(); ++k) {
        const engine::PathId pid = k == 0 ? path : pathsAfter[k - 1];
        if (!pid.valid() || pid.index >= roads.paths.size()) break;
        if (start > reach) break;
        const engine::Path& P = roads.paths[pid.index];
        if (P.curve.count < 2) {
            start += P.length;
            continue;
        }
        const engine::Vec2 first = roads.points[P.curve.first];
        // ONE THING, where it lies on this path's line: is it in my way, nearer than the best so far?
        const auto consider = [&](const RoadThing& th, const OnLine& on) {
            const Real across = myHalfWidth + th.halfAcross + clearance;
            if ((th.at - first).length() > P.length + across) return;
            if (on.away < 0 || on.away > across + kComingWiden) return;
            // beside the path's stretch, not off one of its ends
            if (on.away > std::fabs(on.side) + clearance) return;
            const Real lateral = on.side - myOffset;
            const Real d = start + on.along - th.halfAcross;
            if (std::fabs(lateral) > across) {
                // not in my way yet: is it coming into it? Moving toward my line, reaching my side of it before I reach
                // it, and a little after (kComingMargin)
                if (std::fabs(lateral) > across + kComingWiden) return;
                const engine::Vec2 dir = roads.directionAt(pid, on.along);
                const Real toward = th.velocity.x * dir.y - th.velocity.y * dir.x;   // (+ toward the kerb side)
                if (!(lateral * toward < 0)) return;
                const Real theirs = (std::fabs(lateral) - across) / std::fabs(toward);
                const Real mine = std::max(Real(0), d) / std::max(mySpeed, kComingSlowest);
                if (theirs > mine + kComingMargin) return;
            }
            if (start + on.along + th.halfAcross < 0) return;   // behind my front
            if (d > reach) return;
            if (best.found && d >= best.distance) return;
            const engine::Vec2 dir = roads.directionAt(pid, on.along);
            best.found = true;
            best.id = th.id;
            best.person = th.person;
            best.distance = d;
            best.speed = th.velocity.x * dir.x + th.velocity.y * dir.y;
            best.moves = th.velocity.length();
            best.side = on.side;
            best.halfAcross = th.halfAcross;
            best.path = pid;
            // room to go round it, inside my lane: my body clear of it and of the lane's edges by the clearance
            const Real lane = P.width * Real(0.5);
            const Real left = on.side + th.halfAcross + clearance + myHalfWidth;
            const Real right = on.side - th.halfAcross - clearance - myHalfWidth;
            const bool leftFits = left + myHalfWidth <= lane;
            const bool rightFits = right - myHalfWidth >= -lane;
            best.roomToPass = leftFits || rightFits;
            best.passOffset = !best.roomToPass ? Real(0)
                              : leftFits && (!rightFits || std::fabs(left) <= std::fabs(right)) ? left
                                                                                                  : right;
        };
        // (the things beside the path, measured once this tick by the grid, #395; otherwise measured here)
        if (const std::vector<ThingGrid::OnPath>* listed = grid ? grid->onPath(pid, myHalfWidth + clearance) : nullptr) {
            for (const ThingGrid::OnPath& o : *listed) consider(things[o.thing], o.on);
            start += P.length;
            continue;
        }
        // (only the things near the path's line can be in its way: no farther from it than my reach across and the
        // coming widening, nearestOn's test below; a metre of slack over the cells' edges. A disc round the path's start
        // as wide as the path is long, ADR-0534, held every one of them too, and twice as many more: ADR-0564)
        const bool someOnly = grid && grid->nearPath(pid, myHalfWidth + clearance + grid->widest() + kComingWiden + kNearPathSlack, nearby);
        const std::size_t looked = someOnly ? nearby.size() : things.size();
        for (std::size_t n = 0; n < looked; ++n) {
            const RoadThing& th = things[someOnly ? nearby[n] : n];
            const Real across = myHalfWidth + th.halfAcross + clearance;
            if ((th.at - first).length() > P.length + across) continue;
            // (farther from the path's box than across and the coming widening: nearestOn would put it beyond them too)
            if (grid && grid->beyond(pid, th.at, across + kComingWiden)) continue;
            consider(th, nearestOn(roads, pid, th.at));
        }
        start += P.length;
    }
    return best;
}

bool registerThingFacts(FactRegistry& registry, std::vector<std::string>* problems) {
    std::vector<FactSpec> specs;
    specs.push_back(spec(kFactThingAhead, FactKind::YesNo, UnitFamily::Ratio, noticeThingAhead,
                         "something is in my way, along my way ahead within my look-ahead (about its path, and how far)"));
    specs.push_back(spec(kFactThingGap, FactKind::Number, UnitFamily::Length, noticeThingGap,
                         "how far ahead the thing in my way is, my front to its near side (m)"));
    FactSpec stop = spec(kFactThingStop, FactKind::Place, UnitFamily::Length, noticeThingStop,
                         "where I stop short of the thing in my way: thing_stand_off before it, or the line of a junction "
                         "beyond which it leaves me no room");
    stop.numbers.push_back(need(kNumberThingStandOff, UnitFamily::Length));
    specs.push_back(stop);
    specs.push_back(spec(kFactThingSpeed, FactKind::Number, UnitFamily::Speed, noticeThingSpeed,
                         "how fast the thing in my way moves along my way (m/s; below zero toward me)"));
    specs.push_back(spec(kFactThingStood, FactKind::Number, UnitFamily::Time, noticeThingStood,
                         "how long the thing in my way has stood still there (s; 0 while it moves)"));
    specs.push_back(spec(kFactWaited, FactKind::Number, UnitFamily::Time, noticeWaited,
                         "how long I have stood behind the thing in my way (s; 0 while I move)"));
    specs.push_back(spec(kFactThingStays, FactKind::YesNo, UnitFamily::Ratio, noticeThingStays,
                         "the thing in my way will not move by itself: a car nobody drives, standing still"));
    FactSpec room = spec(kFactRoomToPass, FactKind::YesNo, UnitFamily::Ratio, noticeRoomToPass,
                         "there is room to go round the thing in my way, pass_clearance beside it");
    room.numbers.push_back(need(kNumberPassClearance, UnitFamily::Length));
    specs.push_back(room);
    // PEOPLE ON CROSSWALKS (ADR-0452). Their numbers are read where the rule set states them (a rule set without them
    // gives no crosswalk facts: nobody is seen at a crosswalk).
    FactSpec person = spec(kFactCrosswalkPerson, FactKind::YesNo, UnitFamily::Ratio, noticeCrosswalkPerson,
                           "someone is on a crosswalk ahead of me that my way crosses, or waits at its kerb plainly about to "
                           "cross where no lights run it and I can still stop for them comfortably");
    person.numbers.push_back(need(kNumberCrosswalkDecel, UnitFamily::Acceleration));
    specs.push_back(person);
    FactSpec cwStop = spec(kFactCrosswalkStop, FactKind::Place, UnitFamily::Length, noticeCrosswalkStop,
                           "where I stop for the people at the crosswalk ahead: crosswalk_stand_off before my way reaches it");
    cwStop.numbers.push_back(need(kNumberCrosswalkStandOff, UnitFamily::Length));
    specs.push_back(cwStop);
    bool ok = true;
    for (FactSpec& s : specs) {
        std::string why;
        if (registry.add(std::move(s), &why) == kNoFact) {
            ok = false;
            if (problems) problems->push_back(why);
        }
    }
    ReaderSpec reader;
    reader.name = kThingReaderName;
    reader.meaning = "looks for the things in each driver's way and carries out going round them";
    reader.numbers.push_back(need(kNumberThingStandOff, UnitFamily::Length));
    reader.numbers.push_back(need(kNumberPassClearance, UnitFamily::Length));
    std::string why;
    if (!registry.addReader(reader, &why)) {
        ok = false;
        if (problems) problems->push_back(why);
    }
    return ok;
}

bool registerThingAnswers(AnswerVocabulary& vocabulary, std::string* why) {
    return vocabulary.addAction(kActionHorn, "sound the horn at what stands in my way", why) != kNoAction &&
           vocabulary.addIntention(kIntentionPass, {kWordSwerve}, "go round what is in my way, to the side of my line",
                                   why) != kNoIntentionKind &&
           vocabulary.addIntention(kIntentionWay, {kWordAnother},
                                   "find another way from where I am, round the stretch where something stands", why) !=
               kNoIntentionKind;
}

bool hasThingStep(const FactRegistry& registry) { return registry.findReader(kThingReaderName) != nullptr; }

}  // namespace driving
