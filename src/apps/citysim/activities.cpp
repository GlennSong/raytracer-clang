#include "activities.h"

namespace citysim {

const char* spotKindName(SpotKind k) {
    switch (k) {
        case SpotKind::Sit: return "sit";
        case SpotKind::Lie: return "lie";
        case SpotKind::Stand: return "stand";
        case SpotKind::Jog: return "jog";
        case SpotKind::Play: return "play";
        case SpotKind::Watch: return "watch";
        default: return "?";
    }
}

bool spotKindFromName(const std::string& name, SpotKind& out) {
    for (int i = 0; i < static_cast<int>(SpotKind::Count); ++i)
        if (name == spotKindName(static_cast<SpotKind>(i))) { out = static_cast<SpotKind>(i); return true; }
    return false;
}

const char* formationName(Formation f) {
    switch (f) {
        case Formation::Roam: return "roam";
        case Formation::Circle: return "circle";
        case Formation::Pair: return "pair";
        case Formation::Spread: return "spread";
    }
    return "?";
}

const char* rideName(Ride r) {
    switch (r) {
        case Ride::Skateboard: return "skateboard";
        case Ride::Scooter: return "scooter";
        default: return "none";
    }
}

bool rideFromName(const std::string& name, Ride& out) {
    for (Ride r : {Ride::None, Ride::Skateboard, Ride::Scooter})
        if (name == rideName(r)) { out = r; return true; }
    return false;
}

const char* poseName(Pose p) {
    switch (p) {
        case Pose::Stand: return "stand";
        case Pose::SitGround: return "sit_ground";
        case Pose::Lie: return "lie";
    }
    return "?";
}

uint32_t spotTagFromName(const std::string& name) {
    if (name == "campus") return spot_tag::kCampus;
    if (name == "park") return spot_tag::kPark;
    if (name == "sports") return spot_tag::kSports;
    if (name == "beach") return spot_tag::kBeach;
    if (name == "transit") return spot_tag::kTransit;
    return 0;
}

}  // namespace citysim

#include <cstdio>

namespace citysim {

int ActivityCatalog::find(const std::string& name) const {
    for (std::size_t i = 0; i < defs.size(); ++i)
        if (defs[i].name == name) return static_cast<int>(i);
    return -1;
}

std::string ActivityCatalog::describe() const {
    std::string out;
    char b[256];
    for (const ActivityDef& d : defs) {
        out += "activity " + d.name + " sites";
        for (const std::string& s : d.sites) out += " " + s;
        std::snprintf(b, sizeof b, " tags=%u exclude=%u hours=%g-%g minutes=%g-%g dist=%g-%g nearest=%d walkers=%d shift=%d own=%d home=%d perform=%d\n",
                      d.tags, d.exclude, d.hourLo, d.hourHi, d.minutesLo, d.minutesHi, d.distLo, d.distHi, d.nearest,
                      d.walkersOnly ? 1 : 0, d.inShift ? 1 : 0, d.bringOwnEighths, d.fromHome ? 1 : 0, static_cast<int>(d.perform));
        out += b;
        for (const RoleDef& r : d.roles) {
            std::string idles;
            for (const std::string& i : r.idles) idles += (idles.empty() ? "" : ",") + i;
            std::snprintf(b, sizeof b, "  role %s n=%d speed=%g-%g zone=%d pose=%s%s%s\n", r.name.c_str(), r.n, r.speedLo,
                          r.speedHi, r.zone, poseName(r.pose), idles.empty() ? "" : " idle=", idles.c_str());
            out += b;
        }
        if (!d.roles.empty() || !d.during.empty()) {
            std::snprintf(b, sizeof b, "  group min=%d gather=%g swap=%g during=%s formation=%s radius=%g\n", d.minPlayers,
                          d.gatherMinutes, d.swapAt, d.during.c_str(), formationName(d.formation), d.radius);
            out += b;
        }
        if (d.ride != Ride::None) {
            std::snprintf(b, sizeof b, "  ride %s pace=%g-%g\n", rideName(d.ride), d.paceLo, d.paceHi);
            out += b;
        }
        if (!d.refills.empty() || !d.forRoles.empty() || !d.notForRoles.empty() || d.first) {
            out += "  refills";
            for (const std::pair<std::string, double>& r : d.refills) { std::snprintf(b, sizeof b, " %s=%g", r.first.c_str(), r.second); out += b; }
            out += " for";
            for (const std::string& r : d.forRoles) out += " " + r;
            out += " not_for";
            for (const std::string& r : d.notForRoles) out += " " + r;
            out += d.first ? " first\n" : "\n";
        }
    }
    return out;
}

void siteKindMinutes(const std::string& k, double& lo, double& hi) {
    // what each kind of place keeps a visitor (the old arrival switch, in minutes)
    if (k == "cafe") { lo = 15; hi = 30; }
    else if (k == "restaurant") { lo = 30; hi = 60; }
    else if (k == "bar") { lo = 40; hi = 90; }
    else if (k == "club") { lo = 60; hi = 150; }
    else if (k == "supermarket") { lo = 12; hi = 24; }
    else if (k == "civic" || k == "teaching") { lo = 18; hi = 36; }
    else if (k == "park" || k == "field") { lo = 6; hi = 15; }
    else if (k == "library") { lo = 30; hi = 72; }
    else if (k == "quad") { lo = 6; hi = 18; }
    else if (k == "seat" || k == "bed" || k == "stand" || k == "watch") { lo = 4.8; hi = 15; }
    else if (k == "loop") { lo = 19.8; hi = 34.8; }
    else if (k == "street") { lo = 0.6; hi = 2.4; }
    else if (k == "pitch") { lo = 30; hi = 45; }
    else if (k == "lawn") { lo = 15; hi = 40; }
    else if (k == "beach") { lo = 30; hi = 90; }   // a spell on the sand
    else { lo = 6; hi = 18; }   // a shop, anything else
}

}  // namespace citysim
