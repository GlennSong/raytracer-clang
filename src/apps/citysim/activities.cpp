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

const Menu* ActivityCatalog::menu(const std::string& name) const {
    for (const Menu& m : menus)
        if (m.name == name) return &m;
    return nullptr;
}

std::string ActivityCatalog::describe() const {
    std::string out;
    char b[256];
    for (const ActivityDef& d : defs) {
        out += "activity " + d.name + " sites";
        for (const std::string& s : d.sites) out += " " + s;
        std::snprintf(b, sizeof b, " tags=%u exclude=%u hours=%g-%g minutes=%g-%g dist=%g-%g nearest=%d perSite=%d walkers=%d shift=%d own=%d home=%d perform=%d\n",
                      d.tags, d.exclude, d.hourLo, d.hourHi, d.minutesLo, d.minutesHi, d.distLo, d.distHi, d.nearest, d.perSite ? 1 : 0,
                      d.walkersOnly ? 1 : 0, d.inShift ? 1 : 0, d.bringOwnEighths, d.fromHome ? 1 : 0, static_cast<int>(d.perform));
        out += b;
        for (const RoleDef& r : d.roles) {
            std::snprintf(b, sizeof b, "  role %s n=%d speed=%g-%g zone=%d pose=%s\n", r.name.c_str(), r.n, r.speedLo, r.speedHi,
                          r.zone, poseName(r.pose));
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
    }
    for (const Menu& m : menus) {
        out += "menu " + m.name + "\n";
        for (const MenuBand& band : m.bands) {
            std::snprintf(b, sizeof b, "  band %g-%g:", band.hourLo, band.hourHi);
            out += b;
            for (const MenuEntry& e : band.first) { std::snprintf(b, sizeof b, " first %s %g", e.activity.c_str(), e.chance); out += b; }
            for (const MenuEntry& e : band.pick) { std::snprintf(b, sizeof b, " pick %s %g", e.activity.c_str(), e.weight); out += b; }
            out += "\n";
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

ActivityCatalog defaultActivityCatalog() {
    ActivityCatalog c;
    auto def = [&](const char* name, std::vector<std::string> sites) -> ActivityDef& {
        ActivityDef d;
        d.name = name;
        d.sites = std::move(sites);
        c.defs.push_back(d);
        return c.defs.back();
    };
    // A DAY OFF'S STOPS (the old pickOuting): a sit on a bench, a trip across town, the local places by kind (each
    // place counts: three cafes, three times the chance of a coffee), or a walk round the block.
    { ActivityDef& d = def("bench", {"seat"}); d.distLo = 30; d.distHi = 500; d.nearest = 4; d.perform = Perform::Spot;
      d.exclude = spot_tag::kTransit; }   // (nobody walks 500 m to sit in a bus shelter, ADR-0575)
    { ActivityDef& d = def("across_town", {"park", "quad", "field", "civic", "library", "teaching", "restaurant", "cafe"});
      d.distLo = 1200; d.distHi = 3000; }
    { ActivityDef& d = def("park_visit", {"park", "quad", "field"}); d.distLo = 60; d.perSite = true; d.perform = Perform::Outside; }
    { ActivityDef& d = def("coffee", {"cafe"}); d.distLo = 60; d.perSite = true; }
    { ActivityDef& d = def("browse", {"shop"}); d.distLo = 60; d.perSite = true; }
    { ActivityDef& d = def("groceries", {"supermarket"}); d.distLo = 60; d.perSite = true; }
    { ActivityDef& d = def("meal", {"restaurant"}); d.distLo = 60; d.perSite = true; d.hourLo = 11.5; d.hourHi = 21.5; }
    { ActivityDef& d = def("civic_visit", {"civic", "library", "teaching"}); d.distLo = 60; d.perSite = true; }
    // (on foot only: a driver's wander rest swapped its pose ~21 m -- agents_never_teleport, once drivers went out at night)
    { ActivityDef& d = def("walk_round_block", {"street"}); d.distLo = 150; d.distHi = 450; d.perform = Perform::Wander;
      d.walkersOnly = true; }
    // LUNCH OUT (the old pickLunch): walkers in their shift, three in eight brought theirs, one of the four nearest
    // open cafes or restaurants within 600 m
    { ActivityDef& d = def("lunch", {"cafe", "restaurant"}); d.distHi = 600; d.nearest = 4; d.walkersOnly = true;
      d.inShift = true; d.bringOwnEighths = 3; }
    // A STUDENT'S BREAK (the old pickCampusBreak): a campus bench (the quad's, the bleachers), a run round the track,
    // the library, the quad
    { ActivityDef& d = def("campus_bench", {"seat"}); d.tags = spot_tag::kCampus; d.distHi = 600; d.nearest = 6;
      d.perform = Perform::Spot; }
    { ActivityDef& d = def("jog", {"loop"}); d.tags = spot_tag::kCampus; d.distHi = 900; d.nearest = 6; d.perform = Perform::Spot; }
    { ActivityDef& d = def("study", {"library"}); d.distHi = 1e9; d.nearest = 1; }
    { ActivityDef& d = def("quad_time", {"quad"}); d.distHi = 1e9; d.nearest = 1; d.perform = Perform::Outside; }
    // A KICKABOUT on the campus pitch: two sides of five, each in its half, swapping ends at half time; it starts with
    // six there, and is given up if it has not after twenty minutes
    { ActivityDef& d = def("kickabout", {"pitch"}); d.tags = spot_tag::kCampus; d.distHi = 900; d.nearest = 3;
      d.perform = Perform::Roam; d.minutesLo = 30; d.minutesHi = 45; d.minPlayers = 6; d.gatherMinutes = 20; d.swapAt = 0.5;
      RoleDef home; home.name = "home"; home.n = 5; home.speedLo = 1.5; home.speedHi = 4.0; home.zone = 0;
      RoleDef away = home; away.name = "away"; away.zone = 1;
      d.roles = {home, away}; }
    // ...and watching it from the stand
    { ActivityDef& d = def("watch_game", {"seat"}); d.tags = spot_tag::kSports; d.distHi = 900; d.nearest = 6;
      d.perform = Perform::Spot; d.minutesLo = 15; d.minutesHi = 40; d.during = "kickabout"; }

    // ON THE LAWNS (a park's, the quad's): groups that settle rather than run about. A CHAT -- a ring standing,
    // facing in, that anyone passing may join (up to six); a PICNIC -- a ring sitting on the grass; SUNBATHING -- lying
    // side by side; CATCH -- two, ten metres apart, stepping about
    auto lawnGroup = [&](const char* name, Formation f, double radius, const char* role, int n, Pose pose, int minP,
                         double gather, double mLo, double mHi, double hLo, double hHi) {
        ActivityDef& d = def(name, {"lawn"});
        d.distHi = 650; d.nearest = 4; d.perform = Perform::Roam; d.formation = f; d.radius = radius;
        d.minPlayers = minP; d.gatherMinutes = gather; d.minutesLo = mLo; d.minutesHi = mHi; d.hourLo = hLo; d.hourHi = hHi;
        RoleDef r; r.name = role; r.n = n; r.pose = pose; r.speedLo = 1.1; r.speedHi = 1.6;
        d.roles = {r};
    };
    // ...and ON THE BEACH (a beach town's sand; Glenn: "people actually hanging out on the beach lounging and sunbathing")
    lawnGroup("chat", Formation::Circle, 0.8, "talker", 6, Pose::Stand, 2, 12, 10, 25, 7, 22);
    c.defs.back().sites = {"lawn", "plaza", "beach"};   // (chat: on a paseo too, an open-air mall's plaza)
    lawnGroup("picnic", Formation::Circle, 0.85, "picnicker", 4, Pose::SitGround, 1, 15, 30, 60, 11, 15.5);
    c.defs.back().sites = {"lawn", "beach"};
    lawnGroup("sunbathe", Formation::Spread, 1.6, "sunbather", 2, Pose::Lie, 1, 10, 20, 45, 10, 17);
    c.defs.back().sites = {"lawn", "beach"};
    lawnGroup("catch", Formation::Pair, 9.0, "catcher", 2, Pose::Stand, 2, 10, 10, 25, 9, 20);
    c.defs.back().sites = {"lawn", "beach"};
    // A DAY AT THE BEACH (Glenn: "people actually hanging out on the beach lounging and sunbathing"): an hour or two on
    // the sand, lying out in fours, worth a longer walk than a lawn
    lawnGroup("beach_day", Formation::Spread, 2.0, "sunbather", 4, Pose::Lie, 1, 10, 60, 150, 10, 18);
    c.defs.back().sites = {"beach"};
    c.defs.back().distHi = 2000;
    // ...or on a LOUNGER under an umbrella (Glenn, 2026-11-02: "lounge chairs -- a new type of chair that the agents and
    // player can use"): the beach's row for hire, one of the six nearest free
    { ActivityDef& d = def("lounger", {"bed"}); d.tags = spot_tag::kBeach; d.distHi = 2000; d.nearest = 6;
      d.perform = Perform::Spot; d.minutesLo = 60; d.minutesHi = 150; d.hourLo = 9; d.hourHi = 18; }
    // ...and A STROLL on the sand (Glenn: "people walking around the beach too -- on the sand"): up to three, ambling
    // from point to point along the shore's wet sand
    { ActivityDef& d = def("beach_stroll", {"shore"}); d.distHi = 2000; d.nearest = 4; d.perform = Perform::Roam;
      d.formation = Formation::Roam; d.minPlayers = 1; d.gatherMinutes = 15; d.minutesLo = 15; d.minutesHi = 40;
      d.hourLo = 8; d.hourHi = 20;
      RoleDef r; r.name = "stroller"; r.n = 3; r.pose = Pose::Stand; r.speedLo = 0.8; r.speedHi = 1.2;
      d.roles = {r}; }

    // THE ERRAND on the way home (the old fixed "shop near home"): a supermarket or a store near HOME, one of the three
    // nearest open
    { ActivityDef& d = def("errand", {"supermarket", "shop"}); d.fromHome = true; d.distHi = 700; d.nearest = 3; }

    // THE NIGHT (Glenn: "we would want restaurants and clubs and such for a night life ... College clubs"): dinner
    // out, drinks at a bar, a club late, a college club's meeting on campus. Farther than a day's stops: a night out
    // is worth the walk (or the bus).
    { ActivityDef& d = def("dinner", {"restaurant"}); d.distLo = 60; d.distHi = 1200; d.perSite = true; d.hourLo = 17.5;
      d.hourHi = 22.5; d.minutesLo = 50; d.minutesHi = 100; }
    { ActivityDef& d = def("drinks", {"bar"}); d.distLo = 60; d.distHi = 1200; d.perSite = true; d.hourLo = 16.5;
      d.hourHi = 1.5; }
    { ActivityDef& d = def("clubbing", {"club"}); d.distLo = 100; d.distHi = 2500; d.nearest = 3; d.hourLo = 21.5;
      d.hourHi = 2.5; }
    { ActivityDef& d = def("college_club", {"teaching", "library"}); d.distHi = 1e9; d.nearest = 2; d.hourLo = 18.0;
      d.hourHi = 22.0; d.minutesLo = 50; d.minutesHi = 90; }
    // AN EVENING SHIFT (roles.lua side_job): on a shift night, to the agent's own evening job, there until the evening
    // (the shift) is over -- its length is the shift's, so the stop outlasts it
    { ActivityDef& d = def("side_job", {"side_job"}); d.distHi = 1e9; d.nearest = 1; d.minutesLo = 600; d.minutesHi = 600; }

    // A CHILD'S DAY OUT (Glenn, 2026-11-02: "The kids should at least go and play. Roam around the neighborhood on
    // skateboards or play at parks and playgrounds"): the playground, a game of tag on a park's lawn, a ride round the
    // block on a skateboard or a scooter
    { ActivityDef& d = def("play", {"playground"}); d.distHi = 900; d.nearest = 3; d.perform = Perform::Roam;
      d.formation = Formation::Roam; d.minPlayers = 1; d.gatherMinutes = 15; d.minutesLo = 30; d.minutesHi = 75;
      d.hourLo = 8; d.hourHi = 20;
      RoleDef r; r.name = "kid"; r.n = 8; r.speedLo = 0.8; r.speedHi = 2.6; d.roles = {r}; }
    { ActivityDef& d = def("tag", {"lawn"}); d.distHi = 700; d.nearest = 4; d.perform = Perform::Roam;
      d.formation = Formation::Roam; d.minPlayers = 2; d.gatherMinutes = 10; d.minutesLo = 15; d.minutesHi = 30;
      d.hourLo = 9; d.hourHi = 20;
      RoleDef r; r.name = "runner"; r.n = 6; r.speedLo = 1.2; r.speedHi = 3.2; d.roles = {r}; }
    { ActivityDef& d = def("skate", {"street"}); d.distLo = 150; d.distHi = 600; d.perform = Perform::Wander;
      d.walkersOnly = true; d.hourLo = 8; d.hourHi = 20; d.ride = Ride::Skateboard; d.paceLo = 2.0; d.paceHi = 2.6; }
    { ActivityDef& d = def("scoot", {"street"}); d.distLo = 150; d.distHi = 500; d.perform = Perform::Wander;
      d.walkersOnly = true; d.hourLo = 8; d.hourHi = 20; d.ride = Ride::Scooter; d.paceLo = 1.5; d.paceHi = 2.0; }

    // A DAY OFF, by the hour: coffee and the park in the morning; the shops and lunch at midday; errands and the park
    // in the afternoon; dinner and a coffee in the evening -- a bench or a trip across town now and then all day
    Menu outing;
    outing.name = "outing";
    // (a day at the beach comes first, where there is one in reach: `beach`, its chance)
    auto band = [&](double lo, double hi, double bench, double across, std::vector<MenuEntry> pick, double beach = 0.0) {
        MenuBand b;
        b.hourLo = lo; b.hourHi = hi;
        b.first = {{"bench", bench, 0}, {"across_town", across, 0}};
        if (beach > 0) b.first.insert(b.first.begin(), {{"beach_day", beach, 0}, {"lounger", 0.30, 0}, {"beach_stroll", 0.20, 0}});
        b.pick = std::move(pick);
        outing.bands.push_back(b);
    };
    band(5.0, 10.5, 0.20, 0.10, {{"coffee", 0, 4.0}, {"park_visit", 0, 3.0}, {"groceries", 0, 0.5}, {"civic_visit", 0, 0.3},
                                {"walk_round_block", 0, 3.0}});
    band(10.5, 14.0, 0.25, 0.14, {{"browse", 0, 2.5}, {"meal", 0, 2.0}, {"coffee", 0, 2.0}, {"park_visit", 0, 3.0},
                                 {"civic_visit", 0, 0.7}, {"walk_round_block", 0, 2.0}, {"picnic", 0, 1.5},
                                 {"sunbathe", 0, 0.8}, {"chat", 0, 1.0}}, 0.35);
    band(14.0, 17.5, 0.30, 0.14, {{"browse", 0, 2.5}, {"groceries", 0, 1.5}, {"park_visit", 0, 3.0}, {"coffee", 0, 1.5},
                                 {"civic_visit", 0, 0.7}, {"walk_round_block", 0, 3.0}, {"sunbathe", 0, 1.0},
                                 {"catch", 0, 0.8}, {"chat", 0, 1.0}, {"picnic", 0, 0.5}}, 0.40);
    band(17.5, 23.0, 0.15, 0.10, {{"meal", 0, 3.0}, {"coffee", 0, 1.0}, {"park_visit", 0, 1.5}, {"groceries", 0, 1.0},
                                 {"walk_round_block", 0, 2.0}, {"chat", 0, 1.0}, {"catch", 0, 0.5}});
    band(23.0, 5.0, 0.0, 0.0, {{"walk_round_block", 0, 1.0}, {"park_visit", 0, 0.5}});
    c.menus.push_back(outing);
    Menu errand;
    errand.name = "errand";
    { MenuBand b; b.first = {{"errand", 1.0, 0}}; errand.bands.push_back(b); }
    c.menus.push_back(errand);
    Menu lunch;
    lunch.name = "lunch";
    { MenuBand b; b.first = {{"lunch", 1.0, 0}}; lunch.bands.push_back(b); }
    c.menus.push_back(lunch);
    // the break: lunch out at midday, a run in the late afternoon, else most often a bench, else the library (two in
    // three) or the quad -- the old single roll's thresholds as chances tried in order
    Menu brk;
    brk.name = "student_break";
    // (and on the quad's lawns: a chat, a lie in the sun, a game of catch, a picnic lunch)
    { MenuBand b; b.hourLo = 11.5; b.hourHi = 13.5; b.first = {{"lunch", 0.45, 0}, {"campus_bench", 0.55, 0}};
      b.pick = {{"study", 0, 2.0}, {"quad_time", 0, 1.0}, {"chat", 0, 1.5}, {"picnic", 0, 1.0}, {"sunbathe", 0, 0.6}};
      brk.bands.push_back(b); }
    { MenuBand b; b.hourLo = 15.0; b.hourHi = 19.5;
      b.first = {{"kickabout", 0.2, 0}, {"watch_game", 0.15, 0}, {"jog", 0.25, 0}, {"campus_bench", 0.667, 0}};
      b.pick = {{"study", 0, 2.0}, {"quad_time", 0, 1.0}, {"chat", 0, 1.5}, {"catch", 0, 1.0}, {"sunbathe", 0, 0.6}};
      brk.bands.push_back(b); }
    { MenuBand b; b.first = {{"campus_bench", 0.75, 0}};
      b.pick = {{"study", 0, 2.0}, {"quad_time", 0, 1.0}, {"chat", 0, 1.2}, {"sunbathe", 0, 0.5}}; brk.bands.push_back(b); }
    c.menus.push_back(brk);
    // A NIGHT OUT, by the hour: dinner and a first drink early; drinks and the clubs later; after midnight the clubs
    // and the last bars -- a walk now and then between
    Menu evening;
    evening.name = "evening";
    { MenuBand b; b.hourLo = 16.0; b.hourHi = 21.0;
      b.pick = {{"dinner", 0, 3.0}, {"drinks", 0, 2.0}, {"walk_round_block", 0, 0.8}, {"park_visit", 0, 0.4}, {"chat", 0, 0.5}};
      evening.bands.push_back(b); }
    { MenuBand b; b.hourLo = 21.0; b.hourHi = 23.5;
      b.pick = {{"drinks", 0, 3.0}, {"clubbing", 0, 1.5}, {"dinner", 0, 0.8}, {"walk_round_block", 0, 0.5}};
      evening.bands.push_back(b); }
    { MenuBand b; b.hourLo = 23.5; b.hourHi = 16.0;
      b.pick = {{"clubbing", 0, 3.0}, {"drinks", 0, 2.0}}; evening.bands.push_back(b); }
    c.menus.push_back(evening);
    // A STUDENT'S EVENING: a college club's meeting early, then out like anyone
    Menu studentEvening;
    studentEvening.name = "student_evening";
    { MenuBand b; b.hourLo = 16.0; b.hourHi = 22.0; b.first = {{"side_job", 1.0, 0}, {"college_club", 0.45, 0}};
      b.pick = {{"dinner", 0, 2.0}, {"drinks", 0, 2.0}, {"chat", 0, 0.8}, {"quad_time", 0, 0.5}};
      studentEvening.bands.push_back(b); }
    { MenuBand b; b.hourLo = 22.0; b.hourHi = 16.0;
      b.pick = {{"clubbing", 0, 3.0}, {"drinks", 0, 2.5}}; studentEvening.bands.push_back(b); }
    c.menus.push_back(studentEvening);
    // A CHILD'S DAY OUT: the playground and a ride round the block first, else the park, a game, the beach's games
    Menu kids;
    kids.name = "kid_outing";
    { MenuBand b; b.hourLo = 7.0; b.hourHi = 20.0; b.first = {{"play", 0.30, 0}, {"skate", 0.15, 0}, {"scoot", 0.10, 0}};
      b.pick = {{"park_visit", 0, 3.0}, {"tag", 0, 2.0}, {"catch", 0, 1.5}, {"skate", 0, 1.0}, {"scoot", 0, 0.7},
                {"walk_round_block", 0, 1.0}, {"chat", 0, 0.5}, {"picnic", 0, 0.5}};
      kids.bands.push_back(b); }
    { MenuBand b; b.hourLo = 20.0; b.hourHi = 7.0; b.pick = {{"walk_round_block", 0, 1.0}}; kids.bands.push_back(b); }
    c.menus.push_back(kids);
    return c;
}

}  // namespace citysim
