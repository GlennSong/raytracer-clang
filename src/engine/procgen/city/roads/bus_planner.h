#ifndef RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_BUS_PLANNER_H
#define RAYTRACER_ENGINE_PROCGEN_CITY_ROADS_BUS_PLANNER_H

// LAYING A TOWN'S BUS LINES (the buses plan, step 2; ~/.claude/plans/buses-on-road-model.md; ADR-0482). The lines it lays
// are written into the road file (lanes_tool buslines --write) as the stated "bus_lines" of ADR-0481, and read from
// there by everything else: nothing lays them at load.
//
// What it does, in plain words:
//   1. HUBS: far-apart junctions a bus can reach, on streets with a sidewalk -- one for about every `hubEvery` metres of
//      such street, between `fewestHubs` and `mostHubs`; the first the junction nearest the middle of the town, each
//      next the one farthest from those already picked (the old network's farthest-point hubs).
//   2. LINES: each a loop through every hub but one, in their order round the town's middle (line k leaves out hub k).
//      Each leg from one hub to the next is the route the bus would drive (the one router, for the bus's class); a
//      street already on a line is made to look slower to the router (each use adds `reusePrice` times its time), so the
//      lines spread over the town instead of all taking the one fast road.
//   3. STOPS: along each loop, one every `spacing` metres or so, never within `junctionClear` of a junction's mouth and
//      only beside a sidewalk; each stated as the street the bus is on there, the station along it and the kerb of the
//      way it is going (the lane it is on runs along the spine: +1; against it: -1).
//   4. CHECKED: every leg between two stops routes for the bus (as Driving::busLineProblems will check it at load);
//      a stop that breaks its line is left out.
// What it reports (the old network's two numbers that mattered): the share of the town's sidewalk streets' length within
// `reach` metres of a stop in a straight line (coverage), and the share a bus drives (street share).

#include "engine/procgen/city/roads/route.h"   // RouteClass, the one router
#include "engine/procgen/city/roads/road_model.h"

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace engine::roads {

struct BusPlanParams {
    Real hubEvery = 2500;       // metres of sidewalk street for each hub
    int fewestHubs = 3, mostHubs = 6;
    int lines = 0;              // 0: one fewer than the hubs, at most 3 [~]
    Real spacing = 250;         // metres between stops along a line (the old network: 180-300 m)
    Real junctionClear = 25;    // a stop this far, at least, from either end of the lane it stands beside
    Real reusePrice = 4;        // each line on a street adds this many times its time for the next line's router
    Real reach = 220;           // coverage: a street point this near a stop is served
    std::string idPrefix = "B"; // lines "B1", "B2"...; stops "B1-01"...
    std::string namePrefix;     // lines "<namePrefix>Line 1"... (a town's name and a space: "Saltwood Line 1")
    std::string kind;           // the lines' kind (ModelBusLine::kind: "local", "regional"; empty: local)
    std::string labelPrefix;    // each line's board label: this and its number in the plan ("1", "2"...; "X1"...)
    // A TOWN'S OWN LINES (ADR-0574): the town's limits (the level's districts hub `limits`, as the lots read them); empty:
    // the whole model. Its hubs and stops are on its own streets, coverage and street share count only them, and a
    // section outside drives `outsidePrice` times slower to the router, so a loop keeps to the town where it can.
    std::vector<Poly2> area;
    Real outsidePrice = 20;
    // LINES BETWEEN TOWNS (ADR-0574): the hubs given -- each a town's centre and name -- instead of picked. Each is the
    // kerb-lane point nearest its centre in the part of the roads a bus can drive round (none within `hubReach`: that
    // town is left out, and the note says which way a bus cannot go between it and the rest); every line runs through
    // all of them in their order round the middle, the second (`bothWays`) the other way round; a stop stands only
    // within `stopsWithin` of a hub's centre, named for the town, at most `stopsPerHub` there.
    struct Hub {
        Vec2 at;
        std::string name;
    };
    std::vector<Hub> givenHubs;
    Real hubReach = 800;
    bool bothWays = false;
    Real stopsWithin = 0;       // 0: stops all along the line (a town's own lines)
    int stopsPerHub = 2;
    // THE STOPS ALREADY LAID (ADR-0735): another plan's (a town's own lines, before the lines between towns). A line
    // driving past one on its own kerb calls at it, and lays no stop of its own within `shareReach` before it.
    std::vector<ModelBusStop> stops;
    Real shareReach = 0;        // metres along the kerb (0: half the spacing)
};

struct BusPlan {
    std::vector<ModelBusStop> stops;   // every stop the lines call at: the given ones first (ids kept), then the new
    std::vector<ModelBusLine> lines;   // ...their `calls` index `stops`
    int hubs = 0;
    Real coverage = 0;          // share of the sidewalk streets' length within `reach` of a stop
    Real streetShare = 0;       // share of the sidewalk streets' length a bus drives
    std::vector<std::string> notes;   // what was left out, and why
};

// Lays the lines over a built road model for a bus of class `bus` (its tags, turning circle and top speed as the road
// model's lane level knows them, and whether it may change lanes: the city sim's cars may not yet, so a stop stands only
// where the bus's route is already in the kerb lane, and the hubs are in the part of the roads it can go round in its
// lanes).
BusPlan planBusLines(const RoadModel& model, const RouteClass& bus, const BusPlanParams& params = {});

// THE STOPS NO LINE CALLS AT LEFT OUT, and the rest numbered in order ("S01", ...), the lines' calls following them.
void keepCalledStops(std::vector<ModelBusStop>& stops, std::vector<ModelBusLine>& lines);
// The stops and the lines as the road file states them (ADR-0481, ADR-0735): "bus_stops": [{"id", "name", "street",
// "station", "kerb"}] and "bus_lines": [{"id", "name", "kind", "label", "stops": ["<stop id>", ...]}].
nlohmann::json busStopsJson(const std::vector<ModelBusStop>& stops);
nlohmann::json busLinesJson(const std::vector<ModelBusLine>& lines, const std::vector<ModelBusStop>& stops);

}  // namespace engine::roads

#endif
