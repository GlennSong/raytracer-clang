#ifndef RAYTRACER_TESTS_STOP_LINE_MEASURE_H
#define RAYTRACER_TESTS_STOP_LINE_MEASURE_H

// WHERE A CAR STANDS AGAINST ITS STOP LINE: shared by the brain lab's one resident (test_brain_lab.cpp) and the 300-car
// traffic lab (test_traffic_lab_v2.cpp), so both measure a line one way.

#include "../src/apps/driving/driving.h"
#include "../src/apps/driving/traffic_state.h"
#include "../src/engine/procgen/city/roads/road_model.h"

namespace stop_line {

using engine::Real;
using engine::Vec2;

// A car has stopped at a stop line when, within this far of the end of the lane it arrived by, it was slower than the
// driving's own "standing" speed (traffic_state.h kStandingBelow).
constexpr Real kStopLineWithin = 15.0;

// ONE TIME THE CAR STOOD AT THE END OF A LANE THAT ARRIVES AT A JUNCTION: where three things say its stop line is and
// where the car was. Every distance is metres ALONG THE LANE, measured from the model's stop line (the paint's bar):
// below zero is before the line (the side the car arrives from), above zero is past it, into the junction.
struct LineStop {
    double at = 0;                  // the driving's clock when it first stood
    uint32_t path = engine::kNoIndex;
    driving::Lamp lamp = driving::Lamp::Dark;   // of the connector its route takes next, when it first stood
    Real modelLine = 0;             // the model's stop line (ModelArm::stopLine), as a station of its road's spine
    Real laneEndStation = 0;        // the station the lane path ends at (Path::stationTo): the driving's line
    Real drivingLine = 0;           // the driving's line: the lane path's end (the junction plan's startOdometer)
    Real front = 0, rear = 0;       // the driving's car: its front bumper (Car::along) and its rear (a class length back)
    Real drawnFront = 0, drawnRear = 0;   // the body as drawn: the sim vehicle's middle, half its drawn length each way
    Real classLength = 0, drawnLength = 0;
};
// A car at a red light stands with its front AT OR BEFORE its stop line and no more than this far behind it, both as
// the driving has it and as it is drawn. (The driving brings a front to rest within its rule set's at_line_within of
// the line; 1.5 m is a third of a car, near enough that nobody would say it stopped short.)
constexpr Real kStandsBehindLineWithin = 1.5;
// "At" the line allows this much past it: a drawn body is laid on a chord of the lane, a few millimetres off its curve.
constexpr Real kAtTheLine = 0.02;

// Is `c` standing at the end of a lane that arrives at a junction? Then `s` is where the three say the line is and where
// the car is (its `at`, `path` and `lamp` are the caller's: they belong to the moment the stand began).
// (`drawnAt` and `drawnLength`: the middle of the body as drawn, and its drawn length: a sim vehicle row's for the lab's
// cars, a household car entity's for the brain's)
inline bool measureAtLine(const driving::Driving& d, const engine::RoadModel& model, const driving::Car& c, Vec2 drawnAt,
                   Real drawnLength, LineStop& s) {
    const engine::LaneGraph& roads = model.laneLevel;
    const engine::Path& path = roads.paths[c.path.index];
    const engine::ModelJunction* junction = model.arrivesAt(c.path);
    if (!c.driven || !(c.speed < driving::kStandingBelow) || path.kind != engine::PathKind::Lane || !junction ||
        path.arm >= junction->arms.size() || path.length - c.along > kStopLineWithin)
        return false;
    s.modelLine = junction->arms[path.arm].stopLine;
    s.laneEndStation = path.stationTo;
    // the model's line as metres along this path (RoadModel::alongPathAt: the one placing of a station on a path)
    const Real lineAlong = model.alongPathAt(c.path, s.modelLine);
    s.drivingLine = path.length - lineAlong;
    s.classLength = d.vehicleClasses().at(c.vehicleClass).length;
    s.drawnLength = drawnLength;
    s.front = c.along - lineAlong;
    s.rear = s.front - s.classLength;
    // the drawn body, laid along the lane's direction at the line
    const engine::Vec2 lineAt = roads.pointAt(c.path, lineAlong), way = roads.directionAt(c.path, lineAlong);
    const Real middle = engine::dot(drawnAt - lineAt, way);
    s.drawnFront = middle + drawnLength * Real(0.5);
    s.drawnRear = middle - drawnLength * Real(0.5);
    return true;
}
// The lamp of the connector `c`'s way takes next (dark: no trip, or no junction with lights ahead of it on its way).
inline driving::Lamp lampAhead(const driving::Driving& d, const driving::Car& c) {
    const engine::LaneGraph& roads = *d.roads();
    const driving::Trip* trip = d.trip(d.tripOf(c.id));
    if (!trip) return driving::Lamp::Dark;
    for (std::size_t k = trip->wayAt; k < trip->way.paths.size(); ++k) {
        const engine::PathId next = trip->way.paths[k];
        if (next.index < roads.paths.size() && roads.paths[next.index].kind == engine::PathKind::Connector)
            return driving::lampAt(roads, d.rightOfWay(), next, d.clockSeconds());
    }
    return driving::Lamp::Dark;
}

}  // namespace stop_line

#endif
