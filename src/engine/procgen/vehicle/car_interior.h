#ifndef RAYTRACER_ENGINE_PROCGEN_VEHICLE_CAR_INTERIOR_H
#define RAYTRACER_ENGINE_PROCGEN_VEHICLE_CAR_INTERIOR_H

#include "../../../renderer/renderer.h"
#include "../../../rt_math.h"

#include <array>
#include <vector>

namespace engine {

// The cabin interior, built with the BUILDING GRAMMAR's Scope ops.
//
// This is the half of the vehicle the shape grammar is genuinely right for. A
// Scope is an oriented box you split/inset/emit (shape_grammar.h): exactly the
// tool for "divide a cabin into rows, a row into seats, a seat into cushion and
// backrest". It is the wrong tool for the car's SHELL — no loft, no sweep — and
// box-splitting a body is precisely how the old cars came out as cybertrucks.
// So the sweep makes the skin, the grammar fills the cavity, and they meet at
// one seam: the CabinSpace below, which is the hollow the sweep closed.
//
// Scope carries an arbitrary orthonormal frame rather than an AABB, and that is
// what makes a RAKED seatback expressible: the backrest is the cushion's scope
// with its up/forward axes rotated about X and re-anchored.
//
// Dimensions come from SAE J1100/J826 (see vehicle_classes.lua), so a driver
// built from the standard's 50th-percentile manikin actually fits.

struct CabinSpace {
    Real frontZ = 0;      // firewall, world z (greater than rearZ; car faces +Z)
    Real rearZ = 0;       // rear bulkhead
    Real halfWidth = 0;   // inner half-width at the belt
    Real floorY = 0;      // cabin floor, world y
    Real roofY = 0;       // headliner, world y
};

struct InteriorParams {
    int rows = 2;               // seat rows; 0 = fill by repeat (a bus)
    Real seatPitch = 0.86;      // SAE L50 couple distance, or bus seat pitch
    Real seatWidth = 0.50;
    Real consoleWidth = 0.24;
    Real backAngle = 25.0;      // SAE A40, degrees from vertical
    Real steerDiameter = 0.37;  // SAE W9
    Real columnRake = 24.0;     // degrees from vertical
    // This IS SAE H30 — the hip point's height above the heel — because the
    // occupant's hip lands on the cushion top. Authoring it as a "cushion
    // thickness" of 0.14 silently halved the driver's seat height and dropped
    // the feet through the floor pan.
    Real cushionHeight = 0.28;
    Real backHeight = 0.58;
    Real headrestHeight = 0.20;
    Real dashDepth = 0.34;
    Real dashHeight = 0.24;
    bool driverOnLeft = true;
    // A BUS's STANDING-ROOM layout (Glenn, 2026-11-06: "one where it's all seats and one where they're standing room
    // similar to what you have done for the local train"): benches along both walls facing the aisle, a wide aisle
    // to stand in with a pole every metre; false: the seat pairs either side of a centre aisle.
    bool busStanding = false;
    Vec3 trimColor{0.17, 0.17, 0.19};
    Vec3 seatColor{0.23, 0.21, 0.20};
};

// Build the cabin's furniture. `sgrpOut`, when set, receives the driver's seating
// reference point (SAE SgRP) — the anchor a seated occupant is posed from and
// the position published as the "driver_seat" attach.
//
// `seatsOut`, when set, receives every PASSENGER seat's hip point (SgRP), in
// the same body-local space -- where a seated rider is posed. rows <= 0 builds
// a CITY BUS (buildBusInterior below): driver's cab, aisle, doors, poles.
// `rearHipOut`, when set, receives a car's back bench hip point (its middle), left empty when the cabin has no
// room for one -- where a back-seat rider sits.
// `seatFacingOut`, when set, receives beside each of `seatsOut` the way a rider on it faces (unit, body space): +Z
// for a forward seat, across toward the aisle for a bus's wall bench (ADR-0485: riders drawn on their seats).
// `seatRowsOut`, when set, receives beside each its row and place along the row (ADR-0577: a pair of seats is a row
// of two, a wall bench a row broken where the door is, the back bench a row of five), for a party sitting together.
RenderMesh buildCarInterior(const CabinSpace& cabin, const InteriorParams& p,
                            Vec3* sgrpOut = nullptr,
                            std::vector<Vec3>* seatsOut = nullptr,
                            std::vector<Vec3>* doorsOut = nullptr,
                            std::vector<Vec3>* rearHipOut = nullptr,
                            std::vector<Vec3>* seatFacingOut = nullptr,
                            std::vector<std::array<int, 2>>* seatRowsOut = nullptr);

// A CITY BUS saloon (Glenn, 2026-09-18: "build an actual bus model with an
// interior and exterior and have it look like a city bus"). Not a car cabin
// repeated: a driver's cab front-left behind a dash, the front door opposite
// it, pairs of seats either side of a centre aisle, a middle door on the kerb
// side with no seats in front of it, a full-width bench across the back, and
// the yellow stanchions and ceiling rails that make a bus read as a bus from
// the pavement. Everything faces forward (+Z).
//
// `doorsOut` receives each DOOR's floor point on the kerb (right) side, just
// inside the body: where a passenger stands to step off.
RenderMesh buildBusInterior(const CabinSpace& cabin, const InteriorParams& p,
                            Vec3* driverSgrpOut, std::vector<Vec3>* seatsOut,
                            std::vector<Vec3>* doorsOut = nullptr, std::vector<Vec3>* facingOut = nullptr,
                            std::vector<std::array<int, 2>>* rowsOut = nullptr);

}  // namespace engine

#endif
