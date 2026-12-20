// THE DRIVING'S QUESTIONS on the control channel: `driving?`, `driver?`, `waiting?`, `signals?` and `lanegraph?`.
// Answered by CityRenderSystem, which owns the sim and so the driving it steps (ADR-0758; they were the walkers'
// system's, which never touched the driving). Names and answers as they were.
#include "city_render.h"
#include "city_driving.h"

#include <cstdio>
#include <cstdlib>

namespace citysim {

namespace {
// The answer when the level has no driving.
constexpr const char* kDrivingOff = "the driving is off on this level (it runs where the level names citysim.drivingRules)";
// A control reply is one line: the driving library's text, its lines joined by " | ".
std::string oneLine(std::string text) {
    while (!text.empty() && text.back() == '\n') text.pop_back();
    for (std::size_t at = text.find('\n'); at != std::string::npos; at = text.find('\n', at)) text.replace(at, 1, " | ");
    return text;
}
}  // namespace

// `driver? <car>`: the car's driver card, and where its front is on the map (to look at it: `camera` there)
std::string CityRenderSystem::driverCard() const {
    const driving::Driving* d = sim_.driving();
    const driving::CarId id(static_cast<uint32_t>(std::atoi(driverQuery_.c_str())));
    std::string out = driverQuery_ + ": " + (d ? oneLine(d->describeCar(id)) : std::string(kDrivingOff));
    if (const driving::Car* car = d && d->roads() ? d->car(id) : nullptr; car && car->path.valid()) {
        const driving::CarPose pose = driving::carPose(*d->roads(), d->vehicleClasses(), d->ruleSet(), *car);
        char b[96];
        std::snprintf(b, sizeof b, " | front at %.1f %.1f %.1f", pose.front.x, pose.front.y, pose.front.z);
        out += b;
    }
    return out;
}

void CityRenderSystem::bindDrivingVerbs(engine::FrameContext& ctx) {
    if (ctx.commands == nullptr) return;
    // `driver? <car>` stages a car; `driver?` alone reads its card as it is now
    answerDriver_ = ctx.commands->bind("driver?", "CityRenderSystem", [this](const engine::ControlCommand& cmd) -> std::string {
        if (!cmd.args.empty()) {
            driverQuery_ = cmd.args[0];
            return "ok staged (poll `driver?`)";
        }
        return "ok " + (driverQuery_.empty() ? std::string("none") : driverCard());
    });
    answerWaiting_ = ctx.commands->bind("waiting?", "CityRenderSystem", [this](const engine::ControlCommand&) -> std::string {
        const driving::Driving* d = sim_.driving();
        return "ok " + (d ? oneLine(d->describeWaiting(d->waitReport())) : std::string(kDrivingOff));
    });
    // `signals? [junction]`: the traffic lights (ADR-0729) -- how many junctions have lights, fixed and actuated; with a
    // junction id, its controller (or its fixed programme) in one line; alone, every lit junction's line
    answerSignals_ = ctx.commands->bind("signals?", "CityRenderSystem", [this](const engine::ControlCommand& cmd) -> std::string {
        const driving::Driving* d = sim_.driving();
        if (!d) return std::string("ok ") + kDrivingOff;
        if (!cmd.args.empty()) return "ok " + d->signalLine(static_cast<uint32_t>(std::strtoul(cmd.args[0].c_str(), nullptr, 10)));
        const driving::RightOfWay& row = d->rightOfWay();
        int lit = 0, actuated = 0;
        std::string lines;
        for (uint32_t j = 0; j < row.junctions.size(); ++j) {
            if (!row.junctions[j].running()) continue;
            ++lit;
            actuated += row.junctions[j].actuated ? 1 : 0;
            lines += " | " + d->signalLine(j);
        }
        return "ok " + std::to_string(lit) + " junctions with lights, " + std::to_string(actuated) + " actuated" + lines;
    });
    // `lanegraph?`: the level's road model the sim holds (its people walk and its cars drive on its lane level) -- the
    // load's own line: what it holds, and whether it came from the cache or was built (and how long that took). Every
    // lanes level has one, whether or not it drives (ADR-0480).
    answerLaneGraph_ = ctx.commands->bind("lanegraph?", "CityRenderSystem", [this](const engine::ControlCommand&) -> std::string {
        return "ok " + sim_.roadsReport();
    });
    // `driving?`: the cars at a glance -- placed, moving, standing, trips, cars put down again, routes not found, mean
    // speed, tick cost (city_driving.h)
    answerDriving_ = ctx.commands->bind("driving?", "CityRenderSystem", [this](const engine::ControlCommand&) -> std::string {
        const driving::Driving* d = sim_.driving();
        return "ok " + (d ? sim_.drivingHost().describe(*d) : std::string(kDrivingOff));
    });
}

}  // namespace citysim
