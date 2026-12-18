#include "needs.h"

#include "../../hash.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace citysim {

namespace {

std::string num(double v) {
    char b[32];
    std::snprintf(b, sizeof(b), "%.3g", v);
    return b;
}

constexpr uint32_t kNeedsSalt = 0x4E454544u;   // "NEED": the draws' own key, apart from any other of the person's

}  // namespace

const char* activityKey(Activity a) {
    switch (a) {
        case Activity::AtHome: return "at_home";
        case Activity::Commuting: return "commuting";
        case Activity::AtWork: return "at_work";
        case Activity::Returning: return "returning";
        case Activity::Shopping: return "shopping";
        case Activity::Outing: return "outing";
        case Activity::Lunch: return "lunch";
    }
    return "at_home";
}

int NeedsCatalog::need(const std::string& name) const {
    for (std::size_t i = 0; i < needs.size(); ++i)
        if (needs[i].name == name) return static_cast<int>(i);
    return -1;
}

int NeedsCatalog::trait(const std::string& name) const {
    for (std::size_t i = 0; i < traits.size(); ++i)
        if (traits[i].name == name) return static_cast<int>(i);
    return -1;
}

std::string NeedsCatalog::describe() const {
    std::string s;
    for (const NeedDef& n : needs) {
        s += "need " + n.name + " low " + num(n.low) + " start " + num(n.startLo) + ".." + num(n.startHi) + " per_hour";
        for (int k = 0; k < kActivityKinds; ++k) s += std::string(" ") + activityKey(static_cast<Activity>(k)) + "=" + num(n.perHour[k]);
        s += "\n";
    }
    for (const TraitDef& t : traits) s += "trait " + t.name + " " + num(t.lo) + ".." + num(t.hi) + " mostly " + num(t.mostly) + "\n";
    return s;
}

void Needs::resize(std::size_t people) {
    values_.assign(people * needCount(), 0.0f);
    stamp_.assign(people, 0.0);
    activity_.assign(people, 0);
    feels_.assign(people, 15.0f);
    traits_.assign(people * traitCount(), 0.0f);
}

void Needs::begin(std::size_t who, uint32_t seed, double nowHours, Activity a) {
    // (a roll keyed on who they are and which draw it is: src/hash.h, #195)
    uint32_t draw = 0;
    const auto roll = [&]() { return engine::unit24(engine::hashPair(seed ^ kNeedsSalt, draw++)); };
    for (std::size_t n = 0; n < needCount(); ++n) {
        const NeedDef& d = catalog_.needs[n];
        const double u = roll();
        values_[who * needCount() + n] = static_cast<float>(d.startLo + (d.startHi - d.startLo) * u);
    }
    for (std::size_t t = 0; t < traitCount(); ++t) {
        // a triangular spread over lo..hi peaking at `mostly`
        const TraitDef& d = catalog_.traits[t];
        const double u = roll();
        const double lo = d.lo, hi = d.hi, m = std::clamp(static_cast<double>(d.mostly), lo, hi);
        const double f = hi > lo ? (m - lo) / (hi - lo) : 0.5;
        const double x = u < f ? lo + std::sqrt(u * (hi - lo) * (m - lo)) : hi - std::sqrt((1.0 - u) * (hi - lo) * (hi - m));
        traits_[who * traitCount() + t] = static_cast<float>(x);
    }
    stamp_[who] = nowHours;
    activity_[who] = static_cast<uint8_t>(a);
}

void Needs::settle(std::size_t who, double nowHours) {
    const double dt = nowHours - stamp_[who];
    if (dt <= 0) return;
    const int k = activity_[who];
    for (std::size_t n = 0; n < needCount(); ++n) {
        float& v = values_[who * needCount() + n];
        v = static_cast<float>(std::clamp(v + catalog_.needs[n].rate(k, feels_[who]) * dt, 0.0, 1.0));
    }
    stamp_[who] = nowHours;
}

void Needs::setActivity(std::size_t who, Activity a, double nowHours, float feelsLikeC) {
    if (who >= activity_.size()) return;
    settle(who, nowHours);
    activity_[who] = static_cast<uint8_t>(a);
    feels_[who] = feelsLikeC;
}

void Needs::set(std::size_t who, int need, float value, double nowHours) {
    settle(who, nowHours);
    values_[who * needCount() + static_cast<std::size_t>(need)] = std::clamp(value, 0.0f, 1.0f);
}

float Needs::value(std::size_t who, int need, double nowHours) const {
    const std::size_t n = static_cast<std::size_t>(need);
    const double dt = std::max(0.0, nowHours - stamp_[who]);
    const double v = values_[who * needCount() + n] + catalog_.needs[n].rate(activity_[who], feels_[who]) * dt;
    return static_cast<float>(std::clamp(v, 0.0, 1.0));
}

double Needs::lowAt(std::size_t who, int need, double nowHours) const {
    const NeedDef& d = catalog_.needs[static_cast<std::size_t>(need)];
    const float v = value(who, need, nowHours);
    if (v < d.low) return nowHours;
    const double rate = d.rate(activity_[who], feels_[who]);
    if (rate >= 0) return std::numeric_limits<double>::max();
    return nowHours + (v - d.low) / -rate;
}

std::string Needs::line(std::size_t who, double nowHours) const {
    if (who >= activity_.size()) return "no needs";
    std::string s;
    for (std::size_t n = 0; n < needCount(); ++n) {
        if (n) s += ", ";
        const float v = value(who, static_cast<int>(n), nowHours);
        char b[64];
        std::snprintf(b, sizeof(b), "%s %.2f%s", catalog_.needs[n].name.c_str(), v, v < catalog_.needs[n].low ? " (low)" : "");
        s += b;
    }
    for (std::size_t t = 0; t < traitCount(); ++t) {
        char b[64];
        std::snprintf(b, sizeof(b), "%s%s %.2f", t ? ", " : " | ", catalog_.traits[t].name.c_str(), trait(who, static_cast<int>(t)));
        s += b;
    }
    return s;
}

std::string Needs::census(double nowHours) const {
    const std::size_t p = people();
    std::string s = std::to_string(p) + " people";
    if (p == 0) return s;
    for (std::size_t n = 0; n < needCount(); ++n) {
        double sum = 0;
        std::size_t low = 0;
        for (std::size_t who = 0; who < p; ++who) {
            const float v = value(who, static_cast<int>(n), nowHours);
            sum += v;
            low += v < catalog_.needs[n].low ? 1 : 0;
        }
        char b[96];
        std::snprintf(b, sizeof(b), "; %s mean %.2f, %zu low", catalog_.needs[n].name.c_str(), sum / static_cast<double>(p), low);
        s += b;
    }
    for (std::size_t t = 0; t < traitCount(); ++t) {
        double sum = 0, lo = 1e9, hi = -1e9;
        for (std::size_t who = 0; who < p; ++who) {
            const double v = trait(who, static_cast<int>(t));
            sum += v;
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
        char b[96];
        std::snprintf(b, sizeof(b), "; %s mean %.2f (%.2f..%.2f)", catalog_.traits[t].name.c_str(), sum / static_cast<double>(p), lo, hi);
        s += b;
    }
    return s;
}

}  // namespace citysim
