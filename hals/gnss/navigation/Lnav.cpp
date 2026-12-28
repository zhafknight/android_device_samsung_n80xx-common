// SPDX-License-Identifier: Apache-2.0
#include "Lnav.h"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>

namespace bcm47511::navigation {
namespace {

constexpr double kWeek = 604800.0;
constexpr double kPi = 3.14159265358979323846;

uint32_t bits(const LnavSubframe& frame, unsigned offset, unsigned width) {
    uint32_t value = 0;
    for (unsigned i = offset; i < offset + width; ++i)
        value = (value << 1) | ((frame[i / 8] >> (7 - i % 8)) & 1);
    return value;
}

double scaled(const LnavSubframe& frame, unsigned offset, unsigned width, int exponent,
              bool signedValue = true) {
    const auto raw = bits(frame, offset, width);
    const int64_t value = signedValue && (raw & (uint32_t{1} << (width - 1)))
                              ? int64_t(raw) - (int64_t{1} << width)
                              : raw;
    return std::ldexp(static_cast<double>(value), exponent);
}

double nearestWeekTime(double seconds, double reference) {
    return seconds + kWeek * std::round((reference - seconds) / kWeek);
}

std::optional<Ephemeris> decode(int prn, const LnavSubframe& clock, const LnavSubframe& orbit,
                                const LnavSubframe& orientation, double reference) {
    const unsigned issue = bits(clock, 168, 8);
    if (issue != bits(orbit, 48, 8) || issue != bits(orientation, 216, 8)) return {};
    const double week = bits(clock, 48, 10);
    const double fullWeek = week + 1024 * std::round((reference / kWeek - week) / 1024);
    const double how = nearestWeekTime(bits(clock, 24, 17) * 6.0, reference);
    if (std::abs(how - reference) > 120 || std::abs(fullWeek * kWeek - how) > kWeek) return {};
    for (const auto* frame : {&orbit, &orientation}) {
        if (std::abs(nearestWeekTime(bits(*frame, 24, 17) * 6.0, how) - how) > 60) return {};
    }

    Ephemeris e{};
    e.prn = prn;
    e.health = bits(clock, 64, 6);
    e.toc = nearestWeekTime(bits(clock, 176, 16) * 16.0, how);
    e.toe = nearestWeekTime(bits(orbit, 216, 16) * 16.0, how);
    e.fitHours = 4;
    e.af2 = scaled(clock, 192, 8, -55);
    e.af1 = scaled(clock, 200, 16, -43);
    e.af0 = scaled(clock, 216, 22, -31);
    e.tgd = scaled(clock, 160, 8, -31);
    if (bits(clock, 160, 8) == 0x80 || bits(clock, 60, 4) == 15) return {};
    e.crs = scaled(orbit, 56, 16, -5);
    e.deltaN = scaled(orbit, 72, 16, -43) * kPi;
    e.m0 = scaled(orbit, 88, 32, -31) * kPi;
    e.cuc = scaled(orbit, 120, 16, -29);
    e.eccentricity = scaled(orbit, 136, 32, -33, false);
    e.cus = scaled(orbit, 168, 16, -29);
    e.sqrtA = scaled(orbit, 184, 32, -19, false);
    e.cic = scaled(orientation, 48, 16, -29);
    e.omega0 = scaled(orientation, 64, 32, -31) * kPi;
    e.cis = scaled(orientation, 96, 16, -29);
    e.i0 = scaled(orientation, 112, 32, -31) * kPi;
    e.crc = scaled(orientation, 144, 16, -5);
    e.omega = scaled(orientation, 160, 32, -31) * kPi;
    e.omegaDot = scaled(orientation, 192, 24, -43) * kPi;
    e.iDot = scaled(orientation, 224, 14, -43) * kPi;
    if (e.health || e.sqrtA < 5000 || e.sqrtA > 5500 || e.eccentricity >= 0.1 ||
        std::abs(e.toe - how) > 7200 || std::abs(e.toc - how) > 7200)
        return {};
    return e;
}

}  // namespace

bool GpsNavigation::ingestSubframe(int prn, const LnavSubframe& data, double reference) {
    if (prn < 1 || prn > 32 || !std::isfinite(reference) || reference < 0 || data[0] != 0x8b ||
        bits(data, 41, 1) || bits(data, 24, 17) >= 100800)
        return false;
    const int id = bits(data, 43, 3);
    if (id == 4 && bits(data, 48, 2) == 1 && bits(data, 50, 6) == 56) {
        if (std::abs(nearestWeekTime(bits(data, 24, 17) * 6.0, reference) - reference) > 120)
            return false;
        Ionosphere ion{};
        constexpr int alphaExp[] = {-30, -27, -24, -24}, betaExp[] = {11, 14, 16, 16};
        for (unsigned i = 0; i < 4; ++i) {
            ion.alpha[i] = scaled(data, 56 + i * 8, 8, alphaExp[i]);
            ion.beta[i] = scaled(data, 88 + i * 8, 8, betaExp[i]);
        }
        ionosphere_ = ion;
        ionosphereTime_ = reference;
        return true;
    }
    if (id < 1 || id > 3) return false;
    if (std::abs(nearestWeekTime(bits(data, 24, 17) * 6.0, reference) - reference) > 120)
        return false;
    auto& sat = satellites_[prn - 1];
    if (id == 1 && bits(data, 64, 6) != 0) sat.ephemeris.reset();
    sat.frames[id - 1] = data;
    if (!sat.frames[0] || !sat.frames[1] || !sat.frames[2]) return false;
    auto e = decode(prn, *sat.frames[0], *sat.frames[1], *sat.frames[2], reference);
    if (!e) return false;
    sat.ephemeris = e;
    return true;
}

std::vector<Ephemeris> GpsNavigation::ephemerides() const {
    std::vector<Ephemeris> out;
    for (const auto& sat : satellites_)
        if (sat.ephemeris) out.push_back(*sat.ephemeris);
    return out;
}

const Ephemeris* GpsNavigation::ephemeris(int prn) const {
    if (prn < 1 || prn > 32 || !satellites_[prn - 1].ephemeris) return nullptr;
    return &*satellites_[prn - 1].ephemeris;
}

void GpsNavigation::restore(const std::vector<Ephemeris>& records,
                            const std::optional<Ionosphere>& ion, double ionTime) {
    for (const auto& e : records) {
        if (e.prn < 1 || e.prn > 32 || e.fitHours <= 0) continue;
        auto& sat = satellites_[e.prn - 1];
        if (!sat.ephemeris || sat.ephemeris->toe < e.toe) sat.ephemeris = e;
    }
    if (ion && (!ionosphere_ || ionTime > ionosphereTime_)) {
        ionosphere_ = ion;
        ionosphereTime_ = ionTime;
    }
}

std::optional<Ionosphere> GpsNavigation::ionosphere(double time) const {
    // Broadcast only every 12.5 minutes; start from a recent quiet-sun set.
    static constexpr Ionosphere kDefault{{8.3819e-9, -1.4901e-8, -5.9605e-8, 1.1921e-7},
                                         {94208, -131072, -131072, 851968}};
    return std::abs(time - ionosphereTime_) < 86400 ? ionosphere_ : kDefault;
}

std::optional<Position> GpsNavigation::solve(double time,
                                             const std::vector<Observation>& observations) const {
    return solveGpsL1(time, observations, ephemerides(), ionosphere(time));
}

std::optional<Position> GpsNavigation::track(PositionFilter& filter, double monotonicSeconds,
                                             double time,
                                             const std::vector<Observation>& observations) const {
    return filter.update(monotonicSeconds, time, observations, ephemerides(), ionosphere(time));
}

std::vector<Ephemeris> parseSemAlmanac(std::string_view text, double reference) {
    std::vector<double> v;
    std::string token;
    size_t line = 0;
    for (size_t i = 0; i <= text.size(); ++i) {
        const char ch = i < text.size() ? text[i] : '\n';
        if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') {
            // The first line holds the record count and a free-form title.
            if (!token.empty() && (line > 0 || v.empty())) {
                char* end = nullptr;
                const double x = std::strtod(token.c_str(), &end);
                if (end == token.c_str() || *end) return {};
                v.push_back(x);
            }
            token.clear();
            if (ch == '\n') ++line;
        } else {
            token.push_back(ch);
        }
    }
    constexpr size_t kFields = 14;
    if (v.size() < 3) return {};
    const size_t count = static_cast<size_t>(v[0]);
    if (count < 1 || count > 32 || v.size() < 3 + count * kFields) return {};
    const double week = v[1] + 1024 * std::round((reference / kWeek - v[1]) / 1024);
    const double toa = week * kWeek + v[2];
    if (v[2] < 0 || v[2] >= kWeek || std::abs(toa - reference) > 30 * 86400.0) return {};

    std::vector<Ephemeris> out;
    for (size_t r = 0; r < count; ++r) {
        const double* f = &v[3 + r * kFields];
        Ephemeris e{};
        e.prn = static_cast<int>(f[0]);
        e.health = static_cast<int>(f[12]);
        e.toe = e.toc = toa;
        e.eccentricity = f[3];
        e.i0 = (0.3 + f[4]) * kPi;
        e.omegaDot = f[5] * kPi;
        e.sqrtA = f[6];
        e.omega0 = f[7] * kPi;
        e.omega = f[8] * kPi;
        e.m0 = f[9] * kPi;
        e.af0 = f[10];
        e.af1 = f[11];
        if (e.prn < 1 || e.prn > 32 || e.sqrtA < 5000 || e.sqrtA > 5500 || e.eccentricity < 0 ||
            e.eccentricity >= 0.1)
            continue;
        out.push_back(e);
    }
    return out;
}

}  // namespace bcm47511::navigation
