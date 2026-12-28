// SPDX-License-Identifier: Apache-2.0
#include "GpsPosition.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace bcm47511::navigation {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kC = 299792458.0;
constexpr double kMu = 3.986005e14;
constexpr double kEarthRate = 7.2921151467e-5;
constexpr double kWeek = 604800.0;
using Vector = std::array<double, 3>;
using Row = std::array<double, 4>;

struct Signal {
    Vector satellite;
    double correctedRange;
};

const Ephemeris* selectEphemeris(int prn, double time, const std::vector<Ephemeris>& records) {
    const Ephemeris* best = nullptr;
    double bestAge = std::numeric_limits<double>::infinity();
    for (const auto& e : records) {
        if (e.prn != prn || e.health != 0 || !(e.fitHours > 0 && e.fitHours <= 146)) continue;
        double age = std::abs(time - e.toe);
        if (age <= 1800 * e.fitHours && age < bestAge) {
            bestAge = age;
            best = &e;
        }
    }
    return best;
}

std::optional<Signal> satellite(const Ephemeris& e, double receiveTime, double pseudorange) {
    if (!(e.sqrtA > 5000 && e.sqrtA < 5500 && e.eccentricity >= 0 && e.eccentricity < 0.1))
        return {};
    const double a = e.sqrtA * e.sqrtA;
    const double meanMotion = std::sqrt(kMu / (a * a * a)) + e.deltaN;
    const double transmitTime = receiveTime - pseudorange / kC;
    double clock = 0, tk = 0, eccentric = 0;
    for (int pass = 0; pass < 3; ++pass) {
        tk = transmitTime - clock - e.toe;
        const double mean = e.m0 + meanMotion * tk;
        eccentric = mean;
        for (int i = 0; i < 12; ++i) {
            double step = (eccentric - e.eccentricity * std::sin(eccentric) - mean) /
                          (1 - e.eccentricity * std::cos(eccentric));
            eccentric -= step;
            if (std::abs(step) < 1e-13) break;
        }
        const double dt = transmitTime - clock - e.toc;
        clock = e.af0 + dt * (e.af1 + dt * e.af2) -
                4.442807633e-10 * e.eccentricity * e.sqrtA * std::sin(eccentric) - e.tgd;
    }
    const double phi =
        e.omega + std::atan2(std::sqrt(1 - e.eccentricity * e.eccentricity) * std::sin(eccentric),
                             std::cos(eccentric) - e.eccentricity);
    const double s = std::sin(2 * phi), c = std::cos(2 * phi);
    const double u = phi + e.cus * s + e.cuc * c;
    const double r = a * (1 - e.eccentricity * std::cos(eccentric)) + e.crs * s + e.crc * c;
    const double inc = e.i0 + e.iDot * tk + e.cis * s + e.cic * c;
    const double node =
        e.omega0 + (e.omegaDot - kEarthRate) * tk - kEarthRate * std::fmod(e.toe, kWeek);
    const double x = r * std::cos(u), y = r * std::sin(u);
    Signal signal{{x * std::cos(node) - y * std::cos(inc) * std::sin(node),
                   x * std::sin(node) + y * std::cos(inc) * std::cos(node), y * std::sin(inc)},
                  pseudorange + kC * clock};
    if (!std::isfinite(signal.correctedRange) ||
        !std::all_of(signal.satellite.begin(), signal.satellite.end(),
                     [](double v) { return std::isfinite(v); }))
        return {};
    return signal;
}

struct LocalFrame {
    double lat, lon, height;
};

LocalFrame localFrame(const Row& receiver) {
    const double horizontal = std::hypot(receiver[0], receiver[1]);
    const double lon = std::atan2(receiver[1], receiver[0]);
    constexpr double a = 6378137.0, e2 = 6.6943799901413165e-3;
    double lat = std::atan2(receiver[2], horizontal * (1 - e2));
    for (int i = 0; i < 5; ++i) {
        const double sinLat = std::sin(lat);
        const double n = a / std::sqrt(1 - e2 * sinLat * sinLat);
        lat = std::atan2(receiver[2] + n * e2 * sinLat, horizontal);
    }
    const double s = std::sin(lat);
    const double height =
        horizontal * std::cos(lat) + receiver[2] * s - a * std::sqrt(1 - e2 * s * s);
    return {lat, lon, height};
}

double ionoDelay(const Ionosphere& ion, const LocalFrame& f, double az, double el, double time) {
    const double psi = 0.0137 / (el / kPi + 0.11) - 0.022;
    const double lat = std::clamp(f.lat / kPi + psi * std::cos(az), -0.416, 0.416);
    const double lon = f.lon / kPi + psi * std::sin(az) / std::cos(lat * kPi);
    const double magnetic = lat + 0.064 * std::cos((lon - 1.617) * kPi);
    const auto poly = [magnetic](const auto& p) {
        return p[0] + magnetic * (p[1] + magnetic * (p[2] + magnetic * p[3]));
    };
    double local = std::fmod(time + 43200 * lon, 86400.0);
    if (local < 0) local += 86400;
    const double phase = 2 * kPi * (local - 50400) / std::max(72000.0, poly(ion.beta));
    double vertical = 5e-9;
    if (std::abs(phase) < 1.57) {
        double sq = phase * phase;
        vertical += std::max(0.0, poly(ion.alpha)) * (1 - sq / 2 + sq * sq / 24);
    }
    return kC * (1 + 16 * std::pow(0.53 - el / kPi, 3)) * vertical;
}

bool step(double normal[4][5], Row& state) {
    for (int k = 0; k < 4; ++k) {
        int pivot = k;
        for (int i = k + 1; i < 4; ++i)
            if (std::abs(normal[i][k]) > std::abs(normal[pivot][k])) pivot = i;
        if (std::abs(normal[pivot][k]) < 1e-6) return false;
        for (int j = k; j < 5; ++j) std::swap(normal[k][j], normal[pivot][j]);
        const double scale = normal[k][k];
        for (int j = k; j < 5; ++j) normal[k][j] /= scale;
        for (int i = 0; i < 4; ++i) {
            if (i == k) continue;
            const double factor = normal[i][k];
            for (int j = k; j < 5; ++j) normal[i][j] -= factor * normal[k][j];
        }
    }
    for (int i = 0; i < 4; ++i) state[i] += normal[i][4];
    return true;
}

}  // namespace

std::optional<Position> solveGpsL1(double time, const std::vector<Observation>& observations,
                                   const std::vector<Ephemeris>& ephemerides,
                                   const std::optional<Ionosphere>& ionosphere) {
    if (!std::isfinite(time) || time < 0) return {};
    if (ionosphere) {
        for (double v : ionosphere->alpha)
            if (!std::isfinite(v)) return {};
        for (double v : ionosphere->beta)
            if (!std::isfinite(v)) return {};
    }
    std::vector<Signal> signals;
    std::array<bool, 33> seen{};
    for (const auto& obs : observations) {
        if (obs.prn < 1 || obs.prn > 32 ||
            !(obs.pseudorangeMeters > 1e7 && obs.pseudorangeMeters < 4e7))
            continue;
        if (seen[obs.prn]) return {};
        seen[obs.prn] = true;
        const auto* eph = selectEphemeris(obs.prn, time, ephemerides);
        if (!eph) continue;
        auto sig = satellite(*eph, time, obs.pseudorangeMeters);
        if (sig) signals.push_back(*sig);
    }
    if (signals.size() < 4) return {};
    Row state{};
    for (int iteration = 0; iteration < 12; ++iteration) {
        unsigned used = 0;
        double normal[4][5]{}, ss = 0;
        const auto f = localFrame(state);
        const bool atmospheric = iteration > 0 && std::abs(f.height) < 20000;
        for (const auto& sig : signals) {
            Vector los{};
            for (int i = 0; i < 3; ++i) los[i] = sig.satellite[i] - state[i];
            const double range = std::hypot(los[0], los[1], los[2]);
            if (!std::isfinite(range) || range < 1e6) return {};
            for (auto& component : los) component /= range;
            const double rotation =
                kEarthRate / kC * (sig.satellite[0] * state[1] - sig.satellite[1] * state[0]);
            double delay = 0, weight = 1;
            if (atmospheric) {
                const double radial = std::cos(f.lon) * los[0] + std::sin(f.lon) * los[1];
                const double up = std::cos(f.lat) * radial + std::sin(f.lat) * los[2];
                if (up < std::sin(10 * kPi / 180)) continue;
                const double el = std::asin(std::clamp(up, -1.0, 1.0));
                const double east = -std::sin(f.lon) * los[0] + std::cos(f.lon) * los[1];
                const double north = -std::sin(f.lat) * radial + std::cos(f.lat) * los[2];
                const double height = std::max(-100.0, f.height);
                const double pressure = 1013.25 * std::pow(1 - 2.2557e-5 * height, 5.2568);
                delay = (0.0022768 * pressure + 0.12 * std::exp(-height / 2000)) / up;
                if (ionosphere)
                    delay += ionoDelay(*ionosphere, f, std::atan2(east, north), el, time);
                weight = up * up;
            }
            const Row h{-los[0], -los[1], -los[2], 1};
            const double residual = sig.correctedRange - (range + rotation + state[3] + delay);
            ss += residual * residual;
            for (int i = 0; i < 4; ++i) {
                for (int j = 0; j < 4; ++j) normal[i][j] += weight * h[i] * h[j];
                normal[i][4] += weight * h[i] * residual;
            }
            ++used;
        }
        if (used < 4 || !step(normal, state) ||
            !std::all_of(state.begin(), state.end(), [](double v) { return std::isfinite(v); }))
            return {};
        if (atmospheric && std::hypot(normal[0][4], normal[1][4], normal[2][4]) < 1e-3 &&
            std::abs(normal[3][4]) < 1e-3) {
            const double rms = std::sqrt(ss / used);
            if (!(rms < 50)) return {};
            const auto solution = localFrame(state);
            if (!std::isfinite(solution.height) || solution.height < -1000 ||
                solution.height > 20000)
                return {};
            return Position{{state[0], state[1], state[2]},
                            solution.lat * 180 / kPi,
                            solution.lon * 180 / kPi,
                            solution.height,
                            state[3],
                            used,
                            rms};
        }
    }
    return {};
}

namespace {

struct Predicted {
    Row h;
    double range;
    double sinElevation;
};

std::optional<Predicted> predictRange(const Signal& sig, const Row& state, const LocalFrame& f,
                                      double time, const std::optional<Ionosphere>& ionosphere) {
    Vector los{};
    for (int i = 0; i < 3; ++i) los[i] = sig.satellite[i] - state[i];
    const double range = std::hypot(los[0], los[1], los[2]);
    if (!std::isfinite(range) || range < 1e6) return {};
    for (auto& component : los) component /= range;
    const double radial = std::cos(f.lon) * los[0] + std::sin(f.lon) * los[1];
    const double up = std::cos(f.lat) * radial + std::sin(f.lat) * los[2];
    if (up < std::sin(10 * kPi / 180)) return {};
    const double east = -std::sin(f.lon) * los[0] + std::cos(f.lon) * los[1];
    const double north = -std::sin(f.lat) * radial + std::cos(f.lat) * los[2];
    const double height = std::clamp(f.height, -100.0, 10000.0);
    const double pressure = 1013.25 * std::pow(1 - 2.2557e-5 * height, 5.2568);
    double delay = (0.0022768 * pressure + 0.12 * std::exp(-height / 2000)) / up;
    if (ionosphere)
        delay += ionoDelay(*ionosphere, f, std::atan2(east, north),
                           std::asin(std::clamp(up, -1.0, 1.0)), time);
    const double rotation =
        kEarthRate / kC * (sig.satellite[0] * state[1] - sig.satellite[1] * state[0]);
    return Predicted{{-los[0], -los[1], -los[2], 1}, range + rotation + delay, up};
}

Vector upAxis(const LocalFrame& f) {
    return {std::cos(f.lat) * std::cos(f.lon), std::cos(f.lat) * std::sin(f.lon), std::sin(f.lat)};
}

constexpr double kHorizontalAccel = 0.5;  // m^2/s^3
constexpr double kVerticalAccel = 0.03;
constexpr double kClockSigma = 1000.0;
constexpr double kGateSigmas = 5.0;
constexpr double kMaxCoastSeconds = 30.0;
constexpr double kBiasFloor = 8.0;
// Range errors stay correlated for minutes, so the covariance alone is optimistic.
constexpr double kAccuracyScale = 1.8;
constexpr double kMaxStartSigma = 200.0;

}  // namespace

void PositionFilter::predict(double dt) {
    for (int i = 0; i < 3; ++i) x_[i] += dt * x_[i + 3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < kStates; ++j) p_[i][j] += dt * p_[i + 3][j];
    for (int i = 0; i < kStates; ++i)
        for (int j = 0; j < 3; ++j) p_[i][j] += dt * p_[i][j + 3];
    const auto up = upAxis(localFrame({x_[0], x_[1], x_[2], 0}));
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const double q = (i == j ? kHorizontalAccel : 0.0) +
                             (kVerticalAccel - kHorizontalAccel) * up[i] * up[j];
            p_[i][j] += q * dt * dt * dt / 3;
            p_[i][j + 3] += q * dt * dt / 2;
            p_[i + 3][j] += q * dt * dt / 2;
            p_[i + 3][j + 3] += q * dt;
        }
    }
}

std::optional<Position> PositionFilter::update(double seconds, double time,
                                               const std::vector<Observation>& observations,
                                               const std::vector<Ephemeris>& ephemerides,
                                               const std::optional<Ionosphere>& ionosphere) {
    const double dt = seconds - lastSeconds_;
    if (valid_ && (!(dt > 0) || seconds - lastGoodSeconds_ > kMaxCoastSeconds || rejected_ > 5))
        reset();
    if (!valid_) {
        const auto start = solveGpsL1(time, observations, ephemerides, ionosphere);
        if (!start) return {};
        for (int i = 0; i < 3; ++i) {
            x_[i] = start->ecefMeters[i];
            p_[i][i] = 300.0 * 300.0;
            p_[i + 3][i + 3] = 10.0 * 10.0;
        }
        valid_ = true;
    } else {
        predict(dt);
    }
    lastSeconds_ = seconds;

    struct Measured {
        Signal signal;
        double sigma, residual;
    };
    std::vector<Measured> measured;
    const auto state4 = [this] { return Row{x_[0], x_[1], x_[2], x_[6]}; };
    const auto prior = localFrame(state4());
    for (const auto& obs : observations) {
        if (!(obs.pseudorangeMeters > 1e7 && obs.pseudorangeMeters < 4e7)) continue;
        const auto* eph = selectEphemeris(obs.prn, time, ephemerides);
        if (!eph) continue;
        const auto sig = satellite(*eph, time, obs.pseudorangeMeters);
        if (!sig) continue;
        const auto pred = predictRange(*sig, state4(), prior, time, ionosphere);
        if (!pred) continue;
        measured.push_back({*sig, obs.sigmaMeters / std::sqrt(pred->sinElevation),
                            sig->correctedRange - pred->range});
    }
    if (measured.size() < 3) return {};

    // The clock is solved fresh every epoch, starting from the median satellite.
    std::sort(measured.begin(), measured.end(),
              [](const Measured& a, const Measured& b) { return a.residual < b.residual; });
    const double median = measured[measured.size() / 2].residual;
    std::sort(measured.begin(), measured.end(), [median](const Measured& a, const Measured& b) {
        return std::abs(a.residual - median) < std::abs(b.residual - median);
    });
    for (int i = 0; i < kStates; ++i) p_[i][6] = p_[6][i] = 0;
    p_[6][6] = kClockSigma * kClockSigma;
    x_[6] = median;

    unsigned used = 0;
    double ss = 0;
    for (const auto& m : measured) {
        const auto pred = predictRange(m.signal, state4(), prior, time, ionosphere);
        if (!pred) continue;
        std::array<double, kStates> ph{};
        double variance = m.sigma * m.sigma;
        for (int i = 0; i < kStates; ++i)
            ph[i] = p_[i][0] * pred->h[0] + p_[i][1] * pred->h[1] + p_[i][2] * pred->h[2] +
                    p_[i][6];
        variance += ph[0] * pred->h[0] + ph[1] * pred->h[1] + ph[2] * pred->h[2] + ph[6];
        const double innovation = m.signal.correctedRange - pred->range - x_[6];
        if (innovation * innovation > kGateSigmas * kGateSigmas * variance) continue;
        for (int i = 0; i < kStates; ++i) x_[i] += ph[i] / variance * innovation;
        for (int i = 0; i < kStates; ++i)
            for (int j = 0; j < kStates; ++j) p_[i][j] -= ph[i] * ph[j] / variance;
        ss += innovation * innovation;
        ++used;
    }
    rejected_ = used * 2 > measured.size() && used >= 3 ? 0 : rejected_ + 1;
    if (used < 3) return {};
    if (used >= 4) lastGoodSeconds_ = seconds;

    const auto f = localFrame(state4());
    if (!std::isfinite(f.height) || f.height < -1000 || f.height > 20000) {
        reset();
        return {};
    }
    const auto up = upAxis(f);
    double vertical = 0;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) vertical += up[i] * p_[i][j] * up[j];
    const double horizontal = p_[0][0] + p_[1][1] + p_[2][2] - vertical;
    const double horizontalSigma = std::sqrt(std::max(0.0, horizontal));
    if (horizontalSigma > kMaxStartSigma) return {};
    return Position{{x_[0], x_[1], x_[2]},
                    f.lat * 180 / kPi,
                    f.lon * 180 / kPi,
                    f.height,
                    x_[6],
                    used,
                    std::sqrt(ss / used),
                    std::hypot(kAccuracyScale * horizontalSigma, kBiasFloor),
                    std::hypot(kAccuracyScale * std::sqrt(std::max(0.0, vertical)),
                               2 * kBiasFloor)};
}

std::array<double, 3> geodeticToEcef(double latitudeDegrees, double longitudeDegrees,
                                     double altitudeMeters) {
    constexpr double a = 6378137.0, e2 = 6.6943799901413165e-3;
    const double lat = latitudeDegrees * kPi / 180, lon = longitudeDegrees * kPi / 180;
    const double n = a / std::sqrt(1 - e2 * std::sin(lat) * std::sin(lat));
    return {(n + altitudeMeters) * std::cos(lat) * std::cos(lon),
            (n + altitudeMeters) * std::cos(lat) * std::sin(lon),
            (n * (1 - e2) + altitudeMeters) * std::sin(lat)};
}

std::optional<LookAngles> lookAngles(const Ephemeris& orbit, double time,
                                     const std::array<double, 3>& receiver) {
    constexpr double kTypicalRange = 0.072 * kC;
    const auto now = satellite(orbit, time, kTypicalRange);
    const auto later = satellite(orbit, time + 1, kTypicalRange);
    if (!now || !later) return {};
    Vector los{};
    for (int i = 0; i < 3; ++i) los[i] = now->satellite[i] - receiver[i];
    const double range = std::hypot(los[0], los[1], los[2]);
    const double rangeLater = std::hypot(later->satellite[0] - receiver[0],
                                         later->satellite[1] - receiver[1],
                                         later->satellite[2] - receiver[2]);
    if (!std::isfinite(range) || range < 1e6) return {};
    const auto f = localFrame({receiver[0], receiver[1], receiver[2], 0});
    const double radial = std::cos(f.lon) * los[0] + std::sin(f.lon) * los[1];
    const double up = std::cos(f.lat) * radial + std::sin(f.lat) * los[2];
    const double east = -std::sin(f.lon) * los[0] + std::cos(f.lon) * los[1];
    const double north = -std::sin(f.lat) * radial + std::cos(f.lat) * los[2];
    double azimuth = std::atan2(east, north);
    if (azimuth < 0) azimuth += 2 * kPi;
    return LookAngles{std::atan2(up, std::hypot(east, north)), azimuth, rangeLater - range};
}

}  // namespace bcm47511::navigation
