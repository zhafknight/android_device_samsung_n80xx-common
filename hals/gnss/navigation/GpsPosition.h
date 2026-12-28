// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <optional>
#include <vector>

namespace bcm47511::navigation {

// Times are continuous GPS seconds since 1980-01-06. Angles are radians.
struct Ephemeris {
    int prn, health;
    double toe, toc, fitHours;
    double sqrtA, eccentricity, m0, deltaN, omega, omega0, omegaDot, i0, iDot;
    double cuc, cus, crc, crs, cic, cis;
    double af0, af1, af2, tgd;
};

struct Observation {
    int prn;
    double pseudorangeMeters;
    double sigmaMeters = 10.0;
};

struct Ionosphere {
    std::array<double, 4> alpha, beta;
};

struct Position {
    std::array<double, 3> ecefMeters;
    double latitudeDegrees, longitudeDegrees, altitudeMeters;
    double clockBiasMeters;
    unsigned satellites;
    double residualRmsMeters;
    double horizontalAccuracyMeters = 0.0;
    double verticalAccuracyMeters = 0.0;
};

std::optional<Position> solveGpsL1(double receiveTime, const std::vector<Observation>& observations,
                                   const std::vector<Ephemeris>& ephemerides,
                                   const std::optional<Ionosphere>& ionosphere);

struct LookAngles {
    double elevation, azimuth;
    double rangeRate;  // m/s, positive when the satellite recedes
};

std::array<double, 3> geodeticToEcef(double latitudeDegrees, double longitudeDegrees,
                                     double altitudeMeters);

// Works for ephemeris and almanac records alike.
std::optional<LookAngles> lookAngles(const Ephemeris& orbit, double time,
                                     const std::array<double, 3>& receiver);

// Position/velocity filter on raw pseudoranges. Keeps going on three satellites.
class PositionFilter {
   public:
    void reset() { *this = PositionFilter{}; }
    // monotonicSeconds is the receiver clock, receiveTime the GPS time estimate.
    std::optional<Position> update(double monotonicSeconds, double receiveTime,
                                   const std::vector<Observation>& observations,
                                   const std::vector<Ephemeris>& ephemerides,
                                   const std::optional<Ionosphere>& ionosphere);

   private:
    static constexpr int kStates = 7;  // position, velocity, clock
    void predict(double dt);

    std::array<double, kStates> x_{};
    std::array<std::array<double, kStates>, kStates> p_{};
    double lastSeconds_ = 0.0;
    double lastGoodSeconds_ = 0.0;
    unsigned rejected_ = 0;
    bool valid_ = false;
};

}  // namespace bcm47511::navigation
