// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "GpsPosition.h"

#include <array>
#include <cstdint>
#include <optional>

namespace bcm47511::navigation {

// GPS L1 C/A navigation subframe, 10 de-inverted 24-bit words.
// The receiver must have verified the LNAV word parity.
using LnavSubframe = std::array<uint8_t, 30>;

class GpsNavigation {
   public:
    bool ingestSubframe(int prn, const LnavSubframe& data, double referenceGpsSeconds);
    std::optional<Position> solve(double receiveTime,
                                  const std::vector<Observation>& observations) const;
    std::optional<Position> track(PositionFilter& filter, double monotonicSeconds,
                                  double receiveTime,
                                  const std::vector<Observation>& observations) const;

   private:
    std::vector<Ephemeris> ephemerides() const;
    std::optional<Ionosphere> ionosphere(double time) const;

    struct Satellite {
        std::array<std::optional<LnavSubframe>, 3> frames;
        std::optional<Ephemeris> ephemeris;
    };
    std::array<Satellite, 32> satellites_;
    std::optional<Ionosphere> ionosphere_;
    double ionosphereTime_ = 0;
};

}  // namespace bcm47511::navigation
