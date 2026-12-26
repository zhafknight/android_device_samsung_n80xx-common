// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>

namespace bcm47511 {

// Host side of the ECPU code loop, one update per tracking report.
class CodeLoop {
   public:
    static constexpr double kUnitsPerChip = 327680.0;

    void reset() { *this = CodeLoop{}; }
    // Returns the code correction to send, in 1/327680 chip.
    int32_t update(double discriminator, bool valid);
    double offsetChips() const { return offset_; }

   private:
    double offset_ = 0.0;
    double drift_ = 0.0;
    // Corrections show up three reports after they are sent.
    std::array<double, 3> sent_{};
    uint32_t samples_ = 0;
};

}  // namespace bcm47511
