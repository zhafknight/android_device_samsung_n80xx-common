// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "navigation/Lnav.h"

#include <cstdint>
#include <deque>
#include <optional>

namespace bcm47511 {

struct DecodedSubframe {
    navigation::LnavSubframe data;
    uint32_t towEndSeconds;
    uint8_t subframeId;
};

class LnavAssembler {
   public:
    void reset();
    std::optional<DecodedSubframe> pushBit(uint8_t bit);

    bool hasTowSync() const { return hasTowSync_; }
    double currentTransmitSeconds() const {
        return static_cast<double>(lastSubframeEndTow_) +
               static_cast<double>(bitsSinceLastSubframe_) * 0.020;
    }

   private:
    std::optional<DecodedSubframe> tryDecode(bool inverted) const;

    std::deque<uint8_t> bits_;
    bool hasTowSync_ = false;
    uint32_t lastSubframeEndTow_ = 0;
    uint64_t bitsSinceLastSubframe_ = 0;
};

}  // namespace bcm47511
