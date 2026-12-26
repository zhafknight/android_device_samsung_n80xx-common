// SPDX-License-Identifier: Apache-2.0
#include "CodeLoop.h"

#include <algorithm>
#include <cmath>

namespace bcm47511 {

namespace {
constexpr double kAlpha = 0.1;
constexpr double kBeta = 0.004;
constexpr double kGain = 0.4;
constexpr double kMaxStepChips = 0.25;
constexpr double kMaxDriftChips = 0.02;
constexpr uint32_t kDriftAfter = 10;
}  // namespace

int32_t CodeLoop::update(double discriminator, bool valid) {
    offset_ += drift_ - sent_[2];
    if (valid) {
        ++samples_;
        const double residual = discriminator - offset_;
        offset_ += std::max(kAlpha, 1.0 / samples_) * residual;
        if (samples_ > kDriftAfter)
            drift_ = std::clamp(drift_ + kBeta * residual, -kMaxDriftChips, kMaxDriftChips);
    }
    const double error = offset_ - sent_[0] - sent_[1];
    const double step = std::clamp(kGain * error, -kMaxStepChips, kMaxStepChips);
    const auto units = static_cast<int32_t>(std::lround(step * kUnitsPerChip));
    sent_ = {units / kUnitsPerChip, sent_[0], sent_[1]};
    return units;
}

}  // namespace bcm47511
