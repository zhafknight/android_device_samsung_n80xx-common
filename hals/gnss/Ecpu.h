// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace bcm47511 {

struct EcpuFrame {
    uint8_t channel;
    uint8_t type;
    uint8_t sequence;
    std::vector<uint32_t> words;
};

uint8_t ecpuCrc8(const uint8_t* bytes, size_t length);
uint8_t ecpuSeqBucket(uint8_t channel);

class EcpuEncoder {
   public:
    void reset();
    std::vector<uint8_t> encode(uint8_t channel, uint8_t command,
                                const uint32_t* words, size_t wordCount);

   private:
    std::array<uint8_t, 32> sequences_{};
};

class EcpuDecoder {
   public:
    std::optional<EcpuFrame> consume(uint8_t byte);

   private:
    std::vector<uint8_t> pending_;
};

}  // namespace bcm47511
