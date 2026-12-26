// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace bcm47511 {

struct Identity {
    std::string vendor;
    std::string product;
};

struct MeifFrame {
    uint16_t type;
    uint8_t sequence;
    uint8_t peerSequence;
    std::vector<uint8_t> payload;
};

class MeifDecoder {
   public:
    std::optional<MeifFrame> consume(uint8_t byte);

   private:
    enum class State { Start, Sync, Header, Body, Escape } state_ = State::Start;
    std::vector<uint8_t> frame_;
    size_t length_ = 0;
};

class BootReport {
   public:
    bool consume(const uint8_t* bytes, size_t count, Identity& result);

   private:
    MeifDecoder decoder_;
};

std::vector<uint8_t> encodeMeif(uint16_t type, uint8_t sequence,
                                const std::vector<uint8_t>& payload);
std::vector<uint8_t> buildEcpuTransitionFrame();

inline constexpr char kPatchPath[] = "/vendor/firmware/bcm47511a0_patch.bin";
std::vector<std::vector<uint8_t>> buildPatchFrames(const char* path);
int identify(int fd, Identity& result);
int enterEcpuMode(int fd, uint32_t& asicId);

}  // namespace bcm47511
