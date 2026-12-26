// SPDX-License-Identifier: Apache-2.0
#include "LnavAssembler.h"

namespace bcm47511 {
namespace {

uint8_t parity32(uint32_t v) { return static_cast<uint8_t>(__builtin_parity(v)); }

bool verifyWord(uint32_t rawWord, uint8_t d29Prev, uint8_t d30Prev, uint32_t& data24) {
    const uint32_t d = (rawWord >> 6) & 0x00ffffffu;
    const uint32_t w = d30Prev ? (d ^ 0x00ffffffu) : d;

    // IS-GPS-200N Table 20-XIV Hamming (32,26) parity equations.
    const uint8_t p25 = static_cast<uint8_t>(d29Prev ^ parity32(w & 0xec7cd2u));
    const uint8_t p26 = static_cast<uint8_t>(d30Prev ^ parity32(w & 0x763e69u));
    const uint8_t p27 = static_cast<uint8_t>(d29Prev ^ parity32(w & 0xbb1f34u));
    const uint8_t p28 = static_cast<uint8_t>(d30Prev ^ parity32(w & 0x5d8f9au));
    const uint8_t p29 = static_cast<uint8_t>(d30Prev ^ parity32(w & 0xaec7cdu));
    const uint8_t p30 = static_cast<uint8_t>(d29Prev ^ parity32(w & 0x2dea27u));

    const uint32_t expected = (uint32_t(p25) << 5) | (uint32_t(p26) << 4) |
                              (uint32_t(p27) << 3) | (uint32_t(p28) << 2) |
                              (uint32_t(p29) << 1) | uint32_t(p30);
    if ((rawWord & 0x3fu) != expected) return false;
    data24 = w;
    return true;
}

}  // namespace

void LnavAssembler::reset() {
    bits_.clear();
    hasTowSync_ = false;
    lastSubframeEndTow_ = 0;
    bitsSinceLastSubframe_ = 0;
}

std::optional<DecodedSubframe> LnavAssembler::tryDecode(bool inverted) const {
    auto bitAt = [&](size_t idx) -> uint8_t {
        return static_cast<uint8_t>((bits_[idx] ^ (inverted ? 1u : 0u)) & 1u);
    };

    auto readWord = [&](size_t offset) -> uint32_t {
        uint32_t w = 0;
        for (size_t i = 0; i < 30; ++i) w = (w << 1) | bitAt(offset + i);
        return w;
    };

    const uint32_t w1 = readWord(2);
    if (((w1 >> 22) & 0xffu) != 0x8bu) return {};

    uint8_t d29 = bitAt(0);
    uint8_t d30 = bitAt(1);
    navigation::LnavSubframe out{};
    uint32_t howData = 0;

    for (size_t wordIdx = 0; wordIdx < 10; ++wordIdx) {
        const uint32_t raw = readWord(2 + wordIdx * 30);
        uint32_t data24 = 0;
        if (!verifyWord(raw, d29, d30, data24)) return {};
        if (wordIdx == 0 && ((data24 >> 16) & 0xffu) != 0x8bu) return {};
        if (wordIdx == 1) howData = data24;
        out[wordIdx * 3 + 0] = static_cast<uint8_t>((data24 >> 16) & 0xffu);
        out[wordIdx * 3 + 1] = static_cast<uint8_t>((data24 >> 8) & 0xffu);
        out[wordIdx * 3 + 2] = static_cast<uint8_t>(data24 & 0xffu);
        d29 = static_cast<uint8_t>((raw >> 1) & 1u);
        d30 = static_cast<uint8_t>(raw & 1u);
    }

    const uint32_t zCount = (howData >> 7) & 0x1ffffu;
    const uint8_t sfId = static_cast<uint8_t>((howData >> 2) & 0x7u);
    if (zCount == 0 || zCount > 100800 || sfId < 1 || sfId > 5) return {};

    return DecodedSubframe{out, zCount * 6u, sfId};
}

std::optional<DecodedSubframe> LnavAssembler::pushBit(uint8_t bit) {
    bits_.push_back(bit & 1u);
    if (hasTowSync_) ++bitsSinceLastSubframe_;
    if (bits_.size() > 302) bits_.pop_front();
    if (bits_.size() < 302) return {};

    auto decoded = tryDecode(false);
    if (!decoded) decoded = tryDecode(true);
    if (!decoded) return {};

    hasTowSync_ = true;
    lastSubframeEndTow_ = decoded->towEndSeconds;
    bitsSinceLastSubframe_ = 0;
    bits_.erase(bits_.begin(), bits_.begin() + 300);
    return decoded;
}

}  // namespace bcm47511
