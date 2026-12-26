// SPDX-License-Identifier: Apache-2.0
#include "Ecpu.h"

#include <algorithm>

namespace bcm47511 {
namespace {

uint32_t le32(const uint8_t* p) {
    return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}

}  // namespace

uint8_t ecpuCrc8(const uint8_t* bytes, size_t length) {
    uint8_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc << 1) ^ ((crc & 0x80) ? 0x4d : 0);
    }
    return crc;
}

uint8_t ecpuSeqBucket(uint8_t channel) {
    const uint8_t c = channel & 0x3f;
    if (c == 0x38 || c == 0x3e) return 0;
    return c & 0x1f;
}

void EcpuEncoder::reset() { sequences_.fill(0); }

std::vector<uint8_t> EcpuEncoder::encode(uint8_t channel, uint8_t command,
                                         const uint32_t* words, size_t wordCount) {
    std::vector<uint8_t> out;
    out.reserve(8 + wordCount * 4);
    if (wordCount == 0) {
        out.push_back(0xff);
        out.push_back(0x00);
    } else {
        out.push_back(0xfe);
        out.push_back(static_cast<uint8_t>(wordCount - 1));
    }
    out.push_back(0xfd);
    out.push_back(static_cast<uint8_t>((channel & 0x3f) | 0x40));
    out.push_back(command);
    out.push_back(sequences_[ecpuSeqBucket(channel)]++);
    for (size_t i = 0; i < wordCount; ++i) {
        const uint32_t w = words[i];
        out.push_back(static_cast<uint8_t>(w & 0xff));
        out.push_back(static_cast<uint8_t>((w >> 8) & 0xff));
        out.push_back(static_cast<uint8_t>((w >> 16) & 0xff));
        out.push_back(static_cast<uint8_t>((w >> 24) & 0xff));
    }
    out.push_back(ecpuCrc8(out.data(), out.size()));
    out.push_back(0xfc);
    return out;
}

std::optional<EcpuFrame> EcpuDecoder::consume(uint8_t byte) {
    pending_.push_back(byte);
    while (!pending_.empty()) {
        auto sync = std::find_if(pending_.begin(), pending_.end(),
                                 [](uint8_t b) { return b == 0xfe || b == 0xff; });
        pending_.erase(pending_.begin(), sync);
        if (pending_.size() < 3) return {};
        const unsigned words = pending_[0] == 0xff ? 0u : unsigned(pending_[1]) + 1;
        if (words > 67 || pending_[2] != 0xfd || (pending_[0] == 0xff && pending_[1] != 0)) {
            pending_.erase(pending_.begin());
            continue;
        }
        const size_t length = 8 + 4 * words;
        if (pending_.size() < length) return {};
        if (pending_[length - 1] != 0xfc ||
            ecpuCrc8(pending_.data(), length - 2) != pending_[length - 2]) {
            pending_.erase(pending_.begin());
            continue;
        }

        EcpuFrame frame{static_cast<uint8_t>(pending_[3] & 0x3f), pending_[4], pending_[5], {}};
        frame.words.reserve(words);
        for (size_t i = 0; i < words; ++i) frame.words.push_back(le32(pending_.data() + 6 + i * 4));
        pending_.erase(pending_.begin(), pending_.begin() + length);
        return frame;
    }
    return {};
}

}  // namespace bcm47511
