// SPDX-License-Identifier: Apache-2.0
#include "Meif.h"
#include "Ecpu.h"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>

namespace bcm47511 {
namespace {

uint16_t le16(const uint8_t* p) { return p[0] | (static_cast<uint16_t>(p[1]) << 8); }

std::string nameField(const uint8_t* p) {
    const auto end = std::find(p, p + 16, 0);
    if (!std::all_of(p, end, [](uint8_t c) { return c >= 0x20 && c < 0x7f; })) return {};
    return std::string(p, end);
}

int writeAll(int fd, const uint8_t* data, size_t size) {
    size_t sent = 0;
    while (sent < size) {
        ssize_t n = write(fd, data + sent, size - sent);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && errno == EAGAIN) {
            pollfd pfd{fd, POLLOUT, 0};
            poll(&pfd, 1, 50);
            continue;
        }
        if (n <= 0) return n ? -errno : -EIO;
        sent += static_cast<size_t>(n);
    }
    return 0;
}

void drainInput(int fd, int durationMs) {
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(durationMs);
    uint8_t buf[256];
    while (Clock::now() < deadline) {
        const auto rem = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now()).count();
        pollfd pfd{fd, POLLIN, 0};
        int ready = poll(&pfd, 1, std::max<int>(0, static_cast<int>(rem)));
        if (ready <= 0) break;
        if (pfd.revents & POLLIN) {
            ssize_t n = read(fd, buf, sizeof(buf));
            if (n <= 0 && errno != EAGAIN && errno != EINTR) break;
        }
    }
}

}  // namespace

std::optional<MeifFrame> MeifDecoder::consume(uint8_t byte) {
    constexpr uint8_t escape = 0xa5;
    switch (state_) {
        case State::Start:
            if (byte == escape) state_ = State::Sync;
            return {};
        case State::Sync:
            if (byte == 0x93) {
                frame_.clear();
                state_ = State::Header;
            } else if (byte != escape) {
                state_ = State::Start;
            }
            return {};
        case State::Header:
            frame_.push_back(byte);
            if (frame_.size() == 6) {
                length_ = le16(frame_.data() + 2);
                if (length_ < 6 || length_ > 2048 || length_ % 2) {
                    state_ = byte == escape ? State::Sync : State::Start;
                } else {
                    state_ = State::Body;
                }
            }
            return {};
        case State::Body:
            if (byte == escape) {
                state_ = State::Escape;
                return {};
            }
            frame_.push_back(byte);
            break;
        case State::Escape:
            if (byte == escape) {
                frame_.push_back(byte);
                state_ = State::Body;
                break;
            }
            if (byte == 0x93) {
                frame_.clear();
                state_ = State::Header;
                return {};
            }
            state_ = State::Start;
            if (byte != 0x68 || frame_.size() != length_ + 2) return {};
            uint16_t checksum = 0;
            for (size_t i = 0; i < frame_.size() - 2; ++i) checksum += frame_[i];
            if (checksum != le16(frame_.data() + frame_.size() - 2)) return {};
            return MeifFrame{
                le16(frame_.data()), frame_[4], frame_[5], {frame_.begin() + 6, frame_.end() - 2}};
    }

    if (frame_.size() > length_ + 2) state_ = State::Start;
    return {};
}

bool BootReport::consume(const uint8_t* bytes, size_t count, Identity& result) {
    for (size_t i = 0; i < count; ++i) {
        const auto frame = decoder_.consume(bytes[i]);
        if (!frame || frame->type != 8 || frame->payload.size() != 66) continue;
        const auto* payload = frame->payload.data();
        if (le16(payload) != 1 || le16(payload + 2) != 1 || le16(payload + 4) != 64) continue;
        Identity id{nameField(payload + 34), nameField(payload + 50)};
        if (!id.vendor.empty() && !id.product.empty()) {
            result = std::move(id);
            return true;
        }
    }
    return false;
}

std::vector<uint8_t> encodeMeif(uint16_t type, uint8_t sequence,
                                const std::vector<uint8_t>& payload) {
    const uint16_t len = static_cast<uint16_t>(payload.size() + 6);
    const uint8_t header[6] = {
        static_cast<uint8_t>(type & 0xff), static_cast<uint8_t>(type >> 8),
        static_cast<uint8_t>(len & 0xff),  static_cast<uint8_t>(len >> 8),
        sequence,                          0x00,
    };

    std::vector<uint8_t> out;
    out.reserve(payload.size() + 16);
    out.push_back(0xa5);
    out.push_back(0x93);

    uint16_t sum = 0;
    for (uint8_t b : header) {
        out.push_back(b);
        sum = static_cast<uint16_t>(sum + b);
    }
    auto pushEscaped = [&](uint8_t b) {
        out.push_back(b);
        if (b == 0xa5) out.push_back(0xa5);
    };
    for (uint8_t b : payload) {
        pushEscaped(b);
        sum = static_cast<uint16_t>(sum + b);
    }
    pushEscaped(static_cast<uint8_t>(sum & 0xff));
    pushEscaped(static_cast<uint8_t>(sum >> 8));
    out.push_back(0xa5);
    out.push_back(0x68);
    return out;
}

std::vector<uint8_t> buildEcpuTransitionFrame() {
    // Hardware-only BCM47511A0 boot configuration TLVs (no executable code).
    static constexpr uint8_t kConfigItems[] = {
        0xa8, 0x0b, 0x00, 0x01, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfe, 0x02,
        0xa8, 0x07, 0x00, 0x02, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xa8, 0x09, 0x00, 0x47, 0x06, 0x00, 0x0d, 0x01, 0x01, 0x00, 0x00, 0x00,
        0xa8, 0x07, 0x00, 0xac, 0x04, 0x00, 0xf1, 0x06, 0x97, 0x23,
        0xa8, 0x1b, 0x00, 0x09, 0x18, 0x00,
            0x90, 0x15, 0x20, 0x00, 0x70, 0x38, 0x03, 0x00,
            0x68, 0x15, 0x20, 0x00, 0xf8, 0xae, 0x00, 0x89,
            0xaa, 0x15, 0x20, 0x00, 0xf8, 0x0e, 0x00, 0x89,
        0xa8, 0x04, 0x00, 0xb7, 0x01, 0x00, 0x00,
        0xa8, 0x27, 0x00, 0xb1, 0x24, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x26, 0x00, 0x26, 0x00,
            0xb3, 0x00, 0xb3, 0x00, 0xff, 0xff, 0xff, 0xff,
            0xa0, 0x00, 0x20, 0x00, 0x24, 0x00, 0x26, 0x00,
            0xa3, 0x00, 0xa3, 0x00, 0x26, 0x00, 0xa0, 0x00,
            0xa0, 0x00, 0x27, 0x43,
        0xa8, 0x03, 0x00, 0xfe, 0x00, 0x00,
    };

    std::vector<uint8_t> tlv = {0x02, 0xdb, 0x00, 0x00, 0x00};
    tlv.insert(tlv.end(), std::begin(kConfigItems), std::end(kConfigItems));

    uint32_t sum = 0;
    for (uint8_t b : tlv) sum += b;
    tlv.push_back(0xcc);
    tlv.push_back(static_cast<uint8_t>(sum & 0xff));
    tlv.push_back(static_cast<uint8_t>((sum >> 8) & 0xff));
    tlv.push_back(static_cast<uint8_t>((sum >> 16) & 0xff));
    tlv.push_back(static_cast<uint8_t>((sum >> 24) & 0xff));
    tlv.push_back(0xcb);
    tlv.insert(tlv.end(), {0xff, 0xff, 0xff, 0xff});

    std::vector<uint8_t> payload(6, 0);
    payload[0] = 0x11;
    payload[1] = 0x11;
    payload.insert(payload.end(), tlv.begin(), tlv.end());
    while ((payload.size() + 6) % 4 != 0) payload.push_back(0);
    return encodeMeif(0x0010, 1, payload);
}

int identify(int fd, Identity& result) {
    using Clock = std::chrono::steady_clock;
    std::array<uint8_t, 20> sync;
    sync.fill(0x80);
    const auto deadline = Clock::now() + std::chrono::seconds(2);
    auto nextSync = Clock::now();
    BootReport parser;
    EcpuDecoder ecpu;
    while (Clock::now() < deadline) {
        if (Clock::now() >= nextSync) {
            if (int err = writeAll(fd, sync.data(), sync.size())) return err;
            nextSync = Clock::now() + std::chrono::milliseconds(300);
        }
        const auto delay = std::min(nextSync, deadline) - Clock::now();
        const int ms = std::chrono::ceil<std::chrono::milliseconds>(delay).count();
        pollfd pfd{fd, POLLIN, 0};
        int ready = poll(&pfd, 1, std::max(0, ms));
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0) return -errno;
        if (!ready) continue;
        if (pfd.revents & (POLLERR | POLLNVAL)) return -EIO;

        if (pfd.revents & POLLIN) {
            uint8_t bytes[256];
            ssize_t n = read(fd, bytes, sizeof(bytes));
            if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
            if (n <= 0) return n ? -errno : -ENODEV;
            if (parser.consume(bytes, n, result)) return 0;
            for (ssize_t i = 0; i < n; ++i)
                if (ecpu.consume(bytes[i])) return -EALREADY;
        } else if (pfd.revents & POLLHUP) {
            return -ENODEV;
        }
    }
    return -ETIMEDOUT;
}

std::vector<std::vector<uint8_t>> buildPatchFrames(const char* path) {
    std::vector<std::vector<uint8_t>> frames;
    FILE* f = std::fopen(path, "rbe");
    if (!f) return frames;
    std::vector<uint8_t> img;
    uint8_t buf[4096];
    for (size_t n; (n = std::fread(buf, 1, sizeof(buf), f)) > 0;) img.insert(img.end(), buf, buf + n);
    std::fclose(f);
    for (size_t off = 0; off + 8 <= img.size();) {
        const size_t len = img[off] | size_t(img[off + 1]) << 8;
        if (len < 8 || off + len > img.size() || img[off + 2] != 0x11 || img[off + 3] != 0x11) {
            frames.clear();
            break;
        }
        std::vector<uint8_t> payload(img.begin() + off + 2, img.begin() + off + len);
        while ((payload.size() + 6) % 4 != 0) payload.push_back(0);
        frames.push_back(encodeMeif(0x0010, static_cast<uint8_t>(frames.size() + 1), payload));
        off += len;
    }
    return frames;
}

int enterEcpuMode(int fd, uint32_t& asicId) {
    auto frames = buildPatchFrames(kPatchPath);
    if (frames.empty()) frames.push_back(buildEcpuTransitionFrame());
    for (const auto& frame : frames) {
        if (int err = writeAll(fd, frame.data(), frame.size())) return err;
        drainInput(fd, 220);
    }

    static constexpr uint8_t kEcpuSync[36] = {
        0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
        0x80, 0x80, 0x80, 0x80, 0xfe, 0x00, 0xfd, 0x00, 0x00, 0x55, 0xaa, 0x00,
        0xff, 0xfc, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    if (int err = writeAll(fd, kEcpuSync, sizeof(kEcpuSync))) return err;

    EcpuEncoder enc;
    const auto reset = enc.encode(0x00, 0x00, nullptr, 0);
    if (int err = writeAll(fd, reset.data(), reset.size())) return err;

    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::milliseconds(600);
    EcpuDecoder decoder;
    while (Clock::now() < deadline) {
        const auto rem = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now()).count();
        pollfd pfd{fd, POLLIN, 0};
        int ready = poll(&pfd, 1, std::max<int>(0, static_cast<int>(rem)));
        if (ready < 0 && errno == EINTR) continue;
        if (ready <= 0) break;
        if (pfd.revents & POLLIN) {
            uint8_t bytes[256];
            ssize_t n = read(fd, bytes, sizeof(bytes));
            if (n <= 0) continue;
            for (ssize_t i = 0; i < n; ++i) {
                auto rsp = decoder.consume(bytes[i]);
                if (rsp && rsp->channel == 0x00 && rsp->type == 0x00 && rsp->words.size() == 1) {
                    asicId = rsp->words[0];
                    return 0;
                }
            }
        }
    }
    return -ETIMEDOUT;
}

}  // namespace bcm47511
