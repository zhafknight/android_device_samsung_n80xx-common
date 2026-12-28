// SPDX-License-Identifier: Apache-2.0
#include "Receiver.h"
#include "Meif.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string_view>
#include <type_traits>

namespace bcm47511 {
namespace {

constexpr double kGpsL1Hz = 1575420000.0;
constexpr double kSpeedOfLight = 299792458.0;
constexpr double kGpsEpochUnixSec = 315964800.0;
constexpr double kGpsUtcLeapSec = 18.0;
constexpr double kSecondsPerWeek = 604800.0;
constexpr double kLatchBitSec = 0.020;
constexpr double kChipSec = 1.0 / 1.023e6;
constexpr uint8_t kBadBitsUnusable = 20;
constexpr uint32_t kLostBlocksMax = 45;
constexpr double kRangeSigma = 15.0;
constexpr double kL1Wavelength = kSpeedOfLight / kGpsL1Hz;
constexpr double kPi = 3.14159265358979323846;
constexpr double kEphemerisPlanAge = 4 * 3600.0;
constexpr double kAlmanacMaxAge = 21 * 86400.0;
constexpr char kAssistPath[] = "/data/vendor/gnss/assist.bin";
constexpr char kAssistTmpPath[] = "/data/vendor/gnss/assist.bin.tmp";
constexpr uint32_t kAssistMagic = 0x41473834u;
constexpr uint32_t kAssistVersion = 1;

struct AssistFileHeader {
    uint32_t magic;
    uint32_t version;
    uint32_t ephemerisCount;
    uint32_t almanacCount;
    double clockHz;
    double refPos[3];
    double refPosGps;
    double refPosSigma;
    uint32_t hasRefPos;
    uint32_t hasIonosphere;
    double ionosphereTime;
    double alpha[4];
    double beta[4];
};
static_assert(std::is_trivially_copyable_v<navigation::Ephemeris>);

// Correlator powers: 12-bit mantissa, 4-bit negative exponent (0..7 wrap to 16..23).
double tapValue(uint32_t v) {
    const int e = v & 0xfu;
    return std::ldexp(static_cast<double>((v >> 4) & 0xfffu), -(e >= 8 ? e : e + 16));
}

int64_t nowBoottimeNs() {
    timespec ts{};
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return int64_t(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

int64_t nowRealtimeMs() {
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    return int64_t(ts.tv_sec) * 1000LL + ts.tv_nsec / 1000000LL;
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

std::string formatDegMin(double deg, bool isLat) {
    const double absDeg = std::abs(deg);
    const int whole = static_cast<int>(std::floor(absDeg));
    const double minutes = (absDeg - whole) * 60.0;
    char buf[32];
    if (isLat)
        std::snprintf(buf, sizeof(buf), "%02d%07.4f,%c", whole, minutes, deg >= 0 ? 'N' : 'S');
    else
        std::snprintf(buf, sizeof(buf), "%03d%07.4f,%c", whole, minutes, deg >= 0 ? 'E' : 'W');
    return buf;
}

}  // namespace

FrequencyPlan computeFrequencyPlan() {
    constexpr double fRef = 26000000.0;
    constexpr uint32_t pllWord = 0x1e8ce602u;

    FrequencyPlan p{};
    p.fLo = (static_cast<double>(pllWord) * fRef * 2.0) / 16777216.0;
    p.fSample = p.fLo / 20.0;
    p.scale = 4294967296.0 / p.fSample;

    const double raw10m = p.scale * 10000000.0;
    p.reg1b0 = static_cast<uint32_t>(std::floor(raw10m + 0.5));
    const double err = (static_cast<double>(p.reg1b0) / raw10m) - 1.0;
    p.fIf = (p.fLo - kGpsL1Hz) - err * kGpsL1Hz;

    p.w0If = static_cast<uint32_t>(static_cast<int32_t>(
        std::floor((p.fIf / p.fSample) * 4294967296.0 + 0.5)));
    p.w1Ca = static_cast<uint32_t>(static_cast<int32_t>(
        std::floor((2046000.0 / p.fSample) * 4294967296.0 + 0.5)));
    p.w2Code5x = static_cast<uint32_t>(static_cast<int32_t>(
        std::floor((5115000.0 / p.fSample) * 4294967296.0 + 0.5)));

    const uint32_t sh = static_cast<uint32_t>(
        std::ceil(std::log2(33831886887321.6 / p.fSample)) - 15.0);
    const uint32_t mult = static_cast<uint32_t>(static_cast<int32_t>(
        std::floor((p.fSample * 10000.0 * std::ldexp(1.0, static_cast<int>(sh) + 2)) / kGpsL1Hz +
                   0.5)));
    p.w3 = ((sh & 0xfu) << 8) | ((mult & 0xffffu) << 16);
    p.w4 = static_cast<uint32_t>(static_cast<int32_t>(std::floor(-p.scale * 250.0 + 0.5)));
    return p;
}

std::optional<TrackPacket> parseTrackPacket(const EcpuFrame& frame) {
    const size_t n = frame.words.size();
    if (n < 22) return {};
    TrackPacket out{};
    out.hsClk = frame.words[0];
    out.hasBits = ((frame.words[2] >> 28) & 1u) != 0;
    if (out.hasBits) {
        const uint32_t a = frame.words[n - 8];
        const uint32_t b = frame.words[n - 7] << 14;
        for (size_t i = 0; i < 32; ++i) out.bits[i] = static_cast<uint8_t>((a >> (31 - i)) & 1u);
        for (size_t i = 0; i < 18; ++i) out.bits[32 + i] = static_cast<uint8_t>((b >> (31 - i)) & 1u);
    }
    const uint32_t w3 = frame.words[3];
    out.badBits = static_cast<uint8_t>((w3 >> 24) & 0x7fu);
    std::array<double, 8> tap{};
    for (size_t i = 0; i < 4; ++i) {
        tap[2 * i] = tapValue(frame.words[10 + i] >> 16);
        tap[2 * i + 1] = tapValue(frame.words[10 + i] & 0xffffu);
    }
    const double early = tap[3] + tap[0] + tap[1];
    const double late = tap[5] + tap[4] + tap[7];
    const double total = early + late + tap[2];
    if (total > 0.0) out.codeDiscriminator = (early - late) / total;
    if ((w3 >> 31) && out.badBits < kBadBitsUnusable) {
        const double mag = std::max(1.0, static_cast<double>((w3 >> 8) & 0xffu));
        out.cn0DbHz = static_cast<float>(std::clamp(33.0 + 20.0 * std::log10(mag / 128.0), 10.0, 55.0));
    }
    return out;
}

std::string formatNmeaSentence(const std::string& body) {
    uint8_t sum = 0;
    for (char c : body) sum ^= static_cast<uint8_t>(c);
    char tail[8];
    std::snprintf(tail, sizeof(tail), "*%02X\r\n", sum);
    return "$" + body + tail;
}

Receiver::~Receiver() { stop(); }

void Receiver::rawLog(const char* dir, const uint8_t* data, size_t size) {
    if (!raw_) return;
    std::fprintf(raw_, "%.6f %s %zu", nowBoottimeNs() * 1e-9, dir, size);
    for (size_t i = 0; i < size; ++i) std::fprintf(raw_, " %02x", data[i]);
    std::fputc('\n', raw_);
}

int Receiver::sendEcpu(int fd, uint8_t channel, uint8_t command,
                       const uint32_t* words, size_t wordCount) {
    const auto pkt = encoder_.encode(channel, command, words, wordCount);
    rawLog("H>C", pkt.data(), pkt.size());
    const int err = writeAll(fd, pkt.data(), pkt.size());
    if (!err) usleep(500);
    return err;
}

void Receiver::loadSlot(int fd, uint8_t slot) {
    static constexpr uint32_t kCold[6] = {0x10000000, 0x079e0000, 0x0f00012b, 0x009b4991,
                                          0x96063ea9, 0x09050015};
    static constexpr uint32_t kDeep[6] = {0x20000000, 0x079e0000, 0x2b02014c, 0x00362c37,
                                          0x66063ea9, 0x09050015};
    sendEcpu(fd, 0x3f, 0x04, slot == kSlotDeep ? kDeep : kCold, 6);
}

void Receiver::pollStatus(int fd) {
    sendEcpu(fd, 0x00, 0x08, nullptr, 0);
    sendEcpu(fd, 0x38, 0x0f, nullptr, 0);
    sendEcpu(fd, 0x3e, 0x0a, nullptr, 0);
    sendEcpu(fd, 0x38, 0x21, nullptr, 0);
    sendEcpu(fd, 0x3e, 0x0d, nullptr, 0);
    const uint32_t c2b[2] = {0x44u, 0x10u};
    sendEcpu(fd, 0x3f, 0x2b, &c2b[0], 1);
    sendEcpu(fd, 0x3f, 0x2b, &c2b[1], 1);
}

int Receiver::initBaseband(int fd) {
    plan_ = computeFrequencyPlan();
    encoder_.reset();

    // Advance sequence bucket 0 past the ch=0x00 cmd=0x00 reset sent in enterEcpuMode.
    encoder_.encode(0x00, 0x00, nullptr, 0);

    const uint32_t v0 = 0u;
    sendEcpu(fd, 0x2f, 0xfe, &v0, 1);
    sendEcpu(fd, 0x2f, 0x3a, &v0, 1);
    sendEcpu(fd, 0x2f, 0xfb, &v0, 1);
    if (int err = sendEcpu(fd, 0x00, 0x0c, nullptr, 0)) return err;

    const uint32_t reg4[5] = {0x03177177u, plan_.reg1b0, 0x00000200u, plan_.reg1b0, 0x00000040u};
    if (int err = sendEcpu(fd, 0x00, 0x04, reg4, 5)) return err;

    const uint32_t reg8[1] = {0x98002044u};
    if (int err = sendEcpu(fd, 0x00, 0x08, reg8, 1)) return err;

    const uint32_t cmd2a[1] = {0x00000300u};
    if (int err = sendEcpu(fd, 0x3f, 0x2a, cmd2a, 1)) return err;

    const uint32_t cmd08[5] = {plan_.w0If, plan_.w1Ca, plan_.w2Code5x, plan_.w3, plan_.w4};
    if (int err = sendEcpu(fd, 0x3f, 0x08, cmd08, 5)) return err;

    static constexpr uint32_t kProf[16][5] = {
        {0x00000100, 0x01000e05, 0x02000e05, 0x01000f05, 0x02580050},
        {0x00000201, 0x02000e05, 0x03000e05, 0x02000f05, 0x02580050},
        {0x00000402, 0x03000e05, 0x04000e05, 0x03000f05, 0x02d00086},
        {0x00000503, 0x03000e05, 0x04000e05, 0x03000f05, 0x016b0046},
        {0x00000a04, 0x02000e05, 0x03000e05, 0x04000f05, 0x05a00118},
        {0x00001305, 0x03000e05, 0x04000e05, 0x03000f05, 0x02d00086},
        {0x00002806, 0x06000e05, 0x07000e05, 0x06000f05, 0x038c003a},
        {0x00005007, 0x06000e05, 0x07001b09, 0x07000f05, 0x027e000c},
        {0x80000100, 0x01000b04, 0x02000b04, 0x02000703, 0x02580050},
        {0x80000201, 0x02000b04, 0x03000b04, 0x03000703, 0x02580050},
        {0x80000402, 0x03000b04, 0x04000b04, 0x04000703, 0x02d00086},
        {0x80000503, 0x03000b04, 0x04000b04, 0x04000703, 0x016b0046},
        {0x80000a04, 0x04000b04, 0x05000b04, 0x05000703, 0x01680046},
        {0x80001305, 0x05000b04, 0x06000b04, 0x06000703, 0x01680043},
        {0x80002806, 0x06000b04, 0x07000b04, 0x07000703, 0x038c003a},
        {0x80005007, 0x06000b04, 0x07001608, 0x07000e05, 0x027e000c},
    };
    for (const auto& w : kProf)
        if (int err = sendEcpu(fd, 0x3f, 0x0e, w, 5)) return err;

    const uint32_t cmd38[4] = {0x00704051u, 0x00b04031u, 0x00a04041u, 0x00fa4021u};
    if (int err = sendEcpu(fd, 0x3f, 0x38, cmd38, 4)) return err;

    const uint32_t v0c = 0x0cu;
    for (uint8_t ch = 1; ch <= kNumChannels; ++ch) {
        sendEcpu(fd, ch, 0x01, &v0c, 1);
        sendEcpu(fd, ch, 0x20, &v0, 1);
        sendEcpu(fd, ch, 0x01, &v0, 1);
    }
    sendEcpu(fd, 0x21, 0x1c, &v0, 1);
    const uint32_t rfDef = 0x0d4e0930u;
    for (uint8_t r = 0x0e; r <= 0x13; ++r) sendEcpu(fd, 0x3e, r, r <= 0x11 ? &rfDef : &v0, 1);

    const uint32_t hb = 0x00ffff01u;
    if (int err = sendEcpu(fd, 0x3f, 0x02, &hb, 1)) return err;

    const uint32_t r0c[2] = {0x13002980u, 0x13003180u};
    sendEcpu(fd, 0x00, 0x0c, &r0c[0], 1);
    sendEcpu(fd, 0x00, 0x0c, &r0c[1], 1);
    pollStatus(fd);

    const uint32_t lna = 0x00001000u;
    if (int err = sendEcpu(fd, 0x3f, 0x32, &lna, 1)) return err;
    const uint32_t c26[4] = {0u, 0u, 0x04005000u, 0x000289b2u};
    sendEcpu(fd, 0x3f, 0x26, c26, 4);
    const uint32_t c01 = 0x00007530u;
    sendEcpu(fd, 0x3f, 0x01, &c01, 1);

    loadSlot(fd, kSlotCold);
    const uint32_t c3b[3] = {0x00080000u, 0x18000000u, 0x18000000u};
    sendEcpu(fd, 0x3f, 0x3b, c3b, 3);
    return 0;
    return 0;
}

void Receiver::startSearch(int fd, size_t idx, uint8_t prn, uint8_t slot, uint32_t carrier) {
    auto& ch = channels_[idx];
    ch.state = ChannelState::Searching;
    ch.prn = prn;
    ch.hasStage = false;
    ch.hasTrackSample = false;
    ch.cn0DbHz = 0.0f;
    ch.weakBlocks = 0;
    ch.lastActivityMs = lastHbMs_;
    ch.lnav.reset();
    ch.searchSlot = slot;
    ch.hasCarrier = false;
    ch.fineCarrier = 0;
    ch.bitEdgeMs = 0;
    ch.bestMag = 0;
    ch.dwells = 0;

    const uint8_t ecpuCh = static_cast<uint8_t>(0x21u + idx);
    const uint32_t w[2] = {
        carrier,
        ((uint32_t(slot) & 0xfu) << 28) | ((uint32_t(prn) & 0x3fu) << 16) | 0x33u,
    };
    sendEcpu(fd, ecpuCh, 0x03, w, 2);
}

void Receiver::startTrack(int fd, size_t idx) {
    auto& ch = channels_[idx];
    const uint8_t ecpuCh = static_cast<uint8_t>(0x21u + idx);
    static constexpr uint32_t kLoop[9] = {0x10c80004u, 0x0c4ccccdu, 0x016004e0u,
                                          0x00000081u, 0x017e1ba6u, 0x02193446u,
                                          0x03e907ffu, 0xf4acffeau, 0x0053c1c1u};
    const uint32_t zero = 0u;
    sendEcpu(fd, ecpuCh, 0x00, &zero, 1);
    const uint32_t c0b[2] = {0u, 0u};
    sendEcpu(fd, ecpuCh, 0x0b, c0b, 2);
    const uint32_t carrier =
        (ch.hasCarrier ? ch.carrier : plan_.w0If) -
        static_cast<uint32_t>(static_cast<int32_t>(std::lround(ch.fineCarrier * 0.001612)));
    const auto dCarrier = static_cast<int32_t>(carrier - 0x2a880000u);
    const auto codeNco = static_cast<uint32_t>(std::llround(276577239.74 - 0.003245958 * dCarrier));
    const uint32_t meas[10] = {(uint32_t(ch.prn) << 24) | 0x00620000u, 0x2cu, 0x04010000u,
                               0xa0005c02u, 0u, carrier, codeNco, 0x1cu, 0u, 0x05000700u};
    sendEcpu(fd, static_cast<uint8_t>(0x01u + idx), 0x00, meas, 10);
    sendEcpu(fd, ecpuCh, 0x0c, kLoop, 9);
    constexpr int64_t kCodePeriod = 1023 * 256;
    const double nominalNco = 1.023e6 * 5.0 * 4294967296.0 / plan_.fSample;
    int64_t code = std::llround(
        kCodePeriod * (ch.stageCode / 10000.0 - ch.bitEdgeMs * (codeNco / nominalNco - 1.0))) + 128;
    uint32_t startMs = ch.stageMs + ch.bitEdgeMs;
    if (code >= kCodePeriod) {
        code -= kCodePeriod;
        ++startMs;
    } else if (code < 0) {
        code += kCodePeriod;
        --startMs;
    }
    const uint32_t trig[2] = {startMs, (2u << 28) | static_cast<uint32_t>(code)};
    sendEcpu(fd, ecpuCh, 0x1d, trig, 2);

    ch.state = ChannelState::Tracking;
    ch.lastActivityMs = lastHbMs_;
    ch.weakBlocks = 0;
    ch.lostBlocks = 0;
    ch.codeLoop.reset();
    ch.hasTrackSample = false;
    ch.hasLatch = false;
    ch.txRate = 1.0;
    ch.lnav.reset();
    ch.trackCarrier = carrier;
    ch.trackStartGps = currentGpsSeconds();
    ch.clockSampled = false;
    sampleClock(ch);
}

void Receiver::stopChannel(int fd, size_t idx) {
    const uint8_t ecpuCh = static_cast<uint8_t>(0x21u + idx);
    const uint32_t zero = 0u;
    sendEcpu(fd, ecpuCh, 0x00, &zero, 1);
    if (channels_[idx].state == ChannelState::Searching) ++searchCount_;
    channels_[idx] = Channel{};
}

void Receiver::scheduleChannels(int fd) {
    auto prnActive = [&](uint8_t prn) {
        for (const auto& ch : channels_) {
            if (ch.state != ChannelState::Idle && ch.prn == prn) return true;
        }
        return false;
    };
    auto useDeepSlot = [&] {
        if (!deepSlotLoaded_) loadSlot(fd, kSlotDeep);
        deepSlotLoaded_ = true;
    };

    for (size_t i = 0; i < kNumChannels; ++i) {
        if (channels_[i].state != ChannelState::Idle) continue;
        bool started = false;
        for (const auto& t : searchPlan_) {
            if (prnActive(t.prn)) continue;
            const bool retry = searchAttempts_[t.prn]++ > 0;
            if (retry) useDeepSlot();
            startSearch(fd, i, t.prn, retry ? kSlotDeep : kSlotCold, searchCarrier(t.dopplerHz));
            started = true;
            break;
        }
        if (started) continue;
        for (uint8_t tries = 0; tries < 32; ++tries) {
            const uint8_t prn = nextSearchPrn_;
            nextSearchPrn_ = (nextSearchPrn_ % 32u) + 1u;
            if (prn == 1 && ++searchPasses_ == 2) useDeepSlot();
            if (!prnActive(prn)) {
                startSearch(fd, i, prn, searchPasses_ > 1 ? kSlotDeep : kSlotCold,
                            searchCarrier(0.0));
                break;
            }
        }
    }
}

uint32_t Receiver::searchCarrier(double dopplerHz) const {
    double clock;
    {
        std::lock_guard lock(assistMutex_);
        clock = clockHz_;
    }
    // High-side LO: a positive Doppler lowers the IF.
    return plan_.w0If +
           static_cast<uint32_t>(static_cast<int32_t>(std::lround(plan_.scale * (clock - dopplerHz))));
}

const navigation::Ephemeris* Receiver::orbitFor(int prn, double gpsSeconds,
                                                bool* fromEphemeris) const {
    if (const auto* e = navigation_.ephemeris(prn);
        e && std::abs(gpsSeconds - e->toe) < kEphemerisPlanAge) {
        *fromEphemeris = true;
        return e;
    }
    *fromEphemeris = false;
    const navigation::Ephemeris* best = nullptr;
    for (const auto& a : almanac_) {
        const double age = std::abs(gpsSeconds - a.toe);
        if (a.prn == prn && age < kAlmanacMaxAge && (!best || age < std::abs(gpsSeconds - best->toe)))
            best = &a;
    }
    return best;
}

void Receiver::updateSky() {
    std::lock_guard lock(assistMutex_);
    sky_.fill({});
    searchPlan_.clear();
    if (!hasRefPos_) return;
    const double now = currentGpsSeconds();
    for (int prn = 1; prn <= 32; ++prn) {
        bool fromEphemeris = false;
        const auto* orbit = orbitFor(prn, now, &fromEphemeris);
        if (!orbit || orbit->health != 0) continue;
        const auto look = navigation::lookAngles(*orbit, now, refPos_);
        if (!look) continue;
        auto& s = sky_[prn];
        s.valid = true;
        s.fromEphemeris = fromEphemeris;
        s.elevationDeg = static_cast<float>(look->elevation * 180.0 / kPi);
        s.azimuthDeg = static_cast<float>(look->azimuth * 180.0 / kPi);
        s.dopplerHz = -look->rangeRate / kL1Wavelength;
        if (look->elevation > 0.0)
            searchPlan_.push_back({static_cast<uint8_t>(prn), s.dopplerHz, look->elevation});
    }
    std::sort(searchPlan_.begin(), searchPlan_.end(),
              [](const SearchTarget& a, const SearchTarget& b) { return a.elevation > b.elevation; });
}

void Receiver::sampleClock(Channel& ch) {
    if (ch.clockSampled || ch.prn < 1 || ch.prn > 32) return;
    double dopplerHz = 0.0;
    {
        std::lock_guard lock(assistMutex_);
        if (!hasRefPos_ || refPosSigma_ > 50000.0) return;
        bool fromEphemeris = false;
        const auto* orbit = orbitFor(ch.prn, ch.trackStartGps, &fromEphemeris);
        if (!orbit) return;
        const auto look = navigation::lookAngles(*orbit, ch.trackStartGps, refPos_);
        if (!look) return;
        dopplerHz = -look->rangeRate / kL1Wavelength;
    }
    const auto offset = static_cast<int32_t>(ch.trackCarrier - plan_.w0If);
    updateClock(offset / plan_.scale + dopplerHz);
    ch.clockSampled = true;
}

void Receiver::updateClock(double sampleHz) {
    std::lock_guard lock(assistMutex_);
    if (!std::isfinite(sampleHz) || (clockSamples_ >= 3 && std::abs(sampleHz - clockHz_) > 1500.0))
        return;
    clockHz_ += (clockSamples_ < 2 ? 0.5 : 0.2) * (sampleHz - clockHz_);
    ++clockSamples_;
    assistDirty_ = true;
}

void Receiver::loadAssist() {
    if (assistLoaded_) return;
    assistLoaded_ = true;
    FILE* f = std::fopen(kAssistPath, "rbe");
    if (!f) return;
    AssistFileHeader hdr{};
    bool ok = std::fread(&hdr, sizeof(hdr), 1, f) == 1 && hdr.magic == kAssistMagic &&
              hdr.version == kAssistVersion && hdr.ephemerisCount <= 32 && hdr.almanacCount <= 32;
    std::vector<navigation::Ephemeris> eph(ok ? hdr.ephemerisCount : 0);
    std::vector<navigation::Ephemeris> alm(ok ? hdr.almanacCount : 0);
    ok = ok && std::fread(eph.data(), sizeof(navigation::Ephemeris), eph.size(), f) == eph.size() &&
         std::fread(alm.data(), sizeof(navigation::Ephemeris), alm.size(), f) == alm.size();
    std::fclose(f);
    if (!ok) return;
    savedEphemerides_ = std::move(eph);
    almanac_ = std::move(alm);
    if (std::isfinite(hdr.clockHz) && std::abs(hdr.clockHz) < 20000.0) clockHz_ = hdr.clockHz;
    if (hdr.hasRefPos && std::isfinite(hdr.refPos[0])) {
        refPos_ = {hdr.refPos[0], hdr.refPos[1], hdr.refPos[2]};
        refPosGps_ = hdr.refPosGps;
        refPosSigma_ = hdr.refPosSigma;
        hasRefPos_ = true;
    }
    if (hdr.hasIonosphere) {
        navigation::Ionosphere ion{};
        std::copy(std::begin(hdr.alpha), std::end(hdr.alpha), ion.alpha.begin());
        std::copy(std::begin(hdr.beta), std::end(hdr.beta), ion.beta.begin());
        savedIonosphere_ = ion;
        savedIonosphereTime_ = hdr.ionosphereTime;
    }
}

// Runs on the worker thread, or with no worker running.
void Receiver::saveAssist() {
    AssistFileHeader hdr{};
    hdr.magic = kAssistMagic;
    hdr.version = kAssistVersion;
    std::vector<navigation::Ephemeris> eph, alm;
    std::optional<navigation::Ionosphere> ion;
    {
        std::lock_guard lock(assistMutex_);
        loadAssist();
        eph = restored_ ? navigation_.ephemerides() : savedEphemerides_;
        ion = restored_ ? navigation_.storedIonosphere() : savedIonosphere_;
        hdr.ionosphereTime = restored_ ? navigation_.storedIonosphereTime() : savedIonosphereTime_;
        alm = almanac_;
        hdr.clockHz = clockHz_;
        hdr.hasRefPos = hasRefPos_;
        std::copy(refPos_.begin(), refPos_.end(), hdr.refPos);
        hdr.refPosGps = refPosGps_;
        hdr.refPosSigma = refPosSigma_;
        assistDirty_ = false;
    }
    if (ion) {
        hdr.hasIonosphere = 1;
        std::copy(ion->alpha.begin(), ion->alpha.end(), hdr.alpha);
        std::copy(ion->beta.begin(), ion->beta.end(), hdr.beta);
    }
    hdr.ephemerisCount = static_cast<uint32_t>(eph.size());
    hdr.almanacCount = static_cast<uint32_t>(alm.size());
    lastSaveMs_ = nowBoottimeNs() / 1000000LL;

    FILE* f = std::fopen(kAssistTmpPath, "wbe");
    if (!f) return;
    bool ok = std::fwrite(&hdr, sizeof(hdr), 1, f) == 1 &&
              std::fwrite(eph.data(), sizeof(navigation::Ephemeris), eph.size(), f) == eph.size() &&
              std::fwrite(alm.data(), sizeof(navigation::Ephemeris), alm.size(), f) == alm.size();
    ok = std::fflush(f) == 0 && fsync(fileno(f)) == 0 && ok;
    std::fclose(f);
    if (!ok || std::rename(kAssistTmpPath, kAssistPath) != 0) std::remove(kAssistTmpPath);
}

uint64_t Receiver::unwrapHsClk(uint32_t hsClk) {
    if (!hasHsClk_) {
        hasHsClk_ = true;
        hsClkFull_ = (1ULL << 32) | hsClk;
        return hsClkFull_;
    }
    const auto delta = static_cast<int32_t>(hsClk - static_cast<uint32_t>(hsClkFull_));
    const uint64_t full = hsClkFull_ + static_cast<int64_t>(delta);
    if (delta > 0) hsClkFull_ = full;
    return full;
}

double Receiver::currentGpsSeconds() const {
    double unixSec = 0.0;
    if (hasInjectedTime_) {
        unixSec = static_cast<double>(nowBoottimeNs() / 1000000LL + injectedOffsetMs_) * 1e-3;
    } else {
        unixSec = static_cast<double>(nowRealtimeMs()) * 1e-3;
    }
    return unixSec - kGpsEpochUnixSec + kGpsUtcLeapSec;
}

void Receiver::handleTrackPacket(int fd, size_t idx, const EcpuFrame& frame) {
    auto& ch = channels_[idx];
    if (ch.state != ChannelState::Tracking) return;
    auto pkt = parseTrackPacket(frame);
    if (!pkt) return;

    const uint64_t latch = unwrapHsClk(pkt->hsClk);
    long seconds = 1;
    if (ch.hasLatch) {
        const double dt = static_cast<double>(static_cast<int64_t>(latch - ch.lastLatch)) /
                          plan_.fSample;
        seconds = std::lround(dt);
        if (seconds < 1) return;
        if (seconds == 1 && std::abs(dt - 1.0) < 1e-4) ch.txRate = 1.0 / dt;
    }
    const bool contiguous = !ch.hasLatch || seconds == 1;
    ch.lastLatch = latch;
    ch.hasLatch = true;

    const double refGpsSec = currentGpsSeconds();
    auto push = [&](uint8_t bit) {
        if (auto sf = ch.lnav.pushBit(bit)) {
            const double tow = ch.lnav.currentTransmitSeconds();
            const double sent =
                tow + kSecondsPerWeek * std::round((refGpsSec - tow) / kSecondsPerWeek);
            if (navigation_.ingestSubframe(ch.prn, sf->data, sent) && ch.prn >= 1 &&
                ch.prn <= 32) {
                hasEphemeris_[ch.prn - 1] = true;
                std::lock_guard lock(assistMutex_);
                assistDirty_ = true;
            }
        }
    };
    for (long s = 1; s < seconds && s < 30; ++s)
        for (int i = 0; i < 50; ++i) push(0);
    for (int i = 0; i < 50; ++i) push(pkt->hasBits ? pkt->bits[i] : 0);

    if (pkt->cn0DbHz) ch.cn0DbHz = *pkt->cn0DbHz;
    ch.lastActivityMs = lastHbMs_;
    ch.lastRxTimeSec = static_cast<double>(latch) / plan_.fSample;
    ch.hasTrackSample = contiguous && ch.lnav.hasTowSync();

    const bool locked = pkt->badBits < kBadBitsUnusable;
    const uint32_t step = 0x02000000u |
                          (static_cast<uint32_t>(ch.codeLoop.update(pkt->codeDiscriminator,
                                                                    locked)) & 0xffffffu);
    sendEcpu(fd, static_cast<uint8_t>(0x21u + idx), 0x0a, &step, 1);
    ch.hasTrackSample = ch.hasTrackSample && locked;
    if (ch.lnav.hasTowSync())
        ch.lastTxSec = ch.lnav.currentTransmitSeconds() - kLatchBitSec +
                       ch.codeLoop.offsetChips() * kChipSec;

    ch.lostBlocks = locked ? 0 : ch.lostBlocks + 1;
    if (!locked) ch.cn0DbHz = 0.0f;
    if (ch.lostBlocks > kLostBlocksMax) {
        stopChannel(fd, idx);
        return;
    }

    if (ch.lnav.hasTowSync() || ch.cn0DbHz >= 20.0f) {
        ch.weakBlocks = 0;
    } else if (++ch.weakBlocks > 60) {
        stopChannel(fd, idx);
    }
}

void Receiver::trySolveAndReport() {
    std::vector<size_t> ready;
    double maxRxTime = 0.0;
    for (size_t i = 0; i < kNumChannels; ++i) {
        const auto& ch = channels_[i];
        if (ch.state != ChannelState::Tracking || !ch.hasTrackSample || !ch.lnav.hasTowSync())
            continue;
        if (ch.prn < 1 || ch.prn > 32 || !hasEphemeris_[ch.prn - 1]) continue;
        if (lastHbMs_ > ch.lastActivityMs + 1500u) continue;
        ready.push_back(i);
        maxRxTime = std::max(maxRxTime, ch.lastRxTimeSec);
    }

    std::vector<int> usedPrns;
    std::optional<Fix> solvedFix;
    if (ready.size() >= 3) {
        struct Propagated {
            int prn;
            double txSec;
            double sigma;
        };
        std::vector<Propagated> prop;
        prop.reserve(ready.size());
        double maxTx = 0.0;
        const double refGps = currentGpsSeconds();
        for (size_t idx : ready) {
            const auto& ch = channels_[idx];
            const double dt = maxRxTime - ch.lastRxTimeSec;
            double tx = ch.lastTxSec + dt * ch.txRate;
            tx += kSecondsPerWeek * std::round((refGps - tx) / kSecondsPerWeek);
            const double sigma =
                kRangeSigma * std::pow(10.0, std::max(0.0, 36.0 - ch.cn0DbHz) / 20.0);
            prop.push_back({ch.prn, tx, sigma});
            maxTx = std::max(maxTx, tx);
        }

        const double estRxGps = maxTx + 0.075;
        std::vector<navigation::Observation> obs;
        obs.reserve(prop.size());
        for (const auto& p : prop) {
            obs.push_back({p.prn, kSpeedOfLight * (estRxGps - p.txSec), p.sigma});
        }

        auto pos = navigation_.track(filter_, maxRxTime, estRxGps, obs);
        if (pos) {
            if (pos->altitudeMeters > -500.0 && pos->altitudeMeters < 20000.0 &&
                pos->residualRmsMeters < 500.0) {
                const double corrGps = estRxGps - pos->clockBiasMeters / kSpeedOfLight;
                const double unixSec = corrGps + kGpsEpochUnixSec - kGpsUtcLeapSec;
                for (const auto& p : prop) usedPrns.push_back(p.prn);
                solvedFix = Fix{
                    *pos,
                    corrGps,
                    static_cast<int64_t>(std::llround(unixSec * 1000.0)),
                    nowBoottimeNs(),
                    usedPrns,
                };
                ++fixCount_;
                {
                    std::lock_guard lock(assistMutex_);
                    refPos_ = pos->ecefMeters;
                    refPosGps_ = corrGps;
                    refPosSigma_ = std::max(10.0, pos->horizontalAccuracyMeters);
                    hasRefPos_ = true;
                }
                if (!sessionFixed_) {
                    sessionFixed_ = true;
                    nextSkyMs_ = 0;
                    for (auto& ch : channels_)
                        if (ch.state == ChannelState::Tracking) sampleClock(ch);
                }
            }
        }
    }

    ReceiverCallbacks cbs;
    {
        std::lock_guard lock(stateMutex_);
        cbs = callbacks_;
        size_t searching = 0, tracking = 0, ephCount = 0;
        for (const auto& ch : channels_) {
            if (ch.state == ChannelState::Searching) ++searching;
            else if (ch.state == ChannelState::Tracking) ++tracking;
        }
        for (bool e : hasEphemeris_)
            if (e) ++ephCount;
        double clockHz;
        size_t almCount;
        bool hasPos;
        {
            std::lock_guard assistLock(assistMutex_);
            clockHz = clockHz_;
            almCount = almanac_.size();
            hasPos = hasRefPos_;
        }
        std::ostringstream oss;
        oss << "BCM47511A0 ECPU active (ASIC 0x" << std::hex << asicId_ << std::dec
            << ", hb=" << heartbeatCount_ << ", searching=" << searching
            << ", tracking=" << tracking << ", eph=" << ephCount << ", fixes=" << fixCount_
            << ", searches=" << searchCount_ << ", peak=" << unsigned(bestMagSeen_) << "@PRN"
            << unsigned(bestMagPrn_) << ", candidates=" << candidates_ << ", snr="
            << bestSnr10_ / 10 << "." << bestSnr10_ % 10 << ", clk=" << std::lround(clockHz)
            << "Hz, alm=" << almCount << ", plan=" << searchPlan_.size()
            << ", pos=" << (hasPos ? "yes" : "no") << ")";
        statusSummary_ = oss.str();
    }

    if (solvedFix && cbs.onLocation) {
        const int64_t nowMs = nowBoottimeNs() / 1000000LL;
        if (lastFixReportMs_ == 0 || nowMs - lastFixReportMs_ >= minIntervalMs_.load()) {
            lastFixReportMs_ = nowMs;
            cbs.onLocation(*solvedFix);
        }
    }

    if (svStatusEnabled_.load() && cbs.onSvStatus) {
        std::vector<SvStatus> svs;
        std::array<bool, 33> listed{};
        for (const auto& ch : channels_) {
            if (ch.state != ChannelState::Tracking || ch.prn < 1 || ch.prn > 32) continue;
            const bool used = std::find(usedPrns.begin(), usedPrns.end(), ch.prn) != usedPrns.end();
            const auto& s = sky_[ch.prn];
            svs.push_back({ch.prn, ch.cn0DbHz, s.elevationDeg, s.azimuthDeg,
                           hasEphemeris_[ch.prn - 1], s.valid, used});
            listed[ch.prn] = true;
        }
        for (int prn = 1; prn <= 32; ++prn) {
            const auto& s = sky_[prn];
            if (listed[prn] || !s.valid || s.elevationDeg <= 0.0f) continue;
            svs.push_back({prn, 0.0f, s.elevationDeg, s.azimuthDeg, s.fromEphemeris, true, false});
        }
        cbs.onSvStatus(svs);
    }

    if (nmeaEnabled_.load() && cbs.onNmea && solvedFix) {
        const time_t sec = static_cast<time_t>(solvedFix->unixTimeMs / 1000);
        tm utc{};
        gmtime_r(&sec, &utc);
        char gga[128];
        std::snprintf(gga, sizeof(gga), "GPGGA,%02d%02d%02d.00,%s,%s,1,%02u,1.5,%.1f,M,0.0,M,,",
                      utc.tm_hour, utc.tm_min, utc.tm_sec,
                      formatDegMin(solvedFix->position.latitudeDegrees, true).c_str(),
                      formatDegMin(solvedFix->position.longitudeDegrees, false).c_str(),
                      solvedFix->position.satellites, solvedFix->position.altitudeMeters);
        cbs.onNmea(solvedFix->unixTimeMs, formatNmeaSentence(gga));

        char rmc[128];
        std::snprintf(rmc, sizeof(rmc), "GPRMC,%02d%02d%02d.00,A,%s,%s,0.0,0.0,%02d%02d%02d,,,A",
                      utc.tm_hour, utc.tm_min, utc.tm_sec,
                      formatDegMin(solvedFix->position.latitudeDegrees, true).c_str(),
                      formatDegMin(solvedFix->position.longitudeDegrees, false).c_str(),
                      utc.tm_mday, utc.tm_mon + 1, utc.tm_year % 100);
        cbs.onNmea(solvedFix->unixTimeMs, formatNmeaSentence(rmc));
    }
}

void Receiver::handleHeartbeat(int fd, const EcpuFrame& frame) {
    if (frame.words.size() < 2) return;
    unwrapHsClk(frame.words[0]);
    lastHbMs_ = frame.words[1];
    ++heartbeatCount_;
    pollStatus(fd);

    for (size_t i = 0; i < kNumChannels; ++i) {
        auto& ch = channels_[i];
        if (ch.state == ChannelState::Searching && lastHbMs_ > ch.lastActivityMs + 30000u) {
            stopChannel(fd, i);
        } else if (ch.state == ChannelState::Tracking && lastHbMs_ > ch.lastActivityMs + 3000u) {
            stopChannel(fd, i);
        }
    }
    if (lastHbMs_ >= nextSkyMs_) {
        updateSky();
        nextSkyMs_ = lastHbMs_ + 10000u;
    }
    scheduleChannels(fd);
    trySolveAndReport();

    bool dirty;
    {
        std::lock_guard lock(assistMutex_);
        dirty = assistDirty_;
    }
    if (dirty && nowBoottimeNs() / 1000000LL - lastSaveMs_ > 30000) saveAssist();
}

void Receiver::handleFrame(int fd, const EcpuFrame& frame) {
    if (frame.channel == 0x3f && frame.type == 0x0b) {
        handleHeartbeat(fd, frame);
        return;
    }

    if (frame.channel >= 0x01 && frame.channel < 0x01 + kNumChannels) {
        auto& lo = channels_[frame.channel - 0x01u];
        if (frame.type == 0x0d && frame.words.size() >= 9 && lo.state == ChannelState::Searching) {
            lo.carrier = frame.words[0];
            lo.hasCarrier = true;
        }
        return;
    }
    if (frame.channel < 0x21 || frame.channel >= 0x21 + kNumChannels) return;
    const size_t idx = frame.channel - 0x21u;
    auto& ch = channels_[idx];
    if (frame.type == 0x0e) {
        handleTrackPacket(fd, idx, frame);
    } else if (frame.type == 0x1e) {
        handleSearchReport(fd, idx, frame);
    } else if (frame.type == 0x21 && frame.words.size() >= 4 && ch.state == ChannelState::Searching) {
        const double pk = frame.words[0] & 0xffffu;
        const double mean = frame.words[2] / 480.0;
        const double var = frame.words[3] / 480.0 - mean * mean;
        const double snr = var > 1.0 ? (pk - mean) / std::sqrt(var) : 0.0;
        const auto snr10 = static_cast<uint32_t>(std::max(0.0, snr * 10.0));
        if (snr10 > bestSnr10_) bestSnr10_ = snr10;
        ++candidates_;
    } else if (frame.type == 0x06 && frame.words.size() == 3 &&
               ch.state == ChannelState::Searching) {
        ch.stageMs = frame.words[2];
        ch.stageCode = static_cast<uint16_t>(frame.words[1] & 0xffffu);
        ch.hasStage = true;
        ch.lastActivityMs = lastHbMs_;
    } else if (frame.type == 0x02 && frame.words.size() == 20 &&
               ch.state == ChannelState::Searching) {
        ch.bitEdgeMs = static_cast<uint8_t>(
            std::max_element(frame.words.begin(), frame.words.end()) - frame.words.begin());
    } else if (frame.type == 0x05 && frame.words.size() == 4 &&
               ch.state == ChannelState::Searching) {
        ch.fineCarrier = static_cast<int32_t>(frame.words[0]);
    } else if (frame.type == 0xff && !frame.words.empty()) {
        const uint8_t code = static_cast<uint8_t>(frame.words[0] & 0xffu);
        if (ch.state == ChannelState::Searching && code == 0x0b && ch.hasStage) {
            ++candidates_;
            startTrack(fd, idx);
        } else if (ch.state == ChannelState::Searching &&
                   (code == 0x04 || code == 0x0a || code == 0x0b)) {
            stopChannel(fd, idx);
            scheduleChannels(fd);
        }
    }
}

void Receiver::handleSearchReport(int, size_t idx, const EcpuFrame& frame) {
    auto& ch = channels_[idx];
    if (ch.state != ChannelState::Searching || frame.words.size() < 3) return;
    const uint8_t mag = static_cast<uint8_t>(frame.words[0] & 0xffu);
    ch.lastActivityMs = lastHbMs_;
    ++ch.dwells;
    if (mag > ch.bestMag) {
        ch.bestMag = mag;
        ch.bestCodePhase = frame.words[2];
    }
    if (mag > bestMagSeen_) {
        bestMagSeen_ = mag;
        bestMagPrn_ = ch.prn;
    }
    if (mag >= kDetectMag) ch.cn0DbHz = static_cast<float>(mag);
}

void Receiver::runLoop() {
    uint8_t buf[1024];
    while (running_.load()) {
        pollfd pfds[2] = {
            {gnssFd_, POLLIN, 0},
            {wakePipe_[0], POLLIN, 0},
        };
        const int r = poll(pfds, 2, 250);
        if (r < 0 && errno == EINTR) continue;
        if (r < 0) break;
        if (pfds[1].revents & POLLIN) break;
        if (pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) break;
        if (pfds[0].revents & POLLIN) {
            const ssize_t n = read(gnssFd_, buf, sizeof(buf));
            if (n <= 0) {
                if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
                break;
            }
            rawLog("C>H", buf, static_cast<size_t>(n));
            for (ssize_t i = 0; i < n; ++i) {
                if (auto frame = decoder_.consume(buf[i])) handleFrame(gnssFd_, *frame);
            }
        }
    }
}

int Receiver::start(ReceiverCallbacks callbacks) {
    std::lock_guard life(lifecycleMutex_);
    stopLocked();
    {
        std::lock_guard lock(assistMutex_);
        loadAssist();
        if (!restored_) {
            navigation_.restore(savedEphemerides_, savedIonosphere_, savedIonosphereTime_);
            const double now = currentGpsSeconds();
            for (const auto& e : savedEphemerides_)
                if (e.prn >= 1 && e.prn <= 32 && std::abs(now - e.toe) < 7200.0)
                    hasEphemeris_[e.prn - 1] = true;
            savedEphemerides_.clear();
            restored_ = true;
        }
        clockSamples_ = 0;
    }

    int fd = open("/dev/gnss0", O_RDWR | O_CLOEXEC | O_NONBLOCK);
    if (fd < 0) {
        const int err = -errno;
        std::lock_guard lock(stateMutex_);
        statusSummary_ = std::string("open(/dev/gnss0) failed: ") + strerror(-err);
        return err;
    }

    if (access("/data/vendor/gnss/rawlog.enable", F_OK) == 0) {
        char path[64];
        std::snprintf(path, sizeof(path), "/data/vendor/gnss/raw-%lld.log",
                      static_cast<long long>(nowRealtimeMs() / 1000));
        raw_ = std::fopen(path, "we");
    }

    Identity id;
    int err = identify(fd, id);
    if (err == 0) {
        if (id.vendor != "BROADCOM" || id.product != "47511A0") {
            close(fd);
            std::lock_guard lock(stateMutex_);
            statusSummary_ = "Unsupported GNSS receiver: " + id.vendor + " " + id.product;
            return -ENODEV;
        }
        err = enterEcpuMode(fd, asicId_);
    } else if (err == -EALREADY) {
        asicId_ = 0x2016f1f1u;
        err = 0;
    }

    if (err != 0) {
        close(fd);
        std::lock_guard lock(stateMutex_);
        statusSummary_ = std::string("ECPU startup failed: ") + strerror(-err);
        return err;
    }

    if ((err = initBaseband(fd)) != 0) {
        close(fd);
        std::lock_guard lock(stateMutex_);
        statusSummary_ = std::string("Baseband init failed: ") + strerror(-err);
        return err;
    }

    if (pipe2(wakePipe_, O_CLOEXEC | O_NONBLOCK) != 0) {
        err = -errno;
        close(fd);
        return err;
    }

    {
        std::lock_guard lock(stateMutex_);
        callbacks_ = std::move(callbacks);
        gnssFd_ = fd;
        heartbeatCount_ = 0;
        lastHbMs_ = 0;
        hasHsClk_ = false;
        hsClkFull_ = 0;
        lastFixReportMs_ = 0;
        for (auto& ch : channels_) ch = Channel{};
        searchAttempts_.fill(0);
        searchPlan_.clear();
        sky_.fill({});
        nextSkyMs_ = 0;
        deepSlotLoaded_ = false;
        sessionFixed_ = false;
        nextSearchPrn_ = 1;
        searchPasses_ = 0;
        searchCount_ = 0;
        bestMagSeen_ = 0;
        bestMagPrn_ = 0;
        candidates_ = 0;
        bestSnr10_ = 0;
        std::ostringstream oss;
        oss << "BCM47511A0 ECPU started (ASIC 0x" << std::hex << asicId_ << std::dec << ")";
        statusSummary_ = oss.str();
    }

    running_.store(true);
    worker_ = std::thread(&Receiver::runLoop, this);
    return 0;
}

void Receiver::stop() {
    std::lock_guard life(lifecycleMutex_);
    stopLocked();
}

void Receiver::stopLocked() {
    const bool wasRunning = worker_.joinable();
    running_.store(false);
    if (wakePipe_[1] >= 0) {
        const uint8_t b = 1;
        (void)write(wakePipe_[1], &b, 1);
    }
    if (worker_.joinable()) worker_.join();

    if (gnssFd_ >= 0) {
        for (size_t i = 0; i < kNumChannels; ++i) {
            if (channels_[i].state != ChannelState::Idle) stopChannel(gnssFd_, i);
        }
        close(gnssFd_);
        gnssFd_ = -1;
    }
    if (raw_) {
        std::fclose(raw_);
        raw_ = nullptr;
    }
    for (int& p : wakePipe_) {
        if (p >= 0) {
            close(p);
            p = -1;
        }
    }
    if (wasRunning) saveAssist();
    std::lock_guard lock(stateMutex_);
    statusSummary_ = "Stopped";
}

void Receiver::injectTime(int64_t unixTimeMs, int64_t elapsedRealtimeMs) {
    std::lock_guard lock(stateMutex_);
    injectedOffsetMs_ = unixTimeMs - elapsedRealtimeMs;
    hasInjectedTime_ = true;
}

void Receiver::injectLocation(double latitudeDegrees, double longitudeDegrees,
                              double altitudeMeters, double accuracyMeters, int64_t unixTimeMs) {
    if (!std::isfinite(latitudeDegrees) || !std::isfinite(longitudeDegrees) ||
        !(accuracyMeters > 0.0) || accuracyMeters > 100000.0)
        return;
    const double gps = unixTimeMs * 1e-3 - kGpsEpochUnixSec + kGpsUtcLeapSec;
    std::lock_guard lock(assistMutex_);
    loadAssist();
    if (hasRefPos_ && refPosSigma_ <= accuracyMeters && gps - refPosGps_ < 600.0) return;
    refPos_ = navigation::geodeticToEcef(latitudeDegrees, longitudeDegrees,
                                        std::isfinite(altitudeMeters) ? altitudeMeters : 0.0);
    refPosGps_ = gps;
    refPosSigma_ = accuracyMeters;
    hasRefPos_ = true;
    assistDirty_ = true;
}

bool Receiver::injectAlmanac(const std::vector<uint8_t>& data) {
    auto records = navigation::parseSemAlmanac(
        std::string_view(reinterpret_cast<const char*>(data.data()), data.size()),
        currentGpsSeconds());
    if (records.size() < 24) return false;
    std::lock_guard life(lifecycleMutex_);
    {
        std::lock_guard lock(assistMutex_);
        loadAssist();
        almanac_ = std::move(records);
        assistDirty_ = true;
    }
    if (!running_.load()) saveAssist();
    return true;
}

bool Receiver::needsAlmanac() {
    std::lock_guard lock(assistMutex_);
    loadAssist();
    double newest = 0.0;
    for (const auto& a : almanac_) newest = std::max(newest, a.toe);
    return almanac_.size() < 24 || currentGpsSeconds() - newest > 3 * 86400.0;
}

bool Receiver::needsLocation() {
    std::lock_guard lock(assistMutex_);
    loadAssist();
    return !hasRefPos_ || currentGpsSeconds() - refPosGps_ > 3600.0;
}

void Receiver::deleteAidingData(bool ephemeris, bool almanac, bool position) {
    std::lock_guard life(lifecycleMutex_);
    {
        std::lock_guard lock(assistMutex_);
        loadAssist();
        if (ephemeris) {
            navigation_ = navigation::GpsNavigation{};
            hasEphemeris_.fill(false);
            savedEphemerides_.clear();
            savedIonosphere_.reset();
        }
        if (almanac) almanac_.clear();
        if (position) hasRefPos_ = false;
        assistDirty_ = true;
    }
    if (!running_.load()) saveAssist();
}

void Receiver::setSvStatusEnabled(bool enabled) { svStatusEnabled_.store(enabled); }
void Receiver::setNmeaEnabled(bool enabled) { nmeaEnabled_.store(enabled); }
void Receiver::setMinIntervalMs(int32_t intervalMs) {
    minIntervalMs_.store(std::max<int32_t>(1000, intervalMs));
}

std::string Receiver::dumpStatus() const {
    std::lock_guard lock(stateMutex_);
    return statusSummary_;
}

}  // namespace bcm47511
