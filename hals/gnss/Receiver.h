// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "CodeLoop.h"
#include "Ecpu.h"
#include "LnavAssembler.h"
#include "navigation/Lnav.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace bcm47511 {

struct FrequencyPlan {
    double fLo;
    double fSample;
    double scale;
    double fIf;
    uint32_t reg1b0;
    uint32_t w0If;
    uint32_t w1Ca;
    uint32_t w2Code5x;
    uint32_t w3;
    uint32_t w4;
};

struct TrackPacket {
    uint32_t hsClk;
    bool hasBits;
    std::array<uint8_t, 50> bits;
    std::optional<float> cn0DbHz;
    uint8_t badBits = 0;
    double codeDiscriminator = 0.0;
};

struct SvStatus {
    int prn;
    float cn0DbHz;
    float elevationDeg;
    float azimuthDeg;
    bool hasEphemeris;
    bool hasAlmanac;
    bool usedInFix;
};

struct Fix {
    navigation::Position position;
    double gpsSeconds;
    int64_t unixTimeMs;
    int64_t elapsedRealtimeNs;
    std::vector<int> usedPrns;
};

struct ReceiverCallbacks {
    std::function<void(const Fix&)> onLocation;
    std::function<void(const std::vector<SvStatus>&)> onSvStatus;
    std::function<void(int64_t, const std::string&)> onNmea;
};

FrequencyPlan computeFrequencyPlan();
std::optional<TrackPacket> parseTrackPacket(const EcpuFrame& frame);
std::string formatNmeaSentence(const std::string& body);

class Receiver {
   public:
    Receiver() = default;
    ~Receiver();

    int start(ReceiverCallbacks callbacks);
    void stop();
    void injectTime(int64_t unixTimeMs, int64_t elapsedRealtimeMs);
    void injectLocation(double latitudeDegrees, double longitudeDegrees, double altitudeMeters,
                        double accuracyMeters, int64_t unixTimeMs);
    bool injectAlmanac(const std::vector<uint8_t>& data);
    bool needsAlmanac();
    bool needsLocation();
    void deleteAidingData(bool ephemeris, bool almanac, bool position);
    void setSvStatusEnabled(bool enabled);
    void setNmeaEnabled(bool enabled);
    void setMinIntervalMs(int32_t intervalMs);
    std::string dumpStatus() const;

   private:
    static constexpr size_t kNumChannels = 18;

    enum class ChannelState { Idle, Searching, Tracking };

    struct Channel {
        ChannelState state = ChannelState::Idle;
        uint8_t prn = 0;
        uint32_t stageMs = 0;
        uint16_t stageCode = 0;
        bool hasStage = false;
        uint32_t carrier = 0;
        bool hasCarrier = false;
        int32_t fineCarrier = 0;
        uint8_t bitEdgeMs = 0;
        uint64_t lastLatch = 0;
        bool hasLatch = false;
        double txRate = 1.0;
        float cn0DbHz = 0.0f;
        uint32_t lastActivityMs = 0;
        uint32_t weakBlocks = 0;
        uint32_t lostBlocks = 0;
        CodeLoop codeLoop;
        double lastRxTimeSec = 0.0;
        double lastTxSec = 0.0;
        bool hasTrackSample = false;
        uint8_t searchSlot = 0;
        uint8_t bestMag = 0;
        uint8_t dwells = 0;
        uint32_t bestCodePhase = 0;
        uint32_t trackCarrier = 0;
        double trackStartGps = 0.0;
        bool clockSampled = false;
        LnavAssembler lnav;
    };

    struct SearchTarget {
        uint8_t prn;
        double dopplerHz;
        double elevation;
    };

    struct SkyEntry {
        bool valid = false;
        bool fromEphemeris = false;
        float elevationDeg = 0.0f;
        float azimuthDeg = 0.0f;
        double dopplerHz = 0.0;
    };

    static constexpr uint8_t kSlotCold = 1;
    static constexpr uint8_t kSlotDeep = 2;
    static constexpr uint8_t kDetectMag = 12;

    int sendEcpu(int fd, uint8_t channel, uint8_t command,
                 const uint32_t* words, size_t wordCount);
    int initBaseband(int fd);
    void loadSlot(int fd, uint8_t slot);
    void pollStatus(int fd);
    void handleSearchReport(int fd, size_t idx, const EcpuFrame& frame);
    void rawLog(const char* dir, const uint8_t* data, size_t size);
    void startSearch(int fd, size_t idx, uint8_t prn, uint8_t slot, uint32_t carrier);
    uint32_t searchCarrier(double dopplerHz) const;
    const navigation::Ephemeris* orbitFor(int prn, double gpsSeconds, bool* fromEphemeris) const;
    void updateSky();
    void sampleClock(Channel& ch);
    void updateClock(double sampleHz);
    void loadAssist();
    void saveAssist();
    void startTrack(int fd, size_t idx);
    void stopChannel(int fd, size_t idx);
    void scheduleChannels(int fd);
    void handleFrame(int fd, const EcpuFrame& frame);
    void handleHeartbeat(int fd, const EcpuFrame& frame);
    void handleTrackPacket(int fd, size_t idx, const EcpuFrame& frame);
    void trySolveAndReport();
    uint64_t unwrapHsClk(uint32_t hsClk);
    double currentGpsSeconds() const;
    void runLoop();
    void stopLocked();

    FrequencyPlan plan_{};
    EcpuEncoder encoder_;
    EcpuDecoder decoder_;

    mutable std::mutex stateMutex_;
    ReceiverCallbacks callbacks_;
    navigation::GpsNavigation navigation_;
    navigation::PositionFilter filter_;
    std::array<bool, 32> hasEphemeris_{};
    std::array<Channel, kNumChannels> channels_{};

    int gnssFd_ = -1;
    int wakePipe_[2] = {-1, -1};
    std::atomic<bool> running_{false};
    std::atomic<bool> svStatusEnabled_{false};
    std::atomic<bool> nmeaEnabled_{false};
    std::atomic<int32_t> minIntervalMs_{1000};
    std::thread worker_;

    uint32_t asicId_ = 0;
    uint32_t lastHbMs_ = 0;
    uint64_t heartbeatCount_ = 0;
    uint64_t fixCount_ = 0;
    uint64_t hsClkFull_ = 0;
    bool hasHsClk_ = false;
    uint8_t nextSearchPrn_ = 1;
    uint32_t searchPasses_ = 0;
    uint64_t searchCount_ = 0;
    uint8_t bestMagSeen_ = 0;
    uint8_t bestMagPrn_ = 0;
    std::array<uint8_t, 33> searchAttempts_{};
    std::vector<SearchTarget> searchPlan_;
    std::array<SkyEntry, 33> sky_{};
    uint32_t nextSkyMs_ = 0;
    bool deepSlotLoaded_ = false;
    bool sessionFixed_ = false;
    bool assistDirty_ = false;
    int64_t lastSaveMs_ = 0;

    // Shared with binder threads.
    mutable std::mutex assistMutex_;
    std::mutex lifecycleMutex_;
    bool assistLoaded_ = false;
    bool restored_ = false;
    std::vector<navigation::Ephemeris> almanac_;
    std::vector<navigation::Ephemeris> savedEphemerides_;
    std::optional<navigation::Ionosphere> savedIonosphere_;
    double savedIonosphereTime_ = 0.0;
    std::array<double, 3> refPos_{};
    double refPosGps_ = 0.0;
    double refPosSigma_ = 0.0;
    bool hasRefPos_ = false;
    double clockHz_ = -3520.0;  // crystal offset seen in the 2026-12-24 capture
    unsigned clockSamples_ = 0;
    uint32_t candidates_ = 0;
    uint32_t bestSnr10_ = 0;
    FILE* raw_ = nullptr;
    bool hasInjectedTime_ = false;
    int64_t injectedOffsetMs_ = 0;
    int64_t lastFixReportMs_ = 0;
    std::string statusSummary_ = "Idle";
};

}  // namespace bcm47511
