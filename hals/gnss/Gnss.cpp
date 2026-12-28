// SPDX-License-Identifier: Apache-2.0
#define LOG_TAG "GnssN80xx"

#include "Receiver.h"

#include <aidl/android/hardware/gnss/BnGnss.h>
#include <aidl/android/hardware/gnss/BnGnssConfiguration.h>
#include <aidl/android/hardware/gnss/BnGnssDebug.h>
#include <aidl/android/hardware/gnss/BnGnssMeasurementInterface.h>
#include <aidl/android/hardware/gnss/BnGnssPowerIndication.h>
#include <aidl/android/hardware/gnss/BnGnssPsds.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <log/log.h>

#include <algorithm>
#include <cstring>
#include <mutex>

namespace aidl::android::hardware::gnss {
namespace {

using Status = ndk::ScopedAStatus;
using ndk::SharedRefBase;

Status unsupported() { return Status::fromExceptionCode(EX_UNSUPPORTED_OPERATION); }

Status invalidArgument() { return Status::fromServiceSpecificError(IGnss::ERROR_INVALID_ARGUMENT); }

class Configuration final : public BnGnssConfiguration {
    Status setSuplVersion(int32_t) override { return unsupported(); }
    Status setSuplMode(int32_t) override { return unsupported(); }
    Status setLppProfile(int32_t) override { return unsupported(); }
    Status setGlonassPositioningProtocol(int32_t) override { return unsupported(); }
    Status setEmergencySuplPdn(bool) override { return unsupported(); }
    Status setEsExtensionSec(int32_t) override { return unsupported(); }
    Status setBlocklist(const std::vector<BlocklistedSource>& sources) override {
        return sources.empty() ? Status::ok() : unsupported();
    }
};

class Measurements final : public BnGnssMeasurementInterface {
    Status setCallback(const std::shared_ptr<IGnssMeasurementCallback>&, bool, bool) override {
        return unsupported();
    }
    Status setCallbackWithOptions(const std::shared_ptr<IGnssMeasurementCallback>&,
                                  const Options&) override {
        return unsupported();
    }
    Status close() override { return Status::ok(); }
};

class Power final : public BnGnssPowerIndication {
    Status setCallback(const std::shared_ptr<IGnssPowerIndicationCallback>& cb) override {
        return cb ? cb->setCapabilitiesCb(0) : invalidArgument();
    }
    Status requestGnssPowerStats() override { return unsupported(); }
};

class Debug final : public BnGnssDebug {
    Status getDebugData(DebugData*) override {
        return Status::fromServiceSpecificErrorWithMessage(IGnss::ERROR_GENERIC,
                                                           "Debug snapshot unavailable");
    }
};

class Psds final : public BnGnssPsds {
   public:
    explicit Psds(bcm47511::Receiver& receiver) : receiver_(receiver) {}

    Status injectPsdsData(PsdsType type, const std::vector<uint8_t>& data) override {
        if (type != PsdsType::LONG_TERM || !receiver_.injectAlmanac(data)) {
            ALOGW("Rejected PSDS type %d (%zu bytes)", static_cast<int>(type), data.size());
            return invalidArgument();
        }
        ALOGI("Almanac injected (%zu bytes)", data.size());
        return Status::ok();
    }

    Status setCallback(const std::shared_ptr<IGnssPsdsCallback>& cb) override {
        if (!cb) return invalidArgument();
        {
            std::lock_guard lock(mutex_);
            callback_ = cb;
        }
        requestIfStale();
        return Status::ok();
    }

    void requestIfStale() {
        std::shared_ptr<IGnssPsdsCallback> cb;
        {
            std::lock_guard lock(mutex_);
            cb = callback_;
        }
        if (cb && receiver_.needsAlmanac()) cb->downloadRequestCb(PsdsType::LONG_TERM);
    }

   private:
    bcm47511::Receiver& receiver_;
    std::mutex mutex_;
    std::shared_ptr<IGnssPsdsCallback> callback_;
};

class Gnss final : public BnGnss {
    std::mutex mutex_;
    std::shared_ptr<IGnssCallback> callback_;
    bcm47511::Receiver receiver_;
    std::shared_ptr<Psds> psds_ = SharedRefBase::make<Psds>(receiver_);

    std::shared_ptr<IGnssCallback> getCallback() {
        std::lock_guard lock(mutex_);
        return callback_;
    }

    binder_status_t dump(int fd, const char**, uint32_t) override {
        const auto status = receiver_.dumpStatus();
        return dprintf(fd, "%s\n", status.c_str()) < 0 ? STATUS_FAILED_TRANSACTION : STATUS_OK;
    }

    Status setCallback(const std::shared_ptr<IGnssCallback>& cb) override {
        if (!cb) return invalidArgument();
        {
            std::lock_guard lock(mutex_);
            callback_ = cb;
        }
        auto result = cb->gnssSetCapabilitiesCb(IGnssCallback::CAPABILITY_SCHEDULING |
                                                IGnssCallback::CAPABILITY_ON_DEMAND_TIME);
        if (result.isOk()) {
            IGnssCallback::GnssSystemInfo info;
            info.name = "Broadcom BCM47511A0";
            info.yearOfHw = 2012;
            result = cb->gnssSetSystemInfoCb(info);
        }
        if (!result.isOk()) {
            std::lock_guard lock(mutex_);
            if (callback_ == cb) callback_.reset();
        }
        return result;
    }

    Status start() override {
        auto cb = getCallback();
        if (!cb) return Status::fromServiceSpecificError(ERROR_GENERIC);

        bcm47511::ReceiverCallbacks cbs;
        cbs.onLocation = [this](const bcm47511::Fix& fix) {
            auto current = getCallback();
            if (!current) return;
            GnssLocation loc{};
            loc.gnssLocationFlags = GnssLocation::HAS_LAT_LONG | GnssLocation::HAS_ALTITUDE |
                                    GnssLocation::HAS_HORIZONTAL_ACCURACY |
                                    GnssLocation::HAS_VERTICAL_ACCURACY;
            loc.latitudeDegrees = fix.position.latitudeDegrees;
            loc.longitudeDegrees = fix.position.longitudeDegrees;
            loc.altitudeMeters = fix.position.altitudeMeters;
            loc.horizontalAccuracyMeters = fix.position.horizontalAccuracyMeters;
            loc.verticalAccuracyMeters = fix.position.verticalAccuracyMeters;
            loc.timestampMillis = fix.unixTimeMs;
            loc.elapsedRealtime.flags =
                ElapsedRealtime::HAS_TIMESTAMP_NS | ElapsedRealtime::HAS_TIME_UNCERTAINTY_NS;
            loc.elapsedRealtime.timestampNs = fix.elapsedRealtimeNs;
            loc.elapsedRealtime.timeUncertaintyNs = 10000000.0;
            current->gnssLocationCb(loc);
        };
        cbs.onSvStatus = [this](const std::vector<bcm47511::SvStatus>& svs) {
            auto current = getCallback();
            if (!current) return;
            std::vector<IGnssCallback::GnssSvInfo> list;
            list.reserve(svs.size());
            for (const auto& s : svs) {
                IGnssCallback::GnssSvInfo info{};
                info.svid = s.prn;
                info.constellation = GnssConstellationType::GPS;
                info.cN0Dbhz = s.cn0DbHz;
                info.basebandCN0DbHz = s.cn0DbHz;
                info.elevationDegrees = s.elevationDeg;
                info.azimuthDegrees = s.azimuthDeg;
                info.carrierFrequencyHz = 1575420000L;
                info.svFlag = static_cast<int32_t>(IGnssCallback::GnssSvFlags::HAS_CARRIER_FREQUENCY);
                if (s.hasEphemeris)
                    info.svFlag |= static_cast<int32_t>(IGnssCallback::GnssSvFlags::HAS_EPHEMERIS_DATA);
                if (s.hasAlmanac)
                    info.svFlag |= static_cast<int32_t>(IGnssCallback::GnssSvFlags::HAS_ALMANAC_DATA);
                if (s.usedInFix)
                    info.svFlag |= static_cast<int32_t>(IGnssCallback::GnssSvFlags::USED_IN_FIX);
                list.push_back(std::move(info));
            }
            current->gnssSvStatusCb(list);
        };
        cbs.onNmea = [this](int64_t timestampMs, const std::string& sentence) {
            auto current = getCallback();
            if (current) current->gnssNmeaCb(timestampMs, sentence);
        };

        if (receiver_.needsLocation()) cb->gnssRequestLocationCb(true, false);
        psds_->requestIfStale();

        const int err = receiver_.start(std::move(cbs));
        if (err) {
            const auto msg = receiver_.dumpStatus();
            ALOGE("%s", msg.c_str());
            return Status::fromServiceSpecificErrorWithMessage(ERROR_GENERIC, msg.c_str());
        }
        ALOGI("%s", receiver_.dumpStatus().c_str());
        cb->gnssStatusCb(IGnssCallback::GnssStatusValue::ENGINE_ON);
        cb->gnssStatusCb(IGnssCallback::GnssStatusValue::SESSION_BEGIN);
        return Status::ok();
    }

    Status stop() override {
        receiver_.stop();
        if (auto cb = getCallback()) {
            cb->gnssStatusCb(IGnssCallback::GnssStatusValue::SESSION_END);
            cb->gnssStatusCb(IGnssCallback::GnssStatusValue::ENGINE_OFF);
        }
        return Status::ok();
    }

    Status close() override {
        receiver_.stop();
        std::lock_guard lock(mutex_);
        callback_.reset();
        return Status::ok();
    }

    Status setPositionMode(const PositionModeOptions& options) override {
        if (options.minIntervalMs < 0) return invalidArgument();
        receiver_.setMinIntervalMs(options.minIntervalMs);
        return Status::ok();
    }

    Status injectTime(int64_t timeMs, int64_t timeReferenceMs, int32_t) override {
        receiver_.injectTime(timeMs, timeReferenceMs);
        return Status::ok();
    }

    Status injectLocation(const GnssLocation& location) override {
        if (location.gnssLocationFlags & GnssLocation::HAS_LAT_LONG &&
            location.gnssLocationFlags & GnssLocation::HAS_HORIZONTAL_ACCURACY)
            receiver_.injectLocation(
                location.latitudeDegrees, location.longitudeDegrees,
                location.gnssLocationFlags & GnssLocation::HAS_ALTITUDE ? location.altitudeMeters
                                                                        : 0.0,
                location.horizontalAccuracyMeters, location.timestampMillis);
        return Status::ok();
    }
    Status injectBestLocation(const GnssLocation& location) override {
        return injectLocation(location);
    }

    Status deleteAidingData(GnssAidingData data) override {
        const auto flags = static_cast<int32_t>(data);
        receiver_.deleteAidingData(flags & static_cast<int32_t>(GnssAidingData::EPHEMERIS),
                                   flags & static_cast<int32_t>(GnssAidingData::ALMANAC),
                                   flags & static_cast<int32_t>(GnssAidingData::POSITION));
        return Status::ok();
    }

    Status startNmea() override {
        receiver_.setNmeaEnabled(true);
        return Status::ok();
    }
    Status stopNmea() override {
        receiver_.setNmeaEnabled(false);
        return Status::ok();
    }
    Status startSvStatus() override {
        receiver_.setSvStatusEnabled(true);
        return Status::ok();
    }
    Status stopSvStatus() override {
        receiver_.setSvStatusEnabled(false);
        return Status::ok();
    }

    Status getExtensionGnssConfiguration(std::shared_ptr<IGnssConfiguration>* out) override {
        *out = SharedRefBase::make<Configuration>();
        return Status::ok();
    }
    Status getExtensionGnssMeasurement(std::shared_ptr<IGnssMeasurementInterface>* out) override {
        *out = SharedRefBase::make<Measurements>();
        return Status::ok();
    }
    Status getExtensionGnssPowerIndication(std::shared_ptr<IGnssPowerIndication>* out) override {
        *out = SharedRefBase::make<Power>();
        return Status::ok();
    }
    Status getExtensionGnssDebug(std::shared_ptr<IGnssDebug>* out) override {
        *out = SharedRefBase::make<Debug>();
        return Status::ok();
    }
    Status getExtensionPsds(std::shared_ptr<IGnssPsds>* out) override {
        *out = psds_;
        return Status::ok();
    }
    Status getExtensionGnssBatching(std::shared_ptr<IGnssBatching>*) override {
        return unsupported();
    }
    Status getExtensionGnssGeofence(std::shared_ptr<IGnssGeofence>*) override {
        return unsupported();
    }
    Status getExtensionGnssNavigationMessage(
        std::shared_ptr<IGnssNavigationMessageInterface>*) override {
        return unsupported();
    }
    Status getExtensionMeasurementCorrections(
        std::shared_ptr<measurement_corrections::IMeasurementCorrectionsInterface>*) override {
        return unsupported();
    }
    Status getExtensionAGnss(std::shared_ptr<IAGnss>*) override { return unsupported(); }
    Status getExtensionAGnssRil(std::shared_ptr<IAGnssRil>*) override { return unsupported(); }
    Status getExtensionGnssVisibilityControl(
        std::shared_ptr<visibility_control::IGnssVisibilityControl>*) override {
        return unsupported();
    }
    Status getExtensionGnssAntennaInfo(std::shared_ptr<IGnssAntennaInfo>*) override {
        return unsupported();
    }
    Status getExtensionGnssAssistanceInterface(
        std::shared_ptr<gnss_assistance::IGnssAssistanceInterface>*) override {
        return unsupported();
    }
};

}  // namespace
}  // namespace aidl::android::hardware::gnss

int main() {
    using aidl::android::hardware::gnss::Gnss;
    ABinderProcess_setThreadPoolMaxThreadCount(2);
    ABinderProcess_startThreadPool();
    auto service = ndk::SharedRefBase::make<Gnss>();
    const std::string instance = std::string(Gnss::descriptor) + "/default";
    if (AServiceManager_addService(service->asBinder().get(), instance.c_str()) != STATUS_OK)
        return EXIT_FAILURE;
    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
