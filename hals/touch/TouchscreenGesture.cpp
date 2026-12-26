#include "TouchscreenGesture.h"

#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/parseint.h>
#include <android-base/strings.h>

#include <array>
#include <unistd.h>

namespace aidl::vendor::lineage::touch {

namespace {

constexpr const char* kEpenGestureNode =
        "/sys/devices/platform/soc/138c0000.i2c/i2c-6/6-0056/epen_gestures";

struct GestureInfo {
    int32_t keycode;
    const char* name;
};

constexpr std::array<GestureInfo, 6> kGestures = {{
        {0x2f1, "Swipe up stylus"},
        {0x2f2, "Swipe down stylus"},
        {0x2f3, "Swipe left stylus"},
        {0x2f4, "Swipe right stylus"},
        {0x2f5, "Long press stylus"},
        {0x2f6, "Short press with the stylus"},
}};

}  // namespace

bool TouchscreenGesture::isSupported() const {
    return access(kEpenGestureNode, F_OK) == 0;
}

ndk::ScopedAStatus TouchscreenGesture::getSupportedGestures(std::vector<Gesture>* _aidl_return) {
    _aidl_return->clear();
    for (size_t i = 0; i < kGestures.size(); i++)
        _aidl_return->push_back({static_cast<int32_t>(i), kGestures[i].name, kGestures[i].keycode});
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus TouchscreenGesture::setGestureEnabled(const Gesture& gesture, bool enabled) {
    if (gesture.id < 0 || gesture.id >= static_cast<int32_t>(kGestures.size()))
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);

    std::lock_guard<std::mutex> guard(mLock);
    std::string value;
    uint32_t mask = 0;
    if (android::base::ReadFileToString(kEpenGestureNode, &value))
        android::base::ParseUint(android::base::Trim(value), &mask);

    if (enabled)
        mask |= 1u << gesture.id;
    else
        mask &= ~(1u << gesture.id);

    if (!android::base::WriteStringToFile(std::to_string(mask), kEpenGestureNode)) {
        PLOG(ERROR) << "write " << kEpenGestureNode;
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_STATE);
    }
    return ndk::ScopedAStatus::ok();
}

}  // namespace aidl::vendor::lineage::touch
