#pragma once

#include <aidl/vendor/lineage/touch/BnTouchscreenGesture.h>

#include <mutex>

namespace aidl::vendor::lineage::touch {

class TouchscreenGesture : public BnTouchscreenGesture {
  public:
    bool isSupported() const;

    ndk::ScopedAStatus getSupportedGestures(std::vector<Gesture>* _aidl_return) override;
    ndk::ScopedAStatus setGestureEnabled(const Gesture& gesture, bool enabled) override;

  private:
    std::mutex mLock;
};

}  // namespace aidl::vendor::lineage::touch
