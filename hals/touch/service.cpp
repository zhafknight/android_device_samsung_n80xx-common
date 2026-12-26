#include "TouchscreenGesture.h"

#include <android-base/logging.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

using aidl::vendor::lineage::touch::TouchscreenGesture;

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(0);

    auto gestures = ndk::SharedRefBase::make<TouchscreenGesture>();
    if (gestures->isSupported()) {
        const std::string instance = std::string(TouchscreenGesture::descriptor) + "/default";
        CHECK_EQ(AServiceManager_addService(gestures->asBinder().get(), instance.c_str()),
                 STATUS_OK);
    } else {
        LOG(ERROR) << "S Pen gesture node unavailable";
    }

    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
