# SPDX-License-Identifier: Apache-2.0

$(call inherit-product, device/samsung/smdk4412-common/common.mk)
$(call inherit-product, frameworks/native/build/tablet-10in-xhdpi-2048-dalvik-heap.mk)

N80XX_PATH := device/samsung/n80xx-common

# Display
TARGET_SCREEN_HEIGHT := 1024
TARGET_SCREEN_WIDTH := 600
TARGET_BOOTANIMATION_HALF_RES := true
PRODUCT_AAPT_CONFIG := normal large xlarge mdpi
PRODUCT_AAPT_PREF_CONFIG := mdpi

# Characteristics
PRODUCT_CHARACTERISTICS := tablet

# Overlays
DEVICE_PACKAGE_OVERLAYS += $(N80XX_PATH)/overlay

PRODUCT_PACKAGES += \
    SystemUIOverlayN80xx

# Audio
PRODUCT_PACKAGES += \
    ucm2_p4note_conf \
    ucm2_p4note_hifi \
    ucm2_p4note_voicecall

# GPS
PRODUCT_PACKAGES += \
    android.hardware.gnss-service.n80xx

# Health
PRODUCT_PACKAGES += \
    vendor.lineage.health-service.default

# Input
PRODUCT_COPY_FILES += \
    $(N80XX_PATH)/configs/gpio-keys.kl:$(TARGET_COPY_OUT_VENDOR)/usr/keylayout/gpio-keys.kl \
    $(N80XX_PATH)/configs/sec_e-pen.idc:$(TARGET_COPY_OUT_VENDOR)/usr/idc/sec_e-pen.idc \
    $(N80XX_PATH)/configs/sec_keyboard.idc:$(TARGET_COPY_OUT_VENDOR)/usr/idc/sec_keyboard.idc \
    $(N80XX_PATH)/configs/sec_keyboard.kl:$(TARGET_COPY_OUT_VENDOR)/usr/keylayout/sec_keyboard.kl

# IR
PRODUCT_PACKAGES += \
    android.hardware.consumerir.prebuilt.xml \
    android.hardware.ir-service.samsung

# Lights
PRODUCT_PACKAGES += \
    android.hardware.light-service.lineage

# Media
PRODUCT_COPY_FILES += \
    $(N80XX_PATH)/configs/media/media_profiles_V1_0.xml:$(TARGET_COPY_OUT_VENDOR)/etc/media_profiles_V1_0.xml

# Sensors
PRODUCT_PACKAGES += \
    android.hardware.sensor.accelerometer.prebuilt.xml \
    android.hardware.sensor.compass.prebuilt.xml \
    android.hardware.sensor.gyroscope.prebuilt.xml \
    android.hardware.sensor.light.prebuilt.xml

PRODUCT_COPY_FILES += \
    $(N80XX_PATH)/configs/sensors.conf:$(TARGET_COPY_OUT_VENDOR)/etc/sensors/sensors.conf

# Touch
PRODUCT_PACKAGES += \
    vendor.lineage.touch-service.n80xx

# Rootdir
PRODUCT_COPY_FILES += \
    $(N80XX_PATH)/rootdir/fstab.n80xx:$(TARGET_COPY_OUT_RAMDISK)/fstab.smdk4x12 \
    $(N80XX_PATH)/rootdir/fstab.n80xx:$(TARGET_COPY_OUT_VENDOR)/etc/fstab.smdk4x12 \
    $(N80XX_PATH)/rootdir/init.n80xx.rc:$(TARGET_COPY_OUT_VENDOR)/etc/init/hw/init.smdk4x12.rc \
    $(N80XX_PATH)/rootdir/init.recovery.n80xx.rc:$(TARGET_COPY_OUT_RECOVERY)/root/init.recovery.smdk4x12.rc \
    $(N80XX_PATH)/rootdir/ueventd.smdk4x12.rc:$(TARGET_COPY_OUT_VENDOR)/etc/ueventd.smdk4x12.rc \
    $(N80XX_PATH)/rootdir/modules.load.normal:$(TARGET_COPY_OUT_VENDOR)/etc/modules.load.normal

# Firmware
PRODUCT_COPY_FILES += \
    $(N80XX_PATH)/firmware/bcm47511a0_patch.bin:$(TARGET_COPY_OUT_VENDOR)/firmware/bcm47511a0_patch.bin

# Permissions
PRODUCT_COPY_FILES += \
    frameworks/native/data/etc/android.hardware.screen.landscape.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.screen.landscape.xml \
    frameworks/native/data/etc/android.hardware.touchscreen.multitouch.distinct.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/android.hardware.touchscreen.multitouch.distinct.xml \
    frameworks/native/data/etc/tablet_core_hardware.xml:$(TARGET_COPY_OUT_VENDOR)/etc/permissions/tablet_core_hardware.xml
