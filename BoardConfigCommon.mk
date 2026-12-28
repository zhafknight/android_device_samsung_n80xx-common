# SPDX-License-Identifier: Apache-2.0

include device/samsung/smdk4412-common/BoardCommonConfig.mk

N80XX_PATH := device/samsung/n80xx-common

# Bootloader
TARGET_BOOTLOADER_BOARD_NAME := smdk4x12

# Kernel
TARGET_KERNEL_CONFIG_EXT += $(N80XX_PATH)/kconfigs/p4note.config
BOARD_KERNEL_CMDLINE += androidboot.hardware=smdk4x12 androidboot.boot_devices=soc/12550000.mmc
BOARD_VENDOR_KERNEL_MODULES_BLOCKLIST_FILE := $(N80XX_PATH)/rootdir/modules.blocklist

# Display
TARGET_SCREEN_DENSITY := 160

# Health
$(call soong_config_set_bool,lineage_health,charging_control_supports_bypass,false)
$(call soong_config_set_bool,lineage_health,charging_control_supports_limit,true)
$(call soong_config_set_bool,lineage_health,charging_control_supports_toggle,false)
$(call soong_config_set,lineage_health,charging_control_limit_start_path,/sys/class/power_supply/smb347-usb/charge_control_start_threshold)
$(call soong_config_set,lineage_health,charging_control_limit_stop_path,/sys/class/power_supply/smb347-usb/charge_control_end_threshold)

# Recovery
TARGET_RECOVERY_DENSITY := mdpi
TARGET_RECOVERY_FSTAB := $(N80XX_PATH)/rootdir/fstab.recovery.n80xx

# SELinux
BOARD_VENDOR_SEPOLICY_DIRS += $(N80XX_PATH)/selinux/vendor
