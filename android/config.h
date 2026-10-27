/*
 * libcamera configuration for Android (bionic, vendor partition), written by
 * hand in place of the one meson generates.
 */

#pragma once

#define HAVE_FILE_SEALS 1
#define HAVE_LOCALE_T 1
#define HAVE_MEMFD_CREATE 1
/* bionic: int ioctl(int, int, ...) */
#define HAVE_POSIX_IOCTL 1

/*
 * No IPA signatures: the modules are on the read-only, verified vendor
 * partition and run in the camera HAL's process (ipa_manager.cpp)
 */
#define LIBCAMERA_TRUST_IPA_MODULES 1

#define IPA_CONFIG_DIR "/vendor/etc/libcamera/ipa"
#define IPA_MODULE_DIR "/vendor/lib64/libcamera/ipa"
#define IPA_PROXY_DIR "/vendor/libexec/libcamera"
#define LIBCAMERA_DATA_DIR "/vendor/etc/libcamera"
#define LIBCAMERA_SYSCONF_DIR "/vendor/etc/libcamera"
