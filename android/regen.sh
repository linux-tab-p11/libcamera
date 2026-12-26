#!/bin/sh
# Refresh android/gen from a meson build of this tree (any host build with the
# camss and simple pipelines and the softisp and camss IPAs, for instance the
# cross build of kernel/build-libcamera.sh): ./android/regen.sh <build dir>
set -e
B=${1:?meson build directory}
cd "$(dirname "$0")/.."
for f in include/libcamera/control_ids.h include/libcamera/formats.h \
	include/libcamera/internal/tracepoints.h \
	include/libcamera/ipa/core_ipa_interface.h \
	include/libcamera/ipa/core_ipa_serializer.h \
	include/libcamera/ipa/camss_ipa_interface.h \
	include/libcamera/ipa/camss_ipa_proxy.h \
	include/libcamera/ipa/camss_ipa_serializer.h \
	include/libcamera/ipa/softisp_ipa_interface.h \
	include/libcamera/ipa/softisp_ipa_proxy.h \
	include/libcamera/ipa/softisp_ipa_serializer.h \
	include/libcamera/libcamera.h include/libcamera/property_ids.h \
	include/libcamera/version.h \
	src/libcamera/control_ids.cpp src/libcamera/property_ids.cpp \
	src/libcamera/proxy/camss_ipa_proxy.cpp \
	src/libcamera/proxy/worker/camss_ipa_proxy_worker.cpp \
	src/libcamera/proxy/softisp_ipa_proxy.cpp \
	src/libcamera/proxy/worker/softisp_ipa_proxy_worker.cpp \
	src/libcamera/version.cpp; do
	mkdir -p android/gen/$(dirname $f)
	cp "$B/$f" android/gen/$f
done
sed -i 's|version_("[^"]*")|version_("v0.8.0+j606l")|' android/gen/src/libcamera/version.cpp
