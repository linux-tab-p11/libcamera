/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Daniele Baracchi
 *
 * Allocate FrameBuffers with AOSP's gralloc (AIDL allocator through libui)
 */

#include <span>
#include <memory>
#include <vector>

#include <libcamera/base/log.h>
#include <libcamera/base/shared_fd.h>

#include <libcamera/formats.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/framebuffer.h"

#include <hardware/camera3.h>
#include <ui/GraphicBufferAllocator.h>
#include <ui/GraphicBufferMapper.h>

#include "../camera_device.h"
#include "../frame_buffer_allocator.h"
#include "../hal_framebuffer.h"

using namespace libcamera;

LOG_DECLARE_CATEGORY(HAL)

namespace {
class AospFrameBufferData : public FrameBuffer::Private
{
	LIBCAMERA_DECLARE_PUBLIC(FrameBuffer)

public:
	AospFrameBufferData(buffer_handle_t handle,
			    std::span<const FrameBuffer::Plane> planes)
		: FrameBuffer::Private(planes), handle_(handle)
	{
		ASSERT(handle_);
	}

	~AospFrameBufferData() override
	{
		android::GraphicBufferAllocator::get().free(handle_);
	}

private:
	const buffer_handle_t handle_;
};
} /* namespace */

class PlatformFrameBufferAllocator::Private : public Extensible::Private
{
	LIBCAMERA_DECLARE_PUBLIC(PlatformFrameBufferAllocator)

public:
	Private(CameraDevice *const cameraDevice)
		: cameraDevice_(cameraDevice)
	{
	}

	std::unique_ptr<HALFrameBuffer>
	allocate(int halPixelFormat, const libcamera::Size &size, uint32_t usage);

private:
	const CameraDevice *const cameraDevice_;
};

std::unique_ptr<HALFrameBuffer>
PlatformFrameBufferAllocator::Private::allocate(int halPixelFormat,
						const libcamera::Size &size,
						uint32_t usage)
{
	buffer_handle_t handle = nullptr;
	uint32_t stride = 0;
	android::status_t ret = android::GraphicBufferAllocator::get().allocate(
		size.width, size.height, halPixelFormat, 1, usage, &handle,
		&stride, "libcamera");
	if (ret != android::OK || !handle) {
		LOG(HAL, Error) << "failed buffer allocation: " << ret;
		return nullptr;
	}

	libcamera::PixelFormat pixelFormat;
	if (halPixelFormat == HAL_PIXEL_FORMAT_RGBX_8888)
		pixelFormat = libcamera::formats::XBGR8888;
	else if (halPixelFormat == HAL_PIXEL_FORMAT_RGBA_8888)
		pixelFormat = libcamera::formats::ABGR8888;
	else
		pixelFormat = cameraDevice_->capabilities()->toPixelFormat(halPixelFormat);
	if (!pixelFormat.isValid()) {
		android::GraphicBufferAllocator::get().free(handle);
		return nullptr;
	}
	const auto &info = PixelFormatInfo::info(pixelFormat);
	std::vector<FrameBuffer::Plane> planes(info.numPlanes());

	std::vector<android::ui::PlaneLayout> layouts;
	ret = android::GraphicBufferMapper::get().getPlaneLayouts(handle, &layouts);
	if (ret != android::OK || layouts.size() < planes.size()) {
		LOG(HAL, Error) << "no plane layout for the buffer: " << ret;
		android::GraphicBufferAllocator::get().free(handle);
		return nullptr;
	}

	for (auto [i, plane] : utils::enumerate(planes)) {
		int fdIndex = std::min<int>(i, handle->numFds - 1);
		plane.fd = SharedFD(handle->data[fdIndex]);
		plane.offset = layouts[i].offsetInBytes;
		plane.length = layouts[i].totalSizeInBytes;
	}

	return std::make_unique<HALFrameBuffer>(
		std::make_unique<AospFrameBufferData>(handle, planes), handle);
}

PUBLIC_FRAME_BUFFER_ALLOCATOR_IMPLEMENTATION
