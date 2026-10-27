/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Daniele Baracchi
 *
 * Map graphic buffers of AOSP's gralloc (AIDL allocator, mapper) with their
 * real plane layout
 */

#include "../camera_buffer.h"

#include <map>
#include <mutex>
#include <sys/stat.h>
#include <sys/mman.h>
#include <unistd.h>

#include <libcamera/base/log.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/mapped_framebuffer.h"

#include <hardware/gralloc.h>
#include <ui/GraphicBufferMapper.h>
#include <ui/Rect.h>

using namespace libcamera;

LOG_DECLARE_CATEGORY(HAL)

class CameraBuffer::Private : public Extensible::Private,
			      public MappedBuffer
{
	LIBCAMERA_DECLARE_PUBLIC(CameraBuffer)

public:
	Private(CameraBuffer *cameraBuffer, buffer_handle_t camera3Buffer,
		PixelFormat pixelFormat, const Size &size, int flags);
	~Private();

	unsigned int numPlanes() const;

	Span<uint8_t> plane(unsigned int plane);

	unsigned int stride(unsigned int plane) const;
	unsigned int offset(unsigned int plane) const;
	unsigned int size(unsigned int plane) const;

	size_t jpegBufferSize(size_t maxJpegBufferSize) const;

private:
	struct PlaneInfo {
		int fd;
		unsigned int stride;
		unsigned int offset;
		unsigned int size;
	};

	void map();
	bool lock();
	bool mapCached();

	buffer_handle_t handle_;
	bool locked_ = false;
	int flags_;
	off_t bufferLength_;
	bool mapped_;
	std::vector<PlaneInfo> planeInfo_;
};

CameraBuffer::Private::Private([[maybe_unused]] CameraBuffer *cameraBuffer,
			       buffer_handle_t camera3Buffer,
			       PixelFormat pixelFormat,
			       const Size &size, int flags)
	: handle_(camera3Buffer), flags_(flags), bufferLength_(-1), mapped_(false)
{
	error_ = 0;

	const auto &info = PixelFormatInfo::info(pixelFormat);
	if (!info.isValid()) {
		error_ = -EINVAL;
		LOG(HAL, Error) << "Invalid pixel format: " << pixelFormat;
		return;
	}

	if (camera3Buffer->numFds < 1 || camera3Buffer->data[0] < 0) {
		error_ = -EINVAL;
		LOG(HAL, Error) << "No valid file descriptor";
		return;
	}

	bufferLength_ = lseek(camera3Buffer->data[0], 0, SEEK_END);
	if (bufferLength_ < 0) {
		error_ = -errno;
		LOG(HAL, Error) << "Failed to get buffer length";
		return;
	}

	const unsigned int numPlanes = info.numPlanes();
	planeInfo_.resize(numPlanes);

	/*
	 * The layout of the planes comes from the mapper: gralloc aligns
	 * strides and plane offsets as the hardware needs. A plane without
	 * its own fd shares the last one.
	 */
	std::vector<android::ui::PlaneLayout> layouts;
	android::status_t ret = android::GraphicBufferMapper::get().getPlaneLayouts(
		camera3Buffer, &layouts);
	if (ret == android::OK && layouts.size() >= numPlanes) {
		for (unsigned int i = 0; i < numPlanes; ++i) {
			int fdIndex = std::min<int>(i, camera3Buffer->numFds - 1);
			planeInfo_[i].fd = camera3Buffer->data[fdIndex];
			planeInfo_[i].stride = layouts[i].strideInBytes;
			planeInfo_[i].offset = layouts[i].offsetInBytes;
			planeInfo_[i].size = layouts[i].totalSizeInBytes;
		}
		return;
	}

	/* No layout (a BLOB buffer, for instance): contiguous planes */
	unsigned int offset = 0;
	for (unsigned int i = 0; i < numPlanes; ++i) {
		const unsigned int planeSize = info.planeSize(size, i);

		planeInfo_[i].fd = camera3Buffer->data[0];
		planeInfo_[i].stride = info.stride(size.width, i, 1u);
		planeInfo_[i].offset = offset;
		planeInfo_[i].size = planeSize;

		if (bufferLength_ < offset + planeSize) {
			LOG(HAL, Error) << "Plane " << i << " is out of buffer:"
					<< " plane offset=" << offset
					<< ", plane size=" << planeSize
					<< ", buffer length=" << bufferLength_;
			return;
		}

		offset += planeSize;
	}
}

CameraBuffer::Private::~Private()
{
	if (locked_)
		android::GraphicBufferMapper::get().unlock(handle_);
}

unsigned int CameraBuffer::Private::numPlanes() const
{
	return planeInfo_.size();
}

Span<uint8_t> CameraBuffer::Private::plane(unsigned int plane)
{
	if (!mapped_)
		map();
	if (!mapped_ || plane >= planes_.size())
		return {};

	return planes_[plane];
}

unsigned int CameraBuffer::Private::stride(unsigned int plane) const
{
	if (plane >= planeInfo_.size())
		return 0;

	return planeInfo_[plane].stride;
}

unsigned int CameraBuffer::Private::offset(unsigned int plane) const
{
	if (plane >= planeInfo_.size())
		return 0;

	return planeInfo_[plane].offset;
}

unsigned int CameraBuffer::Private::size(unsigned int plane) const
{
	if (plane >= planeInfo_.size())
		return 0;

	return planeInfo_[plane].size;
}

size_t CameraBuffer::Private::jpegBufferSize(size_t maxJpegBufferSize) const
{
	ASSERT(bufferLength_ >= 0);

	return std::min<unsigned int>(bufferLength_, maxJpegBufferSize);
}

/*
 * Lock the buffer with the mapper: gralloc keeps its mapping across the
 * frames, while a new mmap() for every frame faults in every page again (on
 * msm GEM buffers, the copy of a 1080p frame took 55 ms instead of a few).
 */
bool CameraBuffer::Private::lock()
{
	android::GraphicBufferMapper &mapper = android::GraphicBufferMapper::get();
	uint64_t width = 0, height = 0;
	if (mapper.getWidth(handle_, &width) != android::OK ||
	    mapper.getHeight(handle_, &height) != android::OK)
		return false;

	uint64_t usage = 0;
	if (flags_ & PROT_READ)
		usage |= GRALLOC_USAGE_SW_READ_OFTEN;
	if (flags_ & PROT_WRITE)
		usage |= GRALLOC_USAGE_SW_WRITE_OFTEN;

	void *vaddr = nullptr;
	if (mapper.lock(handle_, usage,
			android::Rect(static_cast<int32_t>(width), static_cast<int32_t>(height)),
			&vaddr) != android::OK || !vaddr)
		return false;
	locked_ = true;

	/* The address is the one of the first plane: all on the same dmabuf */
	uint8_t *base = static_cast<uint8_t *>(vaddr) - planeInfo_[0].offset;
	planes_.reserve(planeInfo_.size());
	for (const auto &info : planeInfo_) {
		if (info.fd != planeInfo_[0].fd) {
			planes_.clear();
			android::GraphicBufferMapper::get().unlock(handle_);
			locked_ = false;
			return false;
		}
		planes_.emplace_back(base + info.offset, info.size);
	}
	return true;
}

/*
 * Mappings of the Android buffers, kept across the frames. minigbm's msm
 * backend unmaps a buffer at every unlock, and a new mapping faults all the
 * pages of the GEM buffer in again when written: 33 ms for a 1080p NV12
 * frame instead of 1. The buffers come back frame after frame: map each
 * once, keyed by the inode of its dmabuf (the mapping keeps the dmabuf alive,
 * so the inode can't belong to another buffer meanwhile), and drop them all
 * when the streams change or the camera closes.
 */
namespace {

struct CachedMapping {
	uint8_t *address;
	size_t length;
};

std::mutex mappingsLock;
std::map<std::pair<dev_t, ino_t>, CachedMapping> mappings;

} /* namespace */

void CameraBuffer::clearMappings()
{
	std::lock_guard<std::mutex> locker(mappingsLock);
	for (const auto &[key, mapping] : mappings)
		munmap(mapping.address, mapping.length);
	mappings.clear();
}

bool CameraBuffer::Private::mapCached()
{
	if (bufferLength_ <= 0)
		return false;

	std::map<int, uint8_t *> addresses;
	std::lock_guard<std::mutex> locker(mappingsLock);
	for (const auto &info : planeInfo_) {
		if (addresses.count(info.fd))
			continue;

		struct stat st;
		if (fstat(info.fd, &st) < 0)
			return false;

		/* The first buffer's length: all the planes of the Android buffers share one */
		size_t length = info.fd == planeInfo_[0].fd
					? static_cast<size_t>(bufferLength_)
					: static_cast<size_t>(lseek(info.fd, 0, SEEK_END));
		auto key = std::make_pair(st.st_dev, st.st_ino);
		auto it = mappings.find(key);
		if (it == mappings.end() || it->second.length < length) {
			if (it != mappings.end()) {
				munmap(it->second.address, it->second.length);
				mappings.erase(it);
			}
			void *address = mmap(nullptr, length, PROT_READ | PROT_WRITE,
					     MAP_SHARED | MAP_POPULATE, info.fd, 0);
			if (address == MAP_FAILED)
				return false;
			it = mappings.emplace(key, CachedMapping{ static_cast<uint8_t *>(address),
								  length }).first;
		}
		addresses[info.fd] = it->second.address;
	}

	planes_.reserve(planeInfo_.size());
	for (const auto &info : planeInfo_)
		planes_.emplace_back(addresses[info.fd] + info.offset, info.size);
	return true;
}

void CameraBuffer::Private::map()
{
	if (mapCached()) {
		mapped_ = true;
		return;
	}

	/* One mapping per dmabuf, from its start to the end of its last plane */
	std::map<int, size_t> lengths;
	for (const auto &info : planeInfo_) {
		size_t end = info.offset + info.size;
		lengths[info.fd] = std::max(lengths[info.fd], end);
	}

	std::map<int, uint8_t *> addresses;
	for (const auto &[fd, length] : lengths) {
		void *address = mmap(nullptr, length, flags_, MAP_SHARED, fd, 0);
		if (address == MAP_FAILED) {
			error_ = -errno;
			LOG(HAL, Error) << "Failed to mmap plane";
			return;
		}
		maps_.emplace_back(static_cast<uint8_t *>(address), length);
		addresses[fd] = static_cast<uint8_t *>(address);
	}

	planes_.reserve(planeInfo_.size());
	for (const auto &info : planeInfo_)
		planes_.emplace_back(addresses[info.fd] + info.offset, info.size);

	mapped_ = true;
}

PUBLIC_CAMERA_BUFFER_IMPLEMENTATION
