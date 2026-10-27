/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 *
 * Post Processor using libyuv
 */

#include "post_processor_yuv.h"

#include <algorithm>
#include <cstring>
#include <vector>
#include <chrono>

#include <libyuv/convert_from_argb.h>
#include <libyuv/scale.h>

#include <libcamera/base/log.h>

#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/pixel_format.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/mapped_framebuffer.h"

using namespace libcamera;

LOG_DEFINE_CATEGORY(YUV)

int PostProcessorYuv::configure(const StreamConfiguration &inCfg,
				const StreamConfiguration &outCfg)
{
	/*
	 * NV12 to NV12 (scaling), or the RGB of a software ISP (XBGR8888 or
	 * ABGR8888, R, G, B in memory) to NV12, scaling if needed.
	 */
	bool rgb = inCfg.pixelFormat == formats::XBGR8888 ||
		   inCfg.pixelFormat == formats::ABGR8888;
	if (outCfg.pixelFormat != formats::NV12 ||
	    (inCfg.pixelFormat != formats::NV12 && !rgb)) {
		LOG(YUV, Error) << "Unsupported conversion from "
				<< inCfg.pixelFormat << " to "
				<< outCfg.pixelFormat;
		return -EINVAL;
	}

	if (inCfg.size < outCfg.size) {
		LOG(YUV, Error) << "Up-scaling is not supported"
				<< " (from " << inCfg.size
				<< " to " << outCfg.size << ")";
		return -EINVAL;
	}

	sourceFormat_ = inCfg.pixelFormat;
	calculateLengths(inCfg, outCfg);

	/*
	 * Crop the centre of the source to the aspect ratio of the
	 * destination, on even coordinates for the NV12 chroma.
	 */
	const Size &src = inCfg.size;
	const Size &dst = outCfg.size;
	Size cropSize = src;
	if (static_cast<uint64_t>(src.width) * dst.height >
	    static_cast<uint64_t>(dst.width) * src.height)
		cropSize.width = static_cast<uint64_t>(src.height) * dst.width / dst.height;
	else
		cropSize.height = static_cast<uint64_t>(src.width) * dst.height / dst.width;
	cropSize.width = std::max(cropSize.width & ~1u, dst.width);
	cropSize.height = std::max(cropSize.height & ~1u, dst.height);
	crop_ = Rectangle(((src.width - cropSize.width) / 2) & ~1u,
			  ((src.height - cropSize.height) / 2) & ~1u, cropSize);

	if (rgb && cropSize != dst) {
		const PixelFormatInfo &nv12 = PixelFormatInfo::info(formats::NV12);
		scratch_.resize(nv12.frameSize(cropSize));
	}

	return 0;
}

int PostProcessorYuv::convertRgb(const uint8_t *src, unsigned int srcStride,
				 CameraBuffer *destination)
{
	uint8_t *dstY = destination->plane(0).data();
	uint8_t *dstUV = destination->plane(1).data();
	unsigned int dstStrideY = destination->stride(0);
	unsigned int dstStrideUV = destination->stride(1);

	src += crop_.y * srcStride + crop_.x * 4;

	/* libyuv's "ABGR" is R, G, B, A in memory: XBGR8888 or ABGR8888 */
	if (crop_.size() == destinationSize_)
		return libyuv::ABGRToNV12(src, srcStride, dstY, dstStrideY,
					  dstUV, dstStrideUV,
					  crop_.width, crop_.height);

	/* Convert the crop, then scale the NV12 */
	unsigned int w = crop_.width;
	uint8_t *y = scratch_.data();
	uint8_t *uv = y + w * crop_.height;
	int ret = libyuv::ABGRToNV12(src, srcStride, y, w, uv, w, w,
				     crop_.height);
	if (ret)
		return ret;

	return libyuv::NV12Scale(y, w, uv, w, w, crop_.height,
				 dstY, dstStrideY, dstUV, dstStrideUV,
				 destinationSize_.width, destinationSize_.height,
				 libyuv::FilterMode::kFilterBilinear);
}

void PostProcessorYuv::process(Camera3RequestDescriptor::StreamBuffer *streamBuffer)
{
	using clock = std::chrono::steady_clock;
	static thread_local double tDst = 0, tSrc = 0, tScale = 0;
	static thread_local unsigned int n = 0;
	auto t0 = clock::now();
	const FrameBuffer &source = *streamBuffer->srcBuffer;
	CameraBuffer *destination = streamBuffer->dstBuffer.get();
	destination->plane(0);
	auto t1 = clock::now();

	if (!isValidBuffers(source, *destination)) {
		processComplete.emit(streamBuffer, PostProcessor::Status::Error);
		return;
	}

	const MappedFrameBuffer sourceMapped(&source, MappedFrameBuffer::MapFlag::Read);
	if (!sourceMapped.isValid()) {
		LOG(YUV, Error) << "Failed to mmap camera frame buffer";
		processComplete.emit(streamBuffer, PostProcessor::Status::Error);
		return;
	}

	auto t2 = clock::now();
	/* DEBUG: read the source and write the destination separately */
	static thread_local std::vector<uint8_t> tmp;
	static thread_local double tRead = 0, tWrite = 0;
	{
		size_t len = sourceMapped.planes()[0].size();
		tmp.resize(len);
		auto a = clock::now();
		memcpy(tmp.data(), sourceMapped.planes()[0].data(), len);
		auto b = clock::now();
		size_t dlen = std::min<size_t>(len, destination->plane(0).size());
		memcpy(destination->plane(0).data(), tmp.data(), dlen);
		auto c = clock::now();
		tRead += std::chrono::duration<double, std::milli>(b - a).count();
		tWrite += std::chrono::duration<double, std::milli>(c - b).count();
	}
	t2 = clock::now();
	int ret;
	if (sourceFormat_ == formats::NV12)
		ret = libyuv::NV12Scale(sourceMapped.planes()[0].data() +
						crop_.y * sourceStride_[0] + crop_.x,
					sourceStride_[0],
					sourceMapped.planes()[1].data() +
						crop_.y / 2 * sourceStride_[1] + crop_.x,
					sourceStride_[1],
					crop_.width, crop_.height,
					destination->plane(0).data(),
					destination->stride(0),
					destination->plane(1).data(),
					destination->stride(1),
					destinationSize_.width,
					destinationSize_.height,
					libyuv::FilterMode::kFilterBilinear);
	else
		ret = convertRgb(sourceMapped.planes()[0].data(),
				 sourceStride_[0], destination);
	auto t3 = clock::now();
	tDst += std::chrono::duration<double, std::milli>(t1 - t0).count();
	tSrc += std::chrono::duration<double, std::milli>(t2 - t1).count();
	tScale += std::chrono::duration<double, std::milli>(t3 - t2).count();
	if (++n == 30) {
		LOG(YUV, Info) << "map dst " << tDst / n << " ms, map src " << tSrc / n
			       << " ms, scale " << tScale / n << " ms ("
			       << crop_ << " -> " << destinationSize_ << ", dst stride "
			       << destination->stride(0) << "), memcpy read " << tRead / n
			       << " ms, write " << tWrite / n << " ms";
		n = 0;
		tDst = tSrc = tScale = tRead = tWrite = 0;
	}
	if (ret) {
		LOG(YUV, Error) << "Failed YUV processing: " << ret;
		processComplete.emit(streamBuffer, PostProcessor::Status::Error);
		return;
	}

	processComplete.emit(streamBuffer, PostProcessor::Status::Success);
}

bool PostProcessorYuv::isValidBuffers(const FrameBuffer &source,
				      const CameraBuffer &destination) const
{
	unsigned int sourcePlanes = sourceFormat_ == formats::NV12 ? 2 : 1;
	if (source.planes().size() != sourcePlanes) {
		LOG(YUV, Error) << "Invalid number of source planes: "
				<< source.planes().size();
		return false;
	}
	if (destination.numPlanes() != 2) {
		LOG(YUV, Error) << "Invalid number of destination planes: "
				<< destination.numPlanes();
		return false;
	}

	for (unsigned int i = 0; i < sourcePlanes; i++) {
		if (source.planes()[i].length < sourceLength_[i]) {
			LOG(YUV, Error)
				<< "Source plane " << i << " too small: "
				<< source.planes()[i].length << " < "
				<< sourceLength_[i];
			return false;
		}
	}

	/* The destination's real layout (gralloc strides) */
	for (unsigned int i = 0; i < 2; i++) {
		unsigned int rows = i == 0 ? destinationSize_.height
					   : (destinationSize_.height + 1) / 2;
		if (destination.plane(i).size() <
		    destination.stride(i) * (rows - 1) + destinationSize_.width) {
			LOG(YUV, Error) << "Destination plane " << i
					<< " too small: "
					<< destination.plane(i).size();
			return false;
		}
	}

	return true;
}

void PostProcessorYuv::calculateLengths(const StreamConfiguration &inCfg,
					const StreamConfiguration &outCfg)
{
	sourceSize_ = inCfg.size;
	destinationSize_ = outCfg.size;

	const PixelFormatInfo &info = PixelFormatInfo::info(inCfg.pixelFormat);
	for (unsigned int i = 0; i < info.numPlanes() && i < 2; i++) {
		sourceStride_[i] = inCfg.stride;
		sourceLength_[i] = info.planeSize(sourceSize_.height, i,
						  sourceStride_[i]);
	}
}
