/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Simple image thumbnailer
 */

#include "thumbnailer.h"

#include <span>
#include <libyuv/convert_from_argb.h>
#include <libyuv/scale_argb.h>

#include <libcamera/base/log.h>

#include <libcamera/formats.h>

#include "libcamera/internal/mapped_framebuffer.h"

using namespace libcamera;

LOG_DEFINE_CATEGORY(Thumbnailer)

Thumbnailer::Thumbnailer()
	: valid_(false)
{
}

void Thumbnailer::configure(const Size &sourceSize, PixelFormat pixelFormat,
			    unsigned int stride)
{
	sourceSize_ = sourceSize;
	stride_ = stride;
	pixelFormat_ = pixelFormat;

	rgb_ = pixelFormat_ == formats::XBGR8888 ||
	       pixelFormat_ == formats::ABGR8888;
	if (pixelFormat_ != formats::NV12 && !rgb_) {
		LOG(Thumbnailer, Error)
			<< "Failed to configure: Pixel Format "
			<< pixelFormat_ << " unsupported.";
		return;
	}

	valid_ = true;
}

/* RGB of the software ISP: scale with libyuv, then convert to NV12 */
void Thumbnailer::createThumbnailRgb(const MappedFrameBuffer &frame,
				     const Size &targetSize,
				     std::vector<unsigned char> *destination)
{
	const unsigned int sw = sourceSize_.width;
	const unsigned int sh = sourceSize_.height;
	const unsigned int tw = targetSize.width;
	const unsigned int th = targetSize.height;
	const std::span<uint8_t> plane = frame.planes()[0];
	const unsigned int stride = plane.size() / sh;

	if (frame.planes().size() != 1 || stride < sw * 4) {
		LOG(Thumbnailer, Error) << "Invalid RGB source buffer";
		return;
	}

	std::vector<uint8_t> scaled(tw * th * 4);
	if (libyuv::ARGBScale(plane.data(), stride, sw, sh,
			      scaled.data(), tw * 4, tw, th,
			      libyuv::FilterMode::kFilterBilinear))
		return;

	destination->resize(tw * th + tw * th / 2);
	unsigned char *dst = destination->data();
	if (libyuv::ABGRToNV12(scaled.data(), tw * 4, dst, tw, dst + tw * th, tw,
			       tw, th))
		destination->clear();
}

void Thumbnailer::createThumbnail(const FrameBuffer &source,
				  const Size &targetSize,
				  std::vector<unsigned char> *destination)
{
	MappedFrameBuffer frame(&source, MappedFrameBuffer::MapFlag::Read);
	if (!frame.isValid()) {
		LOG(Thumbnailer, Error)
			<< "Failed to map FrameBuffer : "
			<< strerror(frame.error());
		return;
	}

	if (!valid_) {
		LOG(Thumbnailer, Error) << "Config is unconfigured or invalid.";
		return;
	}

	if (rgb_) {
		createThumbnailRgb(frame, targetSize, destination);
		return;
	}

	const unsigned int sw = stride_ ? stride_ : sourceSize_.width;
	const unsigned int sh = sourceSize_.height;
	const unsigned int tw = targetSize.width;
	const unsigned int th = targetSize.height;
	const unsigned int swidth = sourceSize_.width;

	ASSERT(frame.planes().size() == 2);
	ASSERT(tw % 2 == 0 && th % 2 == 0);

	/* Image scaling block implementing nearest-neighbour algorithm. */
	unsigned char *src = frame.planes()[0].data();
	unsigned char *srcC = frame.planes()[1].data();
	unsigned char *srcCb, *srcCr;
	unsigned char *dstY, *srcY;

	size_t dstSize = (th * tw) + ((th / 2) * tw);
	destination->resize(dstSize);
	unsigned char *dst = destination->data();
	unsigned char *dstC = dst + th * tw;

	for (unsigned int y = 0; y < th; y += 2) {
		unsigned int sourceY = (sh * y + th / 2) / th;

		dstY = dst + y * tw;
		srcY = src + sw * sourceY;
		srcCb = srcC + (sourceY / 2) * sw + 0;
		srcCr = srcC + (sourceY / 2) * sw + 1;

		for (unsigned int x = 0; x < tw; x += 2) {
			unsigned int sourceX = (swidth * x + tw / 2) / tw;

			dstY[x] = srcY[sourceX];
			dstY[tw + x] = srcY[sw + sourceX];
			dstY[x + 1] = srcY[sourceX + 1];
			dstY[tw + x + 1] = srcY[sw + sourceX + 1];

			dstC[(y / 2) * tw + x + 0] = srcCb[(sourceX / 2) * 2];
			dstC[(y / 2) * tw + x + 1] = srcCr[(sourceX / 2) * 2];
		}
	}
}
