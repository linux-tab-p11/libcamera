/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Simple image thumbnailer
 */

#pragma once

#include <libcamera/framebuffer.h>
#include <libcamera/formats.h>
#include <libcamera/geometry.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/mapped_framebuffer.h"

class Thumbnailer
{
public:
	Thumbnailer();

	void configure(const libcamera::Size &sourceSize,
		       libcamera::PixelFormat pixelFormat, unsigned int stride = 0);
	void createThumbnail(const libcamera::FrameBuffer &source,
			     const libcamera::Size &targetSize,
			     std::vector<unsigned char> *dest);
	/* Format of the thumbnail produced: always NV12 */
	libcamera::PixelFormat pixelFormat() const
	{
		return rgb_ ? libcamera::formats::NV12 : pixelFormat_;
	}

private:
	void createThumbnailRgb(const libcamera::MappedFrameBuffer &frame,
				const libcamera::Size &targetSize,
				std::vector<unsigned char> *dest);

	libcamera::PixelFormat pixelFormat_;
	libcamera::Size sourceSize_;

	bool valid_;
	unsigned int stride_ = 0;
	bool rgb_ = false;
};
