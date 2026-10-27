/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2021, Google Inc.
 *
 * Post Processor using libyuv
 */

#pragma once

#include "../post_processor.h"

#include <vector>

#include <libcamera/geometry.h>
#include <libcamera/pixel_format.h>

class PostProcessorYuv : public PostProcessor
{
public:
	PostProcessorYuv() = default;

	int configure(const libcamera::StreamConfiguration &incfg,
		      const libcamera::StreamConfiguration &outcfg) override;
	void process(Camera3RequestDescriptor::StreamBuffer *streamBuffer) override;

private:
	bool isValidBuffers(const libcamera::FrameBuffer &source,
			    const CameraBuffer &destination) const;
	void calculateLengths(const libcamera::StreamConfiguration &inCfg,
			      const libcamera::StreamConfiguration &outCfg);

	int convertRgb(const uint8_t *src, unsigned int srcStride,
		       CameraBuffer *destination);

	libcamera::PixelFormat sourceFormat_;
	/* Centre of the source with the destination's aspect ratio */
	libcamera::Rectangle crop_;
	/* NV12 at the source size, when converting and scaling */
	std::vector<uint8_t> scratch_;
	libcamera::Size sourceSize_;
	libcamera::Size destinationSize_;
	unsigned int sourceLength_[2] = {};
	unsigned int destinationLength_[2] = {};
	unsigned int sourceStride_[2] = {};
	unsigned int destinationStride_[2] = {};
};
