/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase detection pixels of a frame, from the CSI side to the ISP side
 */

#pragma once

#include <stdint.h>

#include <libcamera/base/span.h>

#include <libcamera/geometry.h>

namespace libcamera {

struct CamssPdafFrame {
	uint32_t sequence;
	/* PD samples: size.width per line, stride samples from a line to the next */
	Span<const uint16_t> samples;
	unsigned int stride;
	Size size;
	/* Kept lines and pixels in each period of 16 of the frame */
	unsigned int tileRows;
	unsigned int tileCols;
	/* The frame out of the sensor, which the PD samples cover */
	Size frameSize;
};

} /* namespace libcamera */
