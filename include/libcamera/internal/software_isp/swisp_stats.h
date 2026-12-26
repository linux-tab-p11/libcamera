/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 *
 * Statistics data format used by the software ISP and software IPA
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/vector.h"

namespace libcamera {

/**
 * \brief Statistics for the Software ISP
 *
 * The software ISP computes two types of statistics:
 *
 * - The accumulator counts the number of non-saturated pixels and sums their
 *   R, G and B channels individually. Pixels that have any saturated channel
 *   are skipped as they don't provide accurate colour information due to
 *   clipping.
 *
 * - The histogram groups pixels in bins based on their luminance and counts
 *   the number of pixels in each bin. Saturated pixels are included.
 *
 * The value types are large enough to not overflow. Should they still overflow
 * for some reason, no check is performed and they wrap around.
 */
struct SwIspStats {
	/**
	 * \brief True if the statistics buffer contains valid data, false if
	 *        no statistics were generated for this frame
	 */
	bool valid;
	/**
	 * \brief Sums of colour channels of all the unsaturated pixels
	 */
	RGB<uint64_t> sum_;
	/**
	 * \brief Number of unsaturated pixels accumulated in \a sum_
	 */
	uint64_t numPixels_;
	/**
	 * \brief Sum of the absolute differences of the green values of
	 * horizontally adjacent sampled blocks, a measure of the image
	 * sharpness for autofocus. Saturated blocks are left out.
	 */
	uint64_t sharpness_;
	/**
	 * \brief Maximum number of entries in awbRegionSums
	 */
	static constexpr unsigned int kAwbRegionsMax = 256;
	/**
	 * \brief Sums of the colour channels of the unsaturated regions of the
	 * white balance grid of a hardware ISP, in the scale of \a sum_, for
	 * the algorithms that select regions. Empty when awbRegionCount is zero.
	 */
	std::array<RGB<uint64_t>, kAwbRegionsMax> awbRegionSums;
	/**
	 * \brief Number of pixels of each entry of awbRegionSums
	 */
	std::array<uint32_t, kAwbRegionsMax> awbRegionPixels;
	/**
	 * \brief Number of valid entries in awbRegionSums
	 */
	unsigned int awbRegionCount;
	/**
	 * \brief Number of bins in the yHistogram
	 */
	static constexpr unsigned int kYHistogramSize = 64;
	/**
	 * \brief Type of the histogram.
	 */
	using Histogram = std::array<uint32_t, kYHistogramSize>;
	/**
	 * \brief A histogram of luminance values of all the sampled pixels
	 */
	Histogram yHistogram;
	/**
	 * \brief Maximum number of entries in rowSums
	 */
	static constexpr unsigned int kRowSumsSize = 256;
	/**
	 * \brief Luminance sums of rows of the frame, from the top, to detect
	 * the flicker of the lights. Empty when rowSumsCount is zero.
	 */
	std::array<uint32_t, kRowSumsSize> rowSums;
	/**
	 * \brief Number of valid entries in rowSums
	 */
	unsigned int rowSumsCount;
	/**
	 * \brief Sensor lines from one entry of rowSums to the next
	 */
	unsigned int rowSumsLines;
	/**
	 * \brief Sequence number of the frame of rowSums
	 */
	uint32_t rowSumsSequence;
	/**
	 * \brief Timestamp of the frame of rowSums, in nanoseconds
	 */
	uint64_t rowSumsTimestamp;
	/**
	 * \brief Size of the grid of the tintless statistics
	 */
	static constexpr unsigned int kTintlessGridWidth = 32;
	static constexpr unsigned int kTintlessGridHeight = 24;
	static constexpr unsigned int kTintlessRegions = kTintlessGridWidth * kTintlessGridHeight;
	/**
	 * \brief True if the tintless statistics are valid
	 */
	bool tintlessValid;
	/**
	 * \brief Means of the colour channels of the regions of a grid over
	 * the frame, before the lens shading correction, black level included,
	 * on 8 bits, row-major. A mean of zero marks a region with saturated
	 * pixels.
	 */
	std::array<RGB<float>, kTintlessRegions> tintless;
	/**
	 * \brief Centre of the first region and distance between the centres
	 * of the regions, relative to the frame size
	 */
	float tintlessX0, tintlessY0, tintlessStepX, tintlessStepY;
	/**
	 * \brief Zones of the phase detection (PD) profiles, over the frame
	 */
	static constexpr unsigned int kPdafZonesX = 3;
	static constexpr unsigned int kPdafZonesY = 3;
	/**
	 * \brief Maximum PD samples in a period of 16x16 pixels, and periods
	 * across a zone
	 */
	static constexpr unsigned int kPdafMaxTileSamples = 8;
	static constexpr unsigned int kPdafMaxLength = 128;
	/**
	 * \brief True if the PD profiles are valid
	 */
	bool pdafValid;
	/**
	 * \brief Sequence number of the frame of the PD profiles
	 */
	uint32_t pdafSequence;
	/**
	 * \brief PD samples in each period of 16x16 pixels: pdafTileRows lines
	 * of pdafTileCols samples
	 */
	unsigned int pdafTileRows, pdafTileCols;
	/**
	 * \brief Periods of 16 pixels across a zone, the length of a profile
	 */
	unsigned int pdafLength;
	/**
	 * \brief Size of the frame of the zones, out of the sensor; the
	 * autofocus windows come in its coordinates
	 */
	unsigned int pdafFrameWidth, pdafFrameHeight;
	/**
	 * \brief PD profiles: for each zone (row-major) and each sample of the
	 * period (row-major), the mean of that sample over the periods of a
	 * column of the zone, one value per period, black level included
	 */
	std::array<float, kPdafZonesX * kPdafZonesY * kPdafMaxTileSamples * kPdafMaxLength> pdaf;
};

} /* namespace libcamera */
