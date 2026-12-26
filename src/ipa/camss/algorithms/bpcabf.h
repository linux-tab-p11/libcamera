/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Bad pixel correction and adaptive Bayer filter of hardware ISPs
 */

#pragma once

#include <array>
#include <vector>

#include <linux/qcom/camss-config.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class BpcAbf : public Algorithm
{
public:
	BpcAbf() = default;
	~BpcAbf() = default;

	/* The settings of the hardware, in the units of its registers */
	struct Settings {
		uint8_t bpcFmax, bpcFmin, bpcMaxShift, bpcMinShift;
		uint16_t bpcOffset;
		uint8_t fmax, fmin;
		uint16_t bpcFilterOffset, bccOffset, correctionThresh;
		uint16_t anchorLo, anchorGap;
		uint16_t rbLo, grgbLo;
		int16_t rbSlope, grgbSlope;
		uint8_t rbShift, grgbShift;
		bool hotPixelCorrectionDisable, coldPixelCorrectionDisable;
		bool sameChannelRecovery;
		std::array<uint8_t, 3> distanceKerRb, distanceKerGrgb;
		std::array<uint8_t, 4> curveOffset;
		std::array<uint16_t, CAMSS_ABF_NOISE_LUT_SIZE_V4_1> noiseLut;
	};

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Params *params) override;

private:
	struct Region {
		float gainMin;
		float gainMax;
		Settings values;
	};

	std::vector<Region> regions_;
	Settings current_;
	float lastGain_ = 0.0f;
	bool valid_ = false;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
