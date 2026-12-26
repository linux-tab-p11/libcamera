/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Adaptive spatial filter (sharpening) of hardware ISPs
 */

#pragma once

#include <array>
#include <vector>

#include <linux/qcom/camss-config.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Asf : public Algorithm
{
public:
	Asf() = default;
	~Asf() = default;

	/* The settings of the hardware, in the units of its registers */
	struct Settings {
		uint8_t mode, strength;
		uint8_t lumaTarget, gainCap;
		uint8_t medianBlendUpper, medianBlendLower;
		uint8_t activityClampThreshold;
		int16_t clampUpper, clampLower;
		std::array<uint8_t, 8> nzFlags;
		std::array<int16_t, 10> sharpenCoeff, lpfCoeff;
		std::array<uint8_t, 5> contrastCoeff;
		std::array<uint16_t, 4> radialAnchor, activityCf, gainCf;
		std::array<std::array<uint8_t, CAMSS_ASF_LUT_SIZE_V3_2>, CAMSS_ASF_LUTS_V3_2> lut;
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
