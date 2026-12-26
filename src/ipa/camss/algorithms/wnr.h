/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Wavelet noise reduction of hardware ISPs
 */

#pragma once

#include <array>
#include <vector>

#include <linux/qcom/camss-config.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Wnr : public Algorithm
{
public:
	Wnr() = default;
	~Wnr() = default;

	/* The settings of the hardware, in the units of its registers */
	struct Settings {
		std::array<uint8_t, 3> lumaLayerEnable, lumaWeight;
		std::array<uint8_t, 3> lumaRadialEnable, lumaWeightRadialEnable;
		std::array<uint16_t, 3> lumaThreshold;
		std::array<uint32_t, 3> lumaNoiseInv;
		std::array<uint8_t, 4> chromaLayerEnable, chromaWeight, chromaFlag;
		std::array<uint8_t, 4> chromaRadialEnable, chromaWeightRadialEnable;
		std::array<std::array<uint16_t, 4>, 2> chromaThreshold;
		std::array<std::array<uint32_t, 4>, 2> chromaNoiseInv;
		std::array<uint16_t, 4> radialAnchor;
		std::array<uint8_t, 4> lumaStrengthCf, lumaWeightCf;
		std::array<uint8_t, 4> chromaStrengthCf, chromaWeightCf;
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
