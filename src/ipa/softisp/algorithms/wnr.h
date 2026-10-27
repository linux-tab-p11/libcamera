/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Wavelet noise reduction of hardware ISPs
 */

#pragma once

#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Wnr : public Algorithm
{
public:
	Wnr() = default;
	~Wnr() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	struct Region {
		float gainMin;
		float gainMax;
		DebayerParams::Wnr values;
	};

	std::vector<Region> regions_;
	DebayerParams::Wnr current_;
	float lastGain_ = 0.0f;
	bool valid_ = false;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
