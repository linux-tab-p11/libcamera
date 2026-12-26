/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Local tone mapping of hardware ISPs
 */

#pragma once

#include <array>
#include <vector>

#include <linux/qcom/camss-config.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Ltm : public Algorithm
{
public:
	Ltm() = default;
	~Ltm() = default;

	/*
	 * The settings of the hardware: module flags, RGB to Y weights,
	 * interpolation configuration and the packed lookup tables
	 */
	struct Settings {
		uint8_t flags;
		std::array<uint8_t, 4> rgb2y;
		std::array<uint16_t, 2> ipCfg;
		uint16_t dcMinStep;
		std::array<uint32_t, CAMSS_LTM_LUT_SIZE_V1_5> lut;
	};

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Params *params) override;

private:
	struct Region {
		float luxMin;
		float luxMax;
		Settings values;
	};

	std::vector<Region> regions_;
	int current_ = -1;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
