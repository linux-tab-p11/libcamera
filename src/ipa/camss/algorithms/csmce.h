/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Chroma suppression and memory colours of hardware ISPs
 */

#pragma once

#include <array>

#include <linux/qcom/camss-config.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Csmce : public Algorithm
{
public:
	Csmce() = default;
	~Csmce() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Params *params) override;

private:
	std::array<uint32_t, CAMSS_CSMCE_REGS_V1_1> cfg_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
