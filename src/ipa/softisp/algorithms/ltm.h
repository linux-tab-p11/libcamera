/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Local tone mapping of hardware ISPs
 */

#pragma once

#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Ltm : public Algorithm
{
public:
	Ltm() = default;
	~Ltm() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	struct Region {
		float luxMin;
		float luxMax;
		DebayerParams::Ltm values;
	};

	std::vector<Region> regions_;
	int current_ = -1;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
