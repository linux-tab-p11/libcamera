/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase detection pixel correction
 */

#pragma once

#include <utility>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class PdPixels : public Algorithm
{
public:
	PdPixels() = default;
	~PdPixels() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	unsigned int periodWidth_;
	unsigned int periodHeight_;
	std::vector<std::pair<uint16_t, uint16_t>> pixels_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
