/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Chroma suppression and memory colours of hardware ISPs
 */

#pragma once

#include <array>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Csmce : public Algorithm
{
public:
	Csmce() = default;
	~Csmce() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	std::array<uint32_t, DebayerParams::kCsmceRegs> cfg_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
