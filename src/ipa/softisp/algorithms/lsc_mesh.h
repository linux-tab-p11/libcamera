/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#pragma once

#include <array>
#include <vector>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class LscMesh : public Algorithm
{
public:
	LscMesh() = default;
	~LscMesh() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     DebayerParams *params) override;

private:
	unsigned int gridWidth_;
	unsigned int gridHeight_;
	/* R, Gr, Gb, B */
	std::array<std::vector<float>, 4> gains_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
