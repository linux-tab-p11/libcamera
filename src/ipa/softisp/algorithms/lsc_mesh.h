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
	/* Gains of the R, Gr, Gb and B channels */
	using Tables = std::array<std::vector<float>, 4>;

	/* Tables for a range of colour temperatures */
	struct Set {
		unsigned int ctMin;
		unsigned int ctMax;
		Tables gains;
	};

	/* Sets for a range of analogue gains */
	struct Level {
		float gainMin;
		float gainMax;
		std::vector<Set> sets;
	};

	int parseTables(const ValueNode &node, float strength, Tables &tables) const;
	int parseLevel(const ValueNode &node, float strength, Level &level) const;
	void interpolateCt(const Level &level, unsigned int ct, Tables &out) const;

	unsigned int gridWidth_;
	unsigned int gridHeight_;
	std::vector<Level> levels_;

	Tables current_;
	unsigned int lastCt_ = 0;
	float lastGain_ = 0.0f;
	bool valid_ = false;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
