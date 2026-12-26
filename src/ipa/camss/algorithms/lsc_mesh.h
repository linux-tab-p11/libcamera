/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#pragma once

#include <array>
#include <vector>

#include <linux/qcom/camss-config.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class LscMesh : public Algorithm
{
public:
	LscMesh() = default;
	~LscMesh() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Params *params) override;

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
	void sampleMesh(IPAContext &context);

	unsigned int gridWidth_;
	unsigned int gridHeight_;
	std::vector<Level> levels_;

	Tables current_;

	/* Grid channel (R, Gr, Gb, B) of each 2x2 position of the frames */
	std::array<unsigned int, 4> channel_;
	bool hflip_;
	bool vflip_;

	/* Gains of the tables at the nodes of the VFE mesh, by 2x2 position */
	std::array<std::array<float, CAMSS_LSC_MESH_SIZE_V3_5>, 4> base_;

	/* Gains of the VFE mesh, Q10 by 2x2 position, and whether it got them */
	std::array<std::array<uint16_t, CAMSS_LSC_MESH_SIZE_V3_5>, 4> mesh_{};
	bool meshQueued_;
	unsigned int lastCt_ = 0;
	float lastGain_ = 0.0f;
	bool valid_ = false;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
