/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#include "lsc_mesh.h"

#include <algorithm>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspLscMesh)

/**
 * \class LscMesh
 * \brief Lens shading correction from a static gain grid
 *
 * The tuning data holds a grid of gains for each Bayer channel, spanning the
 * whole sensor pixel array in the sensor native orientation (without flips):
 *
 * \code{.yaml}
 * - LscMesh:
 *     grid: [ 17, 13 ]	# width, height
 *     strength: 1.0	# optional, scales the correction
 *     r: [ ... ]	# width x height gains, row-major
 *     gr: [ ... ]
 *     gb: [ ... ]
 *     b: [ ... ]
 * \endcode
 *
 * The debayer maps every frame pixel to the pixel array and interpolates the
 * gains bilinearly.
 */

int LscMesh::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	std::vector<unsigned int> grid =
		tuningData["grid"].get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
	if (grid.size() != 2 || grid[0] < 2 || grid[1] < 2 ||
	    grid[0] > DebayerParams::kLscMaxGridSize ||
	    grid[1] > DebayerParams::kLscMaxGridSize) {
		LOG(IPASoftIspLscMesh, Error) << "Invalid 'grid' size";
		return -EINVAL;
	}

	gridWidth_ = grid[0];
	gridHeight_ = grid[1];

	const float strength = tuningData["strength"].get<float>(1.0f);

	static constexpr const char *channels[] = { "r", "gr", "gb", "b" };
	for (unsigned int c = 0; c < 4; c++) {
		std::vector<float> gains =
			tuningData[channels[c]].get<std::vector<float>>().value_or(std::vector<float>{});
		if (gains.size() != gridWidth_ * gridHeight_) {
			LOG(IPASoftIspLscMesh, Error)
				<< "Invalid '" << channels[c] << "' gains: expected "
				<< gridWidth_ * gridHeight_ << " values, got "
				<< gains.size();
			return -EINVAL;
		}

		for (float &gain : gains)
			gain = 1.0f + (std::max(gain, 0.0f) - 1.0f) * strength;

		gains_[c] = std::move(gains);
	}

	LOG(IPASoftIspLscMesh, Debug)
		<< "Lens shading grid " << gridWidth_ << "x" << gridHeight_
		<< ", strength " << strength;

	return 0;
}

void LscMesh::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	params->lscEnabled = true;
	params->lscGridWidth = gridWidth_;
	params->lscGridHeight = gridHeight_;
	for (unsigned int c = 0; c < 4; c++)
		std::copy(gains_[c].begin(), gains_[c].end(),
			  params->lscGains[c].begin());
}

REGISTER_IPA_ALGORITHM(LscMesh, "LscMesh")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
