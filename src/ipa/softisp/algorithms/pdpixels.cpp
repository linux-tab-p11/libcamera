/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Phase detection pixel correction
 */

#include "pdpixels.h"

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspPdPixels)

/**
 * \class PdPixels
 * \brief Correct the phase detection autofocus pixels of the sensor
 *
 * Sensors with phase detection autofocus have partly masked pixels spread over
 * the pixel array, which show as a grid of dots in the image. The tuning data
 * gives their positions within a pattern repeated over the pixel array, in
 * the frame orientation, and the debayer replaces them with the mean of their
 * same colour horizontal neighbours. They are only present in the sensor
 * modes without binning.
 *
 * \code{.yaml}
 * - PdPixels:
 *     period: [ 16, 16 ]
 *     pixels: [ [ 10, 1 ], [ 10, 5 ], [ 2, 9 ], [ 2, 13 ] ]	# x, y
 * \endcode
 */

int PdPixels::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	std::vector<unsigned int> period =
		tuningData["period"].get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
	if (period.size() != 2 || !period[0] || !period[1] ||
	    period[0] > UINT16_MAX || period[1] > UINT16_MAX) {
		LOG(IPASoftIspPdPixels, Error) << "Invalid 'period'";
		return -EINVAL;
	}

	periodWidth_ = period[0];
	periodHeight_ = period[1];

	for (const auto &pixel : tuningData["pixels"].asList()) {
		std::vector<unsigned int> xy =
			pixel.get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
		if (xy.size() != 2 || xy[0] >= periodWidth_ || xy[1] >= periodHeight_) {
			LOG(IPASoftIspPdPixels, Error) << "Invalid pixel position";
			return -EINVAL;
		}
		pixels_.emplace_back(xy[0], xy[1]);
	}

	if (pixels_.empty() || pixels_.size() > DebayerParams::kPdMaxPixels) {
		LOG(IPASoftIspPdPixels, Error) << "Invalid number of pixels";
		return -EINVAL;
	}

	return 0;
}

void PdPixels::prepare([[maybe_unused]] IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       DebayerParams *params)
{
	params->pdEnabled = true;
	params->pdPeriodWidth = periodWidth_;
	params->pdPeriodHeight = periodHeight_;
	params->pdCount = pixels_.size();
	for (unsigned int i = 0; i < pixels_.size(); i++) {
		params->pdX[i] = pixels_[i].first;
		params->pdY[i] = pixels_[i].second;
	}
}

REGISTER_IPA_ALGORITHM(PdPixels, "PdPixels")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
