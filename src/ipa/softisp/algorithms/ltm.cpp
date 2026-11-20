/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Local tone mapping of hardware ISPs
 */

#include "ltm.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspLtm)

/**
 * \class Ltm
 * \brief Local tone mapping
 *
 * Hardware ISPs like the OPE of the Qualcomm CAMSS lift the shadows and
 * compress the highlights locally, from a grid of the luminance of the
 * previous frame that they collect themselves. The tuning data holds the
 * settings, in the units of the hardware, for ranges of the lux index of the
 * Qualcomm camera stack; the lux index is estimated from the exposure.
 *
 * The grid holds nine increasing luminance levels per node. Over nearly
 * flat areas they bunch together and the hardware turns small gradients into
 * visible steps: dc_min_step, in levels of 10 bits, sets the minimum
 * difference between them, for the driver to spread them (0 leaves them as
 * collected).
 *
 * \code{.yaml}
 * - Ltm:
 *     dc_min_step: 64
 *     regions:
 *       - lux: [ 1, 160 ]
 *         flags: 3
 *         rgb2y: [ 8, 16, 8, 32 ]
 *         ip_cfg: [ 128, 1023 ]
 *         lut: [ ... ]		# 248 words
 * \endcode
 *
 * The CPU debayer doesn't implement it.
 */

namespace {

/*
 * Lux index of the Qualcomm camera stack, from the exposure: steps of 3% of
 * the exposure time and analogue gain product, 0 at 1/30 s and 1x.
 */
float luxIndex(double exposureUs, double gain)
{
	return std::log(std::max(exposureUs * gain, 1.0) / 33333.0) / std::log(1.03) + 233.7f;
}

constexpr float kHysteresis = 10.0f;

} /* namespace */

int Ltm::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	const uint16_t dcMinStep = tuningData["dc_min_step"].get<uint16_t>(0);

	for (const auto &node : tuningData["regions"].asList()) {
		Region region;
		DebayerParams::Ltm &v = region.values;

		std::vector<float> lux =
			node["lux"].get<std::vector<float>>().value_or(std::vector<float>{});
		std::vector<uint32_t> rgb2y =
			node["rgb2y"].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});
		std::vector<uint32_t> ip =
			node["ip_cfg"].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});
		std::vector<uint32_t> lut =
			node["lut"].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});

		if (lux.size() != 2 || rgb2y.size() != 4 || ip.size() != 2 ||
		    lut.size() != DebayerParams::kLtmLutSize) {
			LOG(IPASoftIspLtm, Error) << "Invalid region";
			return -EINVAL;
		}

		region.luxMin = lux[0];
		region.luxMax = lux[1];
		v.flags = node["flags"].get<uint32_t>(0);
		std::copy(rgb2y.begin(), rgb2y.end(), v.rgb2y.begin());
		std::copy(ip.begin(), ip.end(), v.ipCfg.begin());
		v.dcMinStep = dcMinStep;
		std::copy(lut.begin(), lut.end(), v.lut.begin());
		regions_.push_back(std::move(region));
	}

	if (regions_.empty()) {
		LOG(IPASoftIspLtm, Error) << "No regions";
		return -EINVAL;
	}

	std::sort(regions_.begin(), regions_.end(),
		  [](const Region &a, const Region &b) { return a.luxMin < b.luxMin; });

	return 0;
}

void Ltm::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	const double exposureUs = context.configuration.agc.lineDuration.get<std::micro>() *
				  context.activeState.agc.exposure;
	const float lux = luxIndex(exposureUs, context.activeState.agc.again);

	/* The region of the lux index, the nearest one between two */
	int best = 0;
	float bestDist = INFINITY;
	for (unsigned int i = 0; i < regions_.size(); i++) {
		float dist = lux < regions_[i].luxMin ? regions_[i].luxMin - lux
			   : lux > regions_[i].luxMax ? lux - regions_[i].luxMax : 0.0f;
		if (static_cast<int>(i) == current_)
			dist = std::max(dist - kHysteresis, 0.0f);
		if (dist < bestDist) {
			bestDist = dist;
			best = i;
		}
	}

	if (best != current_)
		LOG(IPASoftIspLtm, Debug) << "Lux index " << lux << ", region " << best;
	current_ = best;

	params->ltmEnabled = true;
	params->ltm = regions_[best].values;
}

REGISTER_IPA_ALGORITHM(Ltm, "Ltm")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
