/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Global tone mapping of hardware ISPs
 */

#include "gtm.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssGtm)

/**
 * \class Gtm
 * \brief Global tone mapping
 *
 * Hardware ISPs like the OPE of the Qualcomm CAMSS scale each linear RGB
 * pixel by a gain that depends on its level, along a curve of gains at
 * fixed knots. The curve is the extended Reinhard operator with an automatic
 * key, as in the histogram based tone mapping of the Qualcomm camera stack:
 * the log average of the luminance histogram, and its low and high ends, set
 * the scale of the scene; the operator compresses the highlights and lifts
 * the shadows towards a middle tone.
 *
 * \code{.yaml}
 * - Gtm:
 *     middle_tone: 0.12       # target of the key, on the output range
 *     strength: 1.0           # blend with the identity
 *     max_gain: 8.0
 *     temporal_weight: 0.92   # of the previous frames
 *     min_percentile: 0.0001
 *     max_percentile: 0.9999
 *     min_threshold: 128      # cap of the low end, levels of 12 bits
 *     white_point: 4095       # levels of 12 bits
 * \endcode
 */

namespace {

/* Knots of the curve, in levels of 12 bits (from 0 to 4096) */
constexpr std::array<uint16_t, CAMSS_GTM_KNOTS_V1_2> kKnots = {
	0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120,
	128, 136, 144, 152, 160, 168, 176, 184, 192, 200, 208, 216, 224, 232,
	240, 248, 256, 268, 288, 304, 328, 352, 380, 412, 448, 488, 536, 596,
	664, 744, 828, 928, 1032, 1152, 1276, 1412, 1560, 1716, 1880, 2056,
	2244, 2440, 2648, 2864, 3088, 3328, 3572, 3828, 4096,
};

constexpr float kLevels = 4096.0f;

} /* namespace */

int Gtm::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	middleTone_ = tuningData["middle_tone"].get<float>(0.12f);
	strength_ = std::clamp(tuningData["strength"].get<float>(1.0f), 0.0f, 1.0f);
	maxGain_ = tuningData["max_gain"].get<float>(8.0f);
	temporalWeight_ = std::clamp(tuningData["temporal_weight"].get<float>(0.92f), 0.0f, 0.99f);
	minPercentile_ = tuningData["min_percentile"].get<float>(0.0001f);
	maxPercentile_ = tuningData["max_percentile"].get<float>(0.9999f);
	minThreshold_ = tuningData["min_threshold"].get<float>(128.0f);
	whitePoint_ = std::max(tuningData["white_point"].get<float>(4095.0f), 4095.0f);
	outputMax_ = tuningData["output_max"].get<float>(kLevels);

	return 0;
}

int Gtm::configure([[maybe_unused]] IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	filterValid_ = false;
	curveValid_ = false;
	return 0;
}

void Gtm::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  [[maybe_unused]] ControlList &metadata)
{
	if (!stats || !stats->valid)
		return;

	const SwIspStats::Histogram &hist = stats->yHistogram;
	const unsigned int bins = hist.size();
	const float binWidth = kLevels / bins;
	const float black = context.configuration.blc.level * kLevels / 65536.0f;

	uint64_t total = 0;
	for (uint32_t count : hist)
		total += count;
	if (!total)
		return;

	/* Log average of the levels above black, and the low end */
	double logSum = 0.0;
	uint64_t cumulative = 0;
	float low = 0.0f;
	for (unsigned int i = 0; i < bins; i++) {
		const float centre = std::max((i + 0.5f) * binWidth - black, 1.0f);

		logSum += hist[i] * std::log(centre);
		cumulative += hist[i];
		if (cumulative < minPercentile_ * total)
			low = centre;
	}

	float key = std::exp(logSum / total);
	float minLevel = std::min(low, minThreshold_);
	const float maxLevel = whitePoint_;

	float a = middleTone_ *
		  std::exp2(2.0f * (2.0f * std::log(key + 1.0f) - std::log(minLevel + 1.0f) -
				    std::log(maxLevel + 1.0f)) /
			    (std::log(maxLevel + 1.0f) - std::log(minLevel + 1.0f)));

	/* Temporal filter of the scene scale */
	if (filterValid_) {
		key += (key_ - key) * temporalWeight_;
		a += (a_ - a) * temporalWeight_;
		minLevel += (min_ - minLevel) * temporalWeight_;
	}
	key_ = key;
	a_ = a;
	min_ = minLevel;
	filterValid_ = true;

	/* Extended Reinhard, as gains of the input levels */
	const float scale = a / key;
	const float white = scale * maxLevel;
	const float white2 = white * white;
	const float maxGain = maxGain_ * 1024.0f;

	for (unsigned int i = 0; i < gain_.size(); i++) {
		float gain;

		if (!kKnots[i]) {
			gain = outputMax_ * scale * 1024.0f;
		} else {
			const float l = scale * kKnots[i];
			gain = (l / white2 + 1.0f) * outputMax_ * l / (l + 1.0f) * 1024.0f / kKnots[i];
		}

		gain = gain * strength_ + (1.0f - strength_) * 1024.0f;
		gain_[i] = static_cast<uint16_t>(std::clamp(gain, 0.0f, std::min(maxGain, 65535.0f)));
	}

	curveValid_ = true;

	LOG(IPACamssGtm, Debug)
		<< "key " << key << " a " << a << " low " << minLevel
		<< " gain at key " << gain_[std::lower_bound(kKnots.begin(), kKnots.end(),
							   static_cast<uint16_t>(std::min(key, kLevels))) -
					   kKnots.begin()] / 1024.0f;
}

void Gtm::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  [[maybe_unused]] IPAFrameContext &frameContext,
		  Params *params)
{
	if (!curveValid_)
		return;

	auto gtm = params->ope.block<CamssBlocks::GtmV1_2>();

	gtm.setEnabled(true);
	std::copy(gain_.begin(), gain_.end(), gtm->gain);
}

REGISTER_IPA_ALGORITHM(Gtm, "Gtm")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
