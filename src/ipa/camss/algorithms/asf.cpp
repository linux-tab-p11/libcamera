/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Adaptive spatial filter (sharpening) of hardware ISPs
 */

#include "asf.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssAsf)

/**
 * \class Asf
 * \brief Adaptive spatial filter
 *
 * Hardware ISPs like the OPE of the Qualcomm CAMSS sharpen the luma with an
 * adaptive spatial filter: the difference between a sharpening and a low
 * pass kernel, scaled through lookup tables indexed by the local activity.
 * The tuning data holds the settings, in the units of the hardware
 * registers, for ranges of analogue gain; the settings are interpolated
 * linearly between the ranges.
 *
 * \code{.yaml}
 * - Asf:
 *     radial_anchor: [ 1638, 2458, 3277, 4096 ]	# Q12 of the far corner
 *     regions:
 *       - gain: [ 1.0, 1.2 ]
 *         strength: 0
 *         sharpen_coeff: [ 0, 0, 0, -1, -2, -25, -86, -173, -180, 1968 ]
 *         ...
 *         lut: [ [ ... ], ... ]	# 8 tables of 256 entries
 * \endcode
 */

namespace {

using Settings = Asf::Settings;

constexpr float kGainThreshold = 0.05f;

template<typename T, size_t N>
void lerp(std::array<T, N> &r, const std::array<T, N> &a, const std::array<T, N> &b, float w)
{
	for (size_t i = 0; i < N; i++)
		r[i] = static_cast<T>(std::lround(a[i] + (static_cast<float>(b[i]) - a[i]) * w));
}

template<typename T>
void lerp(T &r, T a, T b, float w)
{
	r = static_cast<T>(std::lround(a + (static_cast<float>(b) - a) * w));
}

Settings blend(const Settings &a, const Settings &b, float w)
{
	/* Mode and flags switch at the middle */
	Settings r = w < 0.5f ? a : b;

	lerp(r.strength, a.strength, b.strength, w);
	lerp(r.lumaTarget, a.lumaTarget, b.lumaTarget, w);
	lerp(r.gainCap, a.gainCap, b.gainCap, w);
	lerp(r.medianBlendUpper, a.medianBlendUpper, b.medianBlendUpper, w);
	lerp(r.medianBlendLower, a.medianBlendLower, b.medianBlendLower, w);
	lerp(r.activityClampThreshold, a.activityClampThreshold, b.activityClampThreshold, w);
	lerp(r.clampUpper, a.clampUpper, b.clampUpper, w);
	lerp(r.clampLower, a.clampLower, b.clampLower, w);
	lerp(r.sharpenCoeff, a.sharpenCoeff, b.sharpenCoeff, w);
	lerp(r.lpfCoeff, a.lpfCoeff, b.lpfCoeff, w);
	lerp(r.contrastCoeff, a.contrastCoeff, b.contrastCoeff, w);
	lerp(r.activityCf, a.activityCf, b.activityCf, w);
	lerp(r.gainCf, a.gainCf, b.gainCf, w);
	for (unsigned int i = 0; i < CAMSS_ASF_LUTS_V3_2; i++)
		lerp(r.lut[i], a.lut[i], b.lut[i], w);

	return r;
}

template<typename T, size_t N>
int readArray(const ValueNode &node, const char *key, std::array<T, N> &out)
{
	std::vector<int32_t> values =
		node[key].get<std::vector<int32_t>>().value_or(std::vector<int32_t>{});
	if (values.size() != N) {
		LOG(IPACamssAsf, Error)
			<< "Invalid '" << key << "': expected " << N
			<< " values, got " << values.size();
		return -EINVAL;
	}
	for (size_t i = 0; i < N; i++)
		out[i] = static_cast<T>(values[i]);
	return 0;
}

template<typename T>
int readScalar(const ValueNode &node, const char *key, T &out)
{
	std::optional<int32_t> value = node[key].get<int32_t>();
	if (!value) {
		LOG(IPACamssAsf, Error) << "Missing '" << key << "'";
		return -EINVAL;
	}
	out = static_cast<T>(*value);
	return 0;
}

} /* namespace */

int Asf::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	std::array<uint16_t, 4> anchors;
	if (readArray(tuningData, "radial_anchor", anchors))
		return -EINVAL;

	for (const auto &node : tuningData["regions"].asList()) {
		Region region;
		Settings &v = region.values;

		std::vector<float> gain =
			node["gain"].get<std::vector<float>>().value_or(std::vector<float>{});
		if (gain.size() != 2 || gain[0] > gain[1]) {
			LOG(IPACamssAsf, Error) << "Invalid 'gain' range";
			return -EINVAL;
		}
		region.gainMin = gain[0];
		region.gainMax = gain[1];

		if (readScalar(node, "mode", v.mode) ||
		    readScalar(node, "strength", v.strength) ||
		    readScalar(node, "luma_target", v.lumaTarget) ||
		    readScalar(node, "gain_cap", v.gainCap) ||
		    readScalar(node, "median_blend_upper", v.medianBlendUpper) ||
		    readScalar(node, "median_blend_lower", v.medianBlendLower) ||
		    readScalar(node, "activity_clamp_threshold", v.activityClampThreshold) ||
		    readScalar(node, "clamp_upper", v.clampUpper) ||
		    readScalar(node, "clamp_lower", v.clampLower) ||
		    readArray(node, "nz_flags", v.nzFlags) ||
		    readArray(node, "sharpen_coeff", v.sharpenCoeff) ||
		    readArray(node, "lpf_coeff", v.lpfCoeff) ||
		    readArray(node, "contrast_coeff", v.contrastCoeff) ||
		    readArray(node, "activity_cf", v.activityCf) ||
		    readArray(node, "gain_cf", v.gainCf))
			return -EINVAL;

		const ValueNode &luts = node["lut"];
		if (luts.size() != CAMSS_ASF_LUTS_V3_2) {
			LOG(IPACamssAsf, Error) << "Expected " << CAMSS_ASF_LUTS_V3_2 << " LUTs";
			return -EINVAL;
		}
		unsigned int i = 0;
		for (const auto &lut : luts.asList()) {
			std::vector<int32_t> values =
				lut.get<std::vector<int32_t>>().value_or(std::vector<int32_t>{});
			if (values.size() != CAMSS_ASF_LUT_SIZE_V3_2) {
				LOG(IPACamssAsf, Error) << "Invalid LUT " << i;
				return -EINVAL;
			}
			for (unsigned int k = 0; k < CAMSS_ASF_LUT_SIZE_V3_2; k++)
				v.lut[i][k] = static_cast<uint8_t>(std::clamp(values[k], 0, 255));
			i++;
		}

		v.radialAnchor = anchors;
		regions_.push_back(region);
	}

	if (regions_.empty()) {
		LOG(IPACamssAsf, Error) << "No regions";
		return -EINVAL;
	}

	std::sort(regions_.begin(), regions_.end(),
		  [](const Region &a, const Region &b) { return a.gainMin < b.gainMin; });

	return 0;
}

void Asf::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  Params *params)
{
	float gain = static_cast<float>(frameContext.sensor.gain);

	if (!valid_ || std::abs(gain - lastGain_) >= kGainThreshold * lastGain_) {
		size_t i = 0;
		float w = 0.0f;

		while (i + 1 < regions_.size() && gain > regions_[i].gainMax) {
			if (gain < regions_[i + 1].gainMin) {
				w = (gain - regions_[i].gainMax) /
				    std::max(regions_[i + 1].gainMin - regions_[i].gainMax, 1e-3f);
				break;
			}
			i++;
		}

		current_ = w > 0.0f ? blend(regions_[i].values, regions_[i + 1].values, w)
				    : regions_[i].values;
		lastGain_ = gain;
		valid_ = true;
	}

	const Settings &v = current_;
	auto asf = params->ope.block<CamssBlocks::AsfV3_2>();

	asf.setEnabled(true);
	asf->enable = 1;
	asf->mode = v.mode;
	asf->strength = v.strength;
	asf->luma_target = v.lumaTarget;
	asf->gain_cap = v.gainCap;
	asf->median_blend_upper = v.medianBlendUpper;
	asf->median_blend_lower = v.medianBlendLower;
	asf->activity_clamp_threshold = v.activityClampThreshold;
	asf->clamp_upper = v.clampUpper;
	asf->clamp_lower = v.clampLower;
	std::copy(v.nzFlags.begin(), v.nzFlags.end(), asf->nz_flags);
	std::copy(v.sharpenCoeff.begin(), v.sharpenCoeff.end(), asf->sharpen_coeff);
	std::copy(v.lpfCoeff.begin(), v.lpfCoeff.end(), asf->lpf_coeff);
	std::copy(v.contrastCoeff.begin(), v.contrastCoeff.end(), asf->contrast_coeff);
	std::copy(v.radialAnchor.begin(), v.radialAnchor.end(), asf->radial_anchor);
	std::copy(v.activityCf.begin(), v.activityCf.end(), asf->activity_cf);
	std::copy(v.gainCf.begin(), v.gainCf.end(), asf->gain_cf);
	for (unsigned int i = 0; i < CAMSS_ASF_LUTS_V3_2; i++)
		std::copy(v.lut[i].begin(), v.lut[i].end(), asf->lut[i]);
}

REGISTER_IPA_ALGORITHM(Asf, "Asf")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
