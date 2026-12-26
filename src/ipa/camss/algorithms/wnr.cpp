/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Wavelet noise reduction of hardware ISPs
 */

#include "wnr.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssWnr)

/**
 * \class Wnr
 * \brief Wavelet noise reduction
 *
 * Hardware ISPs like the OPE of the Qualcomm CAMSS filter the noise of the
 * luma and chroma planes in the wavelet domain. The tuning data holds the
 * settings, in the units of the hardware registers, for ranges of analogue
 * gain; the settings are interpolated linearly between the ranges.
 *
 * \code{.yaml}
 * - Wnr:
 *     radial_anchor: [ 1024, 1820, 2844, 4096 ]	# Q12 of the far corner
 *     regions:
 *       - gain: [ 1.0, 1.2 ]
 *         luma_layer_enable: [ 1, 1, 1 ]
 *         ...
 * \endcode
 */

namespace {

using Settings = Wnr::Settings;

constexpr float kGainThreshold = 0.05f;

template<typename T, size_t N>
void lerp(std::array<T, N> &r, const std::array<T, N> &a, const std::array<T, N> &b, float w)
{
	for (size_t i = 0; i < N; i++)
		r[i] = static_cast<T>(std::lround(a[i] + (static_cast<float>(b[i]) - a[i]) * w));
}

Settings blend(const Settings &a, const Settings &b, float w)
{
	/* Enables and flags switch at the middle */
	Settings r = w < 0.5f ? a : b;

	lerp(r.lumaWeight, a.lumaWeight, b.lumaWeight, w);
	lerp(r.lumaThreshold, a.lumaThreshold, b.lumaThreshold, w);
	lerp(r.lumaNoiseInv, a.lumaNoiseInv, b.lumaNoiseInv, w);
	lerp(r.chromaWeight, a.chromaWeight, b.chromaWeight, w);
	for (unsigned int c = 0; c < 2; c++) {
		lerp(r.chromaThreshold[c], a.chromaThreshold[c], b.chromaThreshold[c], w);
		lerp(r.chromaNoiseInv[c], a.chromaNoiseInv[c], b.chromaNoiseInv[c], w);
	}
	lerp(r.lumaStrengthCf, a.lumaStrengthCf, b.lumaStrengthCf, w);
	lerp(r.lumaWeightCf, a.lumaWeightCf, b.lumaWeightCf, w);
	lerp(r.chromaStrengthCf, a.chromaStrengthCf, b.chromaStrengthCf, w);
	lerp(r.chromaWeightCf, a.chromaWeightCf, b.chromaWeightCf, w);

	return r;
}

template<typename T, size_t N>
int readArray(const ValueNode &node, const char *key, std::array<T, N> &out)
{
	std::vector<uint32_t> values =
		node[key].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});
	if (values.size() != N) {
		LOG(IPACamssWnr, Error)
			<< "Invalid '" << key << "': expected " << N
			<< " values, got " << values.size();
		return -EINVAL;
	}
	for (size_t i = 0; i < N; i++)
		out[i] = static_cast<T>(values[i]);
	return 0;
}

} /* namespace */

int Wnr::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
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
			LOG(IPACamssWnr, Error) << "Invalid 'gain' range";
			return -EINVAL;
		}
		region.gainMin = gain[0];
		region.gainMax = gain[1];

		std::array<uint16_t, 4> thr1, thr2;
		std::array<uint32_t, 4> inv1, inv2;
		if (readArray(node, "luma_layer_enable", v.lumaLayerEnable) ||
		    readArray(node, "luma_weight", v.lumaWeight) ||
		    readArray(node, "luma_radial_enable", v.lumaRadialEnable) ||
		    readArray(node, "luma_weight_radial_enable", v.lumaWeightRadialEnable) ||
		    readArray(node, "luma_threshold", v.lumaThreshold) ||
		    readArray(node, "luma_noise_inv", v.lumaNoiseInv) ||
		    readArray(node, "chroma_layer_enable", v.chromaLayerEnable) ||
		    readArray(node, "chroma_weight", v.chromaWeight) ||
		    readArray(node, "chroma_flag", v.chromaFlag) ||
		    readArray(node, "chroma_radial_enable", v.chromaRadialEnable) ||
		    readArray(node, "chroma_weight_radial_enable", v.chromaWeightRadialEnable) ||
		    readArray(node, "chroma_threshold_1", thr1) ||
		    readArray(node, "chroma_threshold_2", thr2) ||
		    readArray(node, "chroma_noise_inv_1", inv1) ||
		    readArray(node, "chroma_noise_inv_2", inv2) ||
		    readArray(node, "luma_strength_cf", v.lumaStrengthCf) ||
		    readArray(node, "luma_weight_cf", v.lumaWeightCf) ||
		    readArray(node, "chroma_strength_cf", v.chromaStrengthCf) ||
		    readArray(node, "chroma_weight_cf", v.chromaWeightCf))
			return -EINVAL;

		v.chromaThreshold = { thr1, thr2 };
		v.chromaNoiseInv = { inv1, inv2 };
		v.radialAnchor = anchors;
		regions_.push_back(region);
	}

	if (regions_.empty()) {
		LOG(IPACamssWnr, Error) << "No regions";
		return -EINVAL;
	}

	std::sort(regions_.begin(), regions_.end(),
		  [](const Region &a, const Region &b) { return a.gainMin < b.gainMin; });

	return 0;
}

void Wnr::prepare([[maybe_unused]] IPAContext &context,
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
	auto wnr = params->ope.block<CamssBlocks::WnrV2_4>();

	wnr.setEnabled(true);
	wnr->luma_enable = 1;
	wnr->chroma_enable = 1;
	for (unsigned int l = 0; l < CAMSS_WNR_LUMA_LAYERS_V2_4; l++) {
		wnr->luma_layer_enable[l] = v.lumaLayerEnable[l];
		wnr->luma_weight[l] = v.lumaWeight[l];
		wnr->luma_radial_enable[l] = v.lumaRadialEnable[l];
		wnr->luma_weight_radial_enable[l] = v.lumaWeightRadialEnable[l];
		wnr->luma_threshold[l] = v.lumaThreshold[l];
		wnr->luma_noise_inv[l] = v.lumaNoiseInv[l];
	}
	for (unsigned int l = 0; l < CAMSS_WNR_CHROMA_LAYERS_V2_4; l++) {
		wnr->chroma_layer_enable[l] = v.chromaLayerEnable[l];
		wnr->chroma_weight[l] = v.chromaWeight[l];
		wnr->chroma_flag[l] = v.chromaFlag[l];
		wnr->chroma_radial_enable[l] = v.chromaRadialEnable[l];
		wnr->chroma_weight_radial_enable[l] = v.chromaWeightRadialEnable[l];
		for (unsigned int c = 0; c < 2; c++) {
			wnr->chroma_threshold[c][l] = v.chromaThreshold[c][l];
			wnr->chroma_noise_inv[c][l] = v.chromaNoiseInv[c][l];
		}
		wnr->radial_anchor[l] = v.radialAnchor[l];
		wnr->luma_strength_cf[l] = v.lumaStrengthCf[l];
		wnr->luma_weight_cf[l] = v.lumaWeightCf[l];
		wnr->chroma_strength_cf[l] = v.chromaStrengthCf[l];
		wnr->chroma_weight_cf[l] = v.chromaWeightCf[l];
	}
}

REGISTER_IPA_ALGORITHM(Wnr, "Wnr")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
