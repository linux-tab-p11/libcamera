/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Bad pixel correction and adaptive Bayer filter of hardware ISPs
 */

#include "bpcabf.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssBpcAbf)

/**
 * \class BpcAbf
 * \brief Bad pixel correction and adaptive Bayer filter
 *
 * Hardware ISPs like the OPE of the Qualcomm CAMSS correct defective pixels
 * and filter the noise in the Bayer domain. The tuning data holds their
 * settings, in the units of the hardware registers, for ranges of analogue
 * gain; the settings are interpolated linearly between the ranges.
 *
 * \code{.yaml}
 * - BpcAbf:
 *     regions:
 *       - gain: [ 1.0, 1.2 ]
 *         bpc_fmax: 16
 *         ...
 *         noise_lut: [ ... ]	# 65 entries
 * \endcode
 */

namespace {

using Settings = BpcAbf::Settings;

constexpr float kGainThreshold = 0.05f;

template<typename T>
T lerp(T a, T b, float w)
{
	return static_cast<T>(std::lround(a + (static_cast<float>(b) - a) * w));
}

Settings blend(const Settings &a,
			    const Settings &b, float w)
{
	/* Flags and integer shifts switch at the middle */
	Settings r = w < 0.5f ? a : b;

	r.bpcOffset = lerp(a.bpcOffset, b.bpcOffset, w);
	r.fmax = lerp(a.fmax, b.fmax, w);
	r.fmin = lerp(a.fmin, b.fmin, w);
	r.bpcFilterOffset = lerp(a.bpcFilterOffset, b.bpcFilterOffset, w);
	r.bccOffset = lerp(a.bccOffset, b.bccOffset, w);
	r.correctionThresh = lerp(a.correctionThresh, b.correctionThresh, w);
	r.rbLo = lerp(a.rbLo, b.rbLo, w);
	r.grgbLo = lerp(a.grgbLo, b.grgbLo, w);
	for (unsigned int i = 0; i < r.noiseLut.size(); i++)
		r.noiseLut[i] = lerp(a.noiseLut[i], b.noiseLut[i], w);

	return r;
}

} /* namespace */

int BpcAbf::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	for (const auto &node : tuningData["regions"].asList()) {
		Region region;
		Settings &v = region.values;

		std::vector<float> gain =
			node["gain"].get<std::vector<float>>().value_or(std::vector<float>{});
		if (gain.size() != 2 || gain[0] > gain[1]) {
			LOG(IPACamssBpcAbf, Error) << "Invalid 'gain' range";
			return -EINVAL;
		}
		region.gainMin = gain[0];
		region.gainMax = gain[1];

		auto u = [&](const char *key) { return node[key].get<int32_t>(0); };
		v.bpcFmax = u("bpc_fmax");
		v.bpcFmin = u("bpc_fmin");
		v.bpcMaxShift = u("bpc_max_shift");
		v.bpcMinShift = u("bpc_min_shift");
		v.bpcOffset = u("bpc_offset");
		v.fmax = u("fmax");
		v.fmin = u("fmin");
		v.bpcFilterOffset = u("bpc_filter_offset");
		v.bccOffset = u("bcc_offset");
		v.correctionThresh = u("correction_thresh");
		v.anchorLo = u("anchor_lo");
		v.anchorGap = u("anchor_gap");
		v.rbLo = u("rb_lo");
		v.rbSlope = u("rb_slope");
		v.rbShift = u("rb_shift");
		v.grgbLo = u("grgb_lo");
		v.grgbSlope = u("grgb_slope");
		v.grgbShift = u("grgb_shift");
		v.hotPixelCorrectionDisable = u("hot_pixel_correction_disable");
		v.coldPixelCorrectionDisable = u("cold_pixel_correction_disable");
		v.sameChannelRecovery = u("same_channel_recovery");

		auto array = [&](const char *key, auto &out) -> int {
			std::vector<int32_t> values =
				node[key].get<std::vector<int32_t>>().value_or(std::vector<int32_t>{});
			if (values.size() != out.size()) {
				LOG(IPACamssBpcAbf, Error)
					<< "Invalid '" << key << "': expected "
					<< out.size() << " values, got " << values.size();
				return -EINVAL;
			}
			std::copy(values.begin(), values.end(), out.begin());
			return 0;
		};
		if (array("distance_ker_rb", v.distanceKerRb) ||
		    array("distance_ker_grgb", v.distanceKerGrgb) ||
		    array("curve_offset", v.curveOffset) ||
		    array("noise_lut", v.noiseLut))
			return -EINVAL;

		regions_.push_back(region);
	}

	if (regions_.empty()) {
		LOG(IPACamssBpcAbf, Error) << "No regions";
		return -EINVAL;
	}

	std::sort(regions_.begin(), regions_.end(),
		  [](const Region &a, const Region &b) { return a.gainMin < b.gainMin; });

	return 0;
}

void BpcAbf::prepare(IPAContext &context,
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
	auto bpc = params->ope.block<CamssBlocks::BpcAbfV4_1>();

	bpc.setEnabled(true);
	bpc->bpc_enable = 1;
	bpc->abf_enable = 1;
	bpc->single_bpc_enable = 0;
	bpc->hot_pixel_correction_disable = v.hotPixelCorrectionDisable;
	bpc->cold_pixel_correction_disable = v.coldPixelCorrectionDisable;
	bpc->same_channel_recovery = v.sameChannelRecovery;
	bpc->cross_process_enable = 0;
	bpc->bpc_fmax = v.bpcFmax;
	bpc->bpc_fmin = v.bpcFmin;
	bpc->bpc_max_shift = v.bpcMaxShift;
	bpc->bpc_min_shift = v.bpcMinShift;
	bpc->bpc_offset = v.bpcOffset;
	/* 12-bit black level */
	bpc->bpc_black_level = std::min(context.configuration.blc.level >> 4, 1023);
	bpc->fmax = v.fmax;
	bpc->fmin = v.fmin;
	bpc->bcc_offset = v.bccOffset;
	bpc->bpc_filter_offset = v.bpcFilterOffset;
	bpc->correction_thresh = v.correctionThresh;
	std::copy(v.distanceKerRb.begin(), v.distanceKerRb.end(), bpc->distance_ker_rb);
	std::copy(v.distanceKerGrgb.begin(), v.distanceKerGrgb.end(), bpc->distance_ker_grgb);
	std::copy(v.curveOffset.begin(), v.curveOffset.end(), bpc->curve_offset);
	bpc->anchor_lo = v.anchorLo;
	bpc->anchor_gap = v.anchorGap;
	bpc->rb_lo = v.rbLo;
	bpc->rb_slope = v.rbSlope;
	bpc->rb_shift = v.rbShift;
	bpc->grgb_lo = v.grgbLo;
	bpc->grgb_slope = v.grgbSlope;
	bpc->grgb_shift = v.grgbShift;
	/* Neutral radial noise reduction */
	for (unsigned int i = 0; i < 4; i++) {
		bpc->rnr_anchor[i] = i * 4095 / 3;
		bpc->rnr_noise_base[i] = 255;
		bpc->rnr_thresh_base[i] = 255;
		bpc->rnr_noise_slope[i] = 0;
		bpc->rnr_thresh_slope[i] = 0;
		bpc->rnr_noise_shift[i] = 0;
		bpc->rnr_thresh_shift[i] = 0;
	}
	std::copy(v.noiseLut.begin(), v.noiseLut.end(), bpc->noise_lut);
}

REGISTER_IPA_ALGORITHM(BpcAbf, "BpcAbf")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
