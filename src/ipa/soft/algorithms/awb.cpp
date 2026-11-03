/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024-2026 Red Hat Inc.
 *
 * Auto white balance
 */

#include "awb.h"

#include <stdint.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libipa/colours.h"
#include "soft/ipa_context.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftAwb)

/* Minimum share of near grey blocks in the frame to update the gains */
static constexpr float kMinGreyFraction = 0.05f;
/* Keep the gains when the share drops below this fraction of its average */
static constexpr float kGreyDropRatio = 0.5f;
/* Grey world updates over all the blocks at start, to converge */
static constexpr unsigned int kStartupUpdates = 6;
/* Updates (one every 4 frames) after which kept gains are estimated again */
static constexpr unsigned int kMaxHeldUpdates = 50;
/* Mean green above the black level (8 bits) below which the estimates are noise */
static constexpr float kMinGreenSignal = 2.0f;
/* Mean green above the black level from which the startup updates count */
static constexpr float kStartupGreenSignal = 4.0f;

namespace ipa::soft::algorithms {

int Awb::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	/*
	 * Typical gains of the sensor under indoor light: the raw colours of
	 * the sensor (gains of 1) are green.
	 */
	defaultGains_ = { {
		tuningData["defaultGainR"].get<float>(1.0f),
		1.0f,
		tuningData["defaultGainB"].get<float>(1.0f),
	} };

	return 0;
}

int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	/*
	 * Start from the gains of the previous session, or from the ones of the
	 * tuning file, rather than from the raw colours of the sensor.
	 */
	context.activeState.awb.gains = lastGains_.value_or(defaultGains_);
	if (lastTemperatureK_)
		context.activeState.awb.temperatureK = lastTemperatureK_;
	context.activeState.awb.startupUpdates = 0;
	context.activeState.awb.greyFraction = 0.0f;
	context.activeState.awb.heldUpdates = 0;

	return 0;
}

void Awb::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	auto &gains = context.activeState.awb.gains;

	frameContext.gains = gains;
	params->gains = gains;
}

void Awb::process(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	const uint8_t blackLevel = context.activeState.blc.level;

	metadata.set(controls::ColourGains, { frameContext.gains.r(),
					      frameContext.gains.b() });

	if (!stats->valid)
		return;

	/*
	 * Black level must be subtracted to get the correct AWB ratios, they
	 * would be off if they were computed from the whole brightness range
	 * rather than from the sensor range.
	 */
	/*
	 * Once the first estimates are done, only use the blocks that are near
	 * grey with the current gains. Keep the gains when there are too few of
	 * them, or when their share of the frame suddenly drops: a large
	 * coloured area (a hand filling the frame, a blue sky) then does not
	 * shift the balance of the whole image, and does not slowly drag it
	 * either through its parts that fall within the grey tolerance. The
	 * grey world over all the blocks starts the convergence, and starts it
	 * again when the gains have been kept for too long, as the illuminant
	 * may have changed so much that nothing looks grey any more. Saturated
	 * pixels are left out of all the sums.
	 */
	auto &awb = context.activeState.awb;
	const float greyFraction = stats->sumCount_
					   ? static_cast<float>(stats->greyCount_) / stats->sumCount_
					   : 0.0f;
	const bool startup = awb.startupUpdates < kStartupUpdates;
	if (!startup &&
	    (greyFraction < kMinGreyFraction || greyFraction < awb.greyFraction * kGreyDropRatio)) {
		LOG(IPASoftAwb, Debug)
			<< "Near grey blocks " << greyFraction << " of the frame, was "
			<< awb.greyFraction << ": keeping the gains";
		if (++awb.heldUpdates >= kMaxHeldUpdates) {
			LOG(IPASoftAwb, Debug) << "Gains kept for too long, restarting";
			awb.startupUpdates = 0;
			awb.heldUpdates = 0;
		}
		return;
	}
	const bool useGrey = !startup;
	const RGB<uint64_t> &sums = useGrey ? stats->greySum_ : stats->sum_;
	const uint64_t nPixels = useGrey ? stats->greyCount_ : stats->sumCount_;
	if (!nPixels)
		return;
	const uint64_t offset = blackLevel * nPixels;
	const uint64_t minValid = 1;
	/*
	 * Make sure the sums are at least minValid, while preventing unsigned
	 * integer underflow.
	 */
	const RGB<uint64_t> sum = sums.max(offset + minValid) - offset;

	/*
	 * In the dark the sums are noise around the black level, clipped to
	 * minValid, and give any ratio: the green alone clipped gives R and B
	 * gains near zero, a green image. Keep the gains on frames so dark that
	 * the estimates are noise. On dim ones (a dark room, the exposure still
	 * rising) follow the estimate, but keep the startup updates for when
	 * the signal is good: spent on those frames, they leave gains that
	 * nothing near grey can correct until the restart after
	 * kMaxHeldUpdates.
	 */
	const float greenMean = static_cast<float>(sum.g()) / nPixels;
	if (greenMean < kMinGreenSignal) {
		LOG(IPASoftAwb, Debug)
			<< "Green " << greenMean << " above black: too dark, keeping the gains";
		if (!startup && ++awb.heldUpdates >= kMaxHeldUpdates) {
			awb.startupUpdates = 0;
			awb.heldUpdates = 0;
		}
		return;
	}

	awb.heldUpdates = 0;
	if (startup) {
		if (greenMean >= kStartupGreenSignal)
			awb.startupUpdates++;
		awb.greyFraction = greyFraction;
	} else {
		awb.greyFraction += (greyFraction - awb.greyFraction) * 0.2f;
	}

	/*
	 * Calculate red and blue gains for AWB.
	 * Clamp max gain at 4.0, this also avoids 0 division.
	 */
	auto &gains = context.activeState.awb.gains;
	gains = { {
		sum.r() <= sum.g() / 4 ? 4.0f : static_cast<float>(sum.g()) / sum.r(),
		1.0,
		sum.b() <= sum.g() / 4 ? 4.0f : static_cast<float>(sum.g()) / sum.b(),
	} };

	RGB<double> rgbGains{ { 1 / gains.r(), 1 / gains.g(), 1 / gains.b() } };
	context.activeState.awb.temperatureK = estimateCCT(rgbGains);
	metadata.set(controls::ColourTemperature, context.activeState.awb.temperatureK);

	lastGains_ = gains;
	lastTemperatureK_ = context.activeState.awb.temperatureK;

	LOG(IPASoftAwb, Debug)
		<< (useGrey ? "near grey" : "all") << " blocks (" << greyFraction
		<< " grey, green " << greenMean << "), gain R/B: "
		<< gains << "; temperature: "
		<< context.activeState.awb.temperatureK;
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
