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

namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftIspAwb)

namespace ipa::softisp::algorithms {

/*
 * \todo Replace it with a proper Lux algorithm
 */
static constexpr unsigned int kDefaultLux = 500;

/* Minimum share of near grey blocks in the frame to update the gains */
static constexpr float kMinGreyFraction = 0.05f;
/* Keep the gains when the share drops below this fraction of its average */
static constexpr float kGreyDropRatio = 0.5f;
/* Grey world updates over all the blocks at start, to converge */
static constexpr unsigned int kStartupUpdates = 6;
/* Updates after which kept gains are estimated again */
static constexpr unsigned int kMaxHeldUpdates = 50;
/* Mean green above the black level (8 bits) below which the estimates are noise */
static constexpr double kMinGreenSignal = 2.0;
/* Mean green above the black level from which the startup updates count */
static constexpr double kStartupGreenSignal = 4.0;

class SoftIspAwbStats final : public AwbStats
{
public:
	SoftIspAwbStats() = default;

	SoftIspAwbStats(const RGB<double> &rgbMeans)
	{
		rgbMeans_ = rgbMeans;

		rg_ = rgbMeans_.r() / rgbMeans_.g();
		bg_ = rgbMeans_.b() / rgbMeans_.g();
	}

	double computeColourError(const RGB<double> &gains) const override
	{
		/*
		 * Compute the sum of the squared colour error (non-greyness) as
		 * it appears in the log likelihood equation.
		 */
		double deltaR = gains.r() * rg_ - 1.0;
		double deltaB = gains.b() * bg_ - 1.0;
		double delta2 = deltaR * deltaR + deltaB * deltaB;

		return delta2;
	}

	RGB<double> rgbMeans() const override
	{
		return rgbMeans_;
	}

	bool valid() const override
	{
		/* Minimum mean value below which AWB can't operate. */
		constexpr double minValue = 0.2;

		return rgbMeans_.r() > minValue || rgbMeans_.g() > minValue ||
		       rgbMeans_.b() > minValue;
	}

private:
	RGB<double> rgbMeans_;
	double rg_;
	double bg_;
};

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	/*
	 * Typical gains of the sensor under indoor light, to start from until
	 * the first estimate: the raw colours of the sensor (gains of 1) are
	 * green.
	 */
	defaultGains_ = { {
		tuningData["defaultGainR"].get<double>(1.0),
		1.0,
		tuningData["defaultGainB"].get<double>(1.0),
	} };

	return awbAlgo_.init(tuningData, context.ctrlMap);
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	int ret = awbAlgo_.configure(context.activeState.awb);
	if (ret)
		return ret;

	/*
	 * Start from the gains of the previous session, or from the ones of the
	 * tuning file, rather than from the raw colours of the sensor.
	 */
	auto &automatic = context.activeState.awb.automatic;
	automatic.gains = lastGains_.value_or(defaultGains_);
	automatic.colourTemperature =
		lastColourTemperature_
			? lastColourTemperature_
			: estimateCCT(RGB<double>{ { 1.0 / automatic.gains.r(), 1.0,
						     1.0 / automatic.gains.b() } });

	startupUpdates_ = 0;
	greyFraction_ = 0.0f;
	heldUpdates_ = 0;

	return 0;
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Awb::queueRequest(IPAContext &context, const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	awbAlgo_.queueRequest(context.activeState.awb, frame, frameContext.awb,
			      controls);
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Awb::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	awbAlgo_.prepare(context.activeState.awb, frameContext.awb);

	params->gains = frameContext.awb.gains;
}

SoftIspAwbStats Awb::calculateRgbMeans(IPAContext &context,
				       const RGB<uint64_t> &sums,
				       uint64_t nPixels) const
{
	const uint8_t blackLevel = context.activeState.blc.level;

	/*
	 * In the unlikely case where all pixels are saturated, return invalid
	 * statistics. This shouldn't happen in normal conditions but can be
	 * triggered by severe over-exposure.
	 */
	if (!nPixels)
		return {};

	/*
	 * Black level must be subtracted to get the correct AWB ratios, they
	 * would be off if they were computed from the whole brightness range
	 * rather than from the sensor range.
	 */
	const uint64_t offset = blackLevel * nPixels;
	const uint64_t minValid = 1;

	/*
	 * Make sure the sums are at least minValid, while preventing unsigned
	 * integer underflow.
	 */
	const RGB<uint64_t> sum = sums.max(offset + minValid) - offset;

	RGB<double> rgbMeans = { { static_cast<double>(sum.r()) / nPixels,
				   static_cast<double>(sum.g()) / nPixels,
				   static_cast<double>(sum.b()) / nPixels } };

	return SoftIspAwbStats(rgbMeans);
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Awb::holdGains(bool startup)
{
	/*
	 * Restart the estimates over all the blocks when the gains have been
	 * kept for too long: the illuminant may have changed so much that
	 * nothing looks grey any more.
	 */
	if (!startup && ++heldUpdates_ >= kMaxHeldUpdates) {
		LOG(IPASoftIspAwb, Debug) << "Gains kept for too long, restarting";
		startupUpdates_ = 0;
		heldUpdates_ = 0;
	}
}

void Awb::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, const SwIspStats *stats,
		  ControlList &metadata)
{
	if (!stats->valid)
		return;

	/*
	 * Once the first estimates are done, only use the blocks that are near
	 * grey with the current gains. Keep the gains when there are too few of
	 * them, or when their share of the frame suddenly drops: a large
	 * coloured area (a hand filling the frame, a blue sky) then neither
	 * shifts the balance of the whole image, nor slowly drags it through
	 * its parts that fall within the grey tolerance. The grey world over
	 * all the blocks starts the convergence.
	 */
	const float greyFraction = stats->numPixels_
					   ? static_cast<float>(stats->greyCount_) / stats->numPixels_
					   : 0.0f;
	const bool startup = startupUpdates_ < kStartupUpdates;
	if (!startup &&
	    (greyFraction < kMinGreyFraction || greyFraction < greyFraction_ * kGreyDropRatio)) {
		LOG(IPASoftIspAwb, Debug)
			<< "Near grey blocks " << greyFraction << " of the frame, was "
			<< greyFraction_ << ": keeping the gains";
		holdGains(startup);
		return;
	}

	const bool useGrey = !startup;
	const uint64_t nPixels = useGrey ? stats->greyCount_ : stats->numPixels_;
	if (!nPixels)
		return;

	SoftIspAwbStats awbStats =
		calculateRgbMeans(context, useGrey ? stats->greySum_ : stats->sum_, nPixels);

	/*
	 * In the dark the sums are noise around the black level and give any
	 * ratio. Keep the gains on frames so dark that the estimates are
	 * noise. On dim ones (a dark room, the exposure still rising) follow
	 * the estimate, but keep the startup updates for when the signal is
	 * good: spent on those frames, they leave gains that nothing near grey
	 * can correct until the restart after kMaxHeldUpdates.
	 */
	const double greenMean = awbStats.rgbMeans().g();
	if (greenMean < kMinGreenSignal) {
		LOG(IPASoftIspAwb, Debug)
			<< "Green " << greenMean << " above black: too dark, keeping the gains";
		holdGains(startup);
		return;
	}

	heldUpdates_ = 0;
	if (startup) {
		if (greenMean >= kStartupGreenSignal)
			startupUpdates_++;
		greyFraction_ = greyFraction;
	} else {
		greyFraction_ += (greyFraction - greyFraction_) * 0.2f;
	}

	awbAlgo_.process(context.activeState.awb, frameContext.awb, awbStats,
			 kDefaultLux, metadata);

	lastGains_ = context.activeState.awb.automatic.gains;
	lastColourTemperature_ = context.activeState.awb.automatic.colourTemperature;

	LOG(IPASoftIspAwb, Debug)
		<< (useGrey ? "near grey" : "all") << " blocks (" << greyFraction
		<< " grey, green " << greenMean << ")";
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
