/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024, Red Hat Inc.
 */

#include "agc.h"

#include <algorithm>

#include <libcamera/base/log.h>

#include <libipa/histogram.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(IPACamssExposure)

namespace ipa::camss::algorithms {

namespace {

class AgcTraits : public AgcMeanLuminance::Traits
{
public:
	AgcTraits(const Histogram &yHist)
		: yHist_(yHist)
	{
	}

	double estimateLuminance(double gain) const override
	{
		/*
		 * \todo Improve by asking the weight of saturating and
		 * non-saturating bins directly from the histogram.
		 */
		double sum = 0;

		for (size_t i = 0; i < yHist_.bins(); i++)
			sum += std::min<double>(yHist_.bins(), i * gain) * yHist_[i];

		return sum / yHist_.total() / yHist_.bins();
	}

private:
	const Histogram &yHist_;
};

} /* namespace */

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	return agc_.init(tuningData, context.camHelper.get(),
			 {
				 .sensorInfo = context.sensorInfo,
				 .sensorControls = context.sensorControls,
				 .ctrlMap = context.ctrlMap,
			 });
}

int Agc::configure(IPAContext &context, [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	return agc_.configure(context.configuration.agc, context.activeState.agc,
			      {
				      .sensorInfo = context.sensorInfo,
				      .sensorControls = context.sensorControls,
				      .ctrlMap = context.ctrlMap,
			      });
}

void Agc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	agc_.queueRequest(context.configuration.agc, context.activeState.agc, frameContext.agc, controls);
}

void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, [[maybe_unused]] Params *params)
{
	agc_.prepare(context.configuration.agc, context.activeState.agc, frameContext.agc);
}

void Agc::process(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	if (stats->valid) {
		/* \todo The histogram should come already adjusted. */
		auto histogram = stats->yHistogram;

		const unsigned int blackLevelHistIdx =
			context.configuration.blc.level * histogram.size() / 65536;
		for (unsigned int i = 0; i < blackLevelHistIdx; i++)
			histogram[blackLevelHistIdx] += histogram[i];

		Histogram yHist({ histogram.begin() + blackLevelHistIdx, histogram.end() });

		agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc,
			     { {
				     .traits = AgcTraits(yHist),
				     .yHist = yHist,
				     .exposure = frameContext.sensor.exposure,
				     .gain = frameContext.sensor.gain,
			     } },
			     metadata);
		avoidFlicker(context, frameContext);
	} else {
		agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, {}, metadata);
	}
}

/*
 * With the flicker of the lights known, take the exposure time in whole
 * periods of the flicker (when it lasts at least one), and make up the
 * total exposure with the gain. The control loop changes the total, which
 * keeps moving in steps of the exposure or the gain.
 */
void Agc::avoidFlicker(IPAContext &context, const IPAFrameContext &frameContext)
{
	const agc::Session &session = context.configuration.agc;
	const utils::Duration period = context.activeState.flicker.period;
	auto &automatic = context.activeState.agc.automatic;

	if (period <= utils::Duration(0) || !frameContext.agc.autoExposureEnabled ||
	    !frameContext.agc.autoGainEnabled)
		return;

	const uint32_t periodLines = period / session.lineDuration;
	const uint32_t maxLines = frameContext.agc.maxFrameDuration / session.lineDuration -
				  session.sensor.exposureMargin;
	const double total = automatic.exposure * automatic.gain;

	if (!periodLines || maxLines < periodLines ||
	    total < periodLines * session.minAnalogueGain)
		return;

	const uint32_t periods =
		std::clamp<uint32_t>(total / periodLines / session.minAnalogueGain,
				     1, maxLines / periodLines);

	automatic.exposure = periods * periodLines;
	automatic.gain = std::clamp(total / automatic.exposure,
				    session.minAnalogueGain, session.maxAnalogueGain);
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
