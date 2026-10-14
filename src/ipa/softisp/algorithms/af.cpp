/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus
 */

#include "af.h"

#include <algorithm>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspAf)

/**
 * \class Af
 * \brief Contrast detection autofocus driving a focus lens
 *
 * The sharpness measured by the software statistics is normalised by the
 * green level, so that it does not follow the exposure. A scan moves the lens
 * over its whole range with a coarse step, then around the sharpest position
 * with a fine step, and leaves the lens at the sharpest position found. After
 * each move, the statistics of the frames already in flight and of the frames
 * exposed while the lens moved are ignored.
 *
 * In continuous mode a new scan starts when the sharpness stays well below the
 * one measured at the end of the previous scan, for instance because the
 * scene changed. In auto mode a scan runs on AfTriggerStart, and in manual
 * mode the lens is left alone.
 *
 * \code{.yaml}
 * - Af:
 *     coarseStep: 64		# lens units
 *     fineStep: 16
 *     settleFrames: 4		# frames to ignore after each move
 *     startupFrames: 10		# frames to wait at start, for the AGC
 *     rescanRatio: 0.6		# rescan below this fraction of the focused sharpness
 *     rescanFrames: 10		# for this many consecutive frames
 * \endcode
 */

int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	coarseStep_ = tuningData["coarseStep"].get<int32_t>(64);
	fineStep_ = tuningData["fineStep"].get<int32_t>(16);
	settleFrames_ = tuningData["settleFrames"].get<uint32_t>(4);
	startupFrames_ = tuningData["startupFrames"].get<uint32_t>(10);
	rescanRatio_ = tuningData["rescanRatio"].get<float>(0.6f);
	rescanFrames_ = tuningData["rescanFrames"].get<uint32_t>(10);

	if (coarseStep_ <= 0 || fineStep_ <= 0 || fineStep_ > coarseStep_) {
		LOG(IPASoftIspAf, Error) << "Invalid scan steps";
		return -EINVAL;
	}

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, controls::AfModeContinuous);
	context.ctrlMap[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues);

	return 0;
}

int Af::configure(IPAContext &context, [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	mode_ = controls::AfModeContinuous;
	state_ = State::Idle;
	reference_ = 0.0f;
	lowFrames_ = 0;
	context.activeState.af.lensUpdated = false;

	if (!context.configuration.lens.available) {
		LOG(IPASoftIspAf, Info) << "No focus lens, autofocus disabled";
		return 0;
	}

	/* Start from the middle of the range, the scan begins once AGC settles */
	lastFrame_ = 0;
	startScan(context);
	settleUntil_ = startupFrames_;

	return 0;
}

void Af::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      const ControlList &controls)
{
	if (!context.configuration.lens.available)
		return;

	const auto &mode = controls.get(controls::AfMode);
	if (mode.has_value() && *mode != mode_) {
		mode_ = static_cast<controls::AfModeEnum>(*mode);
		if (mode_ == controls::AfModeContinuous)
			startScan(context);
		else
			state_ = State::Idle;
	}

	const auto &trigger = controls.get(controls::AfTrigger);
	if (trigger.has_value() && mode_ == controls::AfModeAuto) {
		if (*trigger == controls::AfTriggerStart)
			startScan(context);
		else if (*trigger == controls::AfTriggerCancel)
			state_ = State::Idle;
	}
}

void Af::moveLens(IPAContext &context, int32_t position)
{
	position_ = std::clamp(position, context.configuration.lens.minPosition,
			       context.configuration.lens.maxPosition);
	context.activeState.af.lensPosition = position_;
	context.activeState.af.lensUpdated = true;
	settleUntil_ = lastFrame_ + settleFrames_;
}

void Af::startScan(IPAContext &context)
{
	state_ = State::Coarse;
	step_ = coarseStep_;
	passEnd_ = context.configuration.lens.maxPosition;
	bestSharpness_ = -1.0f;
	bestPosition_ = context.configuration.lens.minPosition;
	moveLens(context, context.configuration.lens.minPosition);
}

/* Go from the coarse pass to the fine one, or from the fine pass to the best position */
void Af::finishPass(IPAContext &context)
{
	if (state_ == State::Coarse) {
		state_ = State::Fine;
		step_ = fineStep_;
		passEnd_ = bestPosition_ + coarseStep_ - fineStep_;
		moveLens(context, bestPosition_ - coarseStep_ + fineStep_);
		bestSharpness_ = -1.0f;
		return;
	}

	state_ = State::Focused;
	reference_ = 0.0f;
	lowFrames_ = 0;
	moveLens(context, bestPosition_);
	LOG(IPASoftIspAf, Debug) << "Focused at " << bestPosition_;
}

void Af::process(IPAContext &context, const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const SwIspStats *stats, ControlList &metadata)
{
	if (!context.configuration.lens.available)
		return;

	int32_t afState;
	switch (state_) {
	case State::Coarse:
	case State::Fine:
		afState = controls::AfStateScanning;
		break;
	case State::Focused:
		afState = controls::AfStateFocused;
		break;
	default:
		afState = controls::AfStateIdle;
		break;
	}
	metadata.set(controls::AfState, afState);

	lastFrame_ = frame;

	if (!stats->valid || state_ == State::Idle || frame < settleUntil_)
		return;

	const float sharpness = stats->sum_.g()
				      ? static_cast<float>(stats->sharpness_) / stats->sum_.g()
				      : 0.0f;

	if (state_ == State::Focused) {
		if (mode_ != controls::AfModeContinuous)
			return;

		/* The first frame after the final move sets the reference */
		if (sharpness > reference_) {
			reference_ = sharpness;
			lowFrames_ = 0;
		} else if (sharpness < reference_ * rescanRatio_) {
			if (++lowFrames_ >= rescanFrames_) {
				LOG(IPASoftIspAf, Debug) << "Sharpness dropped, rescanning";
				startScan(context);
			}
		} else {
			lowFrames_ = 0;
		}
		return;
	}

	LOG(IPASoftIspAf, Debug)
		<< (state_ == State::Coarse ? "Coarse" : "Fine")
		<< " position " << position_ << " sharpness " << sharpness;

	if (sharpness > bestSharpness_) {
		bestSharpness_ = sharpness;
		bestPosition_ = position_;
	}

	/* Stop early once well past a clear peak */
	const bool pastPeak = position_ - bestPosition_ >= 2 * step_ &&
			      sharpness < bestSharpness_ * 0.7f;

	if (pastPeak || position_ + step_ > passEnd_ ||
	    position_ >= context.configuration.lens.maxPosition) {
		finishPass(context);
		return;
	}

	moveLens(context, position_ + step_);
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
