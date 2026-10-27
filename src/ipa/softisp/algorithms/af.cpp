/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus
 */

#include "af.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspAf)

/* A peak must rise this fraction of its sharpness above the lowest one */
static constexpr float kMinPeakRise = 0.1f;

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
 * In continuous mode the scene is considered changed when the sharpness stays
 * well below the one measured at the end of the previous scan, or after a
 * large change of the scene brightness, which usually means the camera was
 * pointed elsewhere. A new scan then starts as soon as the brightness is
 * steady again. In auto mode a scan runs on AfTriggerStart, and in manual
 * mode the lens is left alone.
 *
 * \code{.yaml}
 * - Af:
 *     coarseStep: 64		# lens units
 *     fineStep: 16
 *     settleFrames: 4		# frames to ignore after each move
 *     startupFrames: 10		# frames to wait at start, for the AGC
 *     rescanRatio: 0.75		# rescan below this fraction of the focused sharpness
 *     rescanFrames: 6		# for about this many statistics
 *     sceneChange: 0.25		# relative brightness change that marks a new scene
 * \endcode
 */

int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	coarseStep_ = tuningData["coarseStep"].get<int32_t>(64);
	fineStep_ = tuningData["fineStep"].get<int32_t>(16);
	settleFrames_ = tuningData["settleFrames"].get<uint32_t>(4);
	startupFrames_ = tuningData["startupFrames"].get<uint32_t>(10);
	rescanRatio_ = tuningData["rescanRatio"].get<float>(0.75f);
	rescanFrames_ = tuningData["rescanFrames"].get<uint32_t>(6);
	sceneChange_ = tuningData["sceneChange"].get<float>(0.25f);
	/* Lens position when a scan finds no clear peak: -1 is the lens' minimum */
	fallbackPosition_ = tuningData["fallbackPosition"].get<int32_t>(-1);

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
	minSharpness_ = std::numeric_limits<float>::max();
	bestPosition_ = context.configuration.lens.minPosition;
	moveLens(context, context.configuration.lens.minPosition);
}

/* Go from the coarse pass to the fine one, or from the fine pass to the best position */
void Af::finishPass(IPAContext &context)
{
	/*
	 * A scene without detail, or too dark, gives about the same sharpness
	 * at every position: the best one is then noise. Rather than focus
	 * there (often at the macro end), rest the lens at the fallback
	 * position, near the hyperfocal distance.
	 */
	if (state_ == State::Coarse &&
	    bestSharpness_ - minSharpness_ < bestSharpness_ * kMinPeakRise) {
		bestPosition_ = fallbackPosition_ >= 0
				      ? fallbackPosition_
				      : context.configuration.lens.minPosition;
		LOG(IPASoftIspAf, Debug) << "No clear peak (" << minSharpness_
				      << " - " << bestSharpness_ << ")";
		state_ = State::Fine;
	}

	if (state_ == State::Coarse) {
		state_ = State::Fine;
		step_ = fineStep_;
		passEnd_ = bestPosition_ + coarseStep_ - fineStep_;
		moveLens(context, bestPosition_ - coarseStep_ + fineStep_);
		bestSharpness_ = -1.0f;
		minSharpness_ = std::numeric_limits<float>::max();
		return;
	}

	state_ = State::Focused;
	reference_ = 0.0f;
	lowFrames_ = 0;
	focusedLevel_ = 0.0f;
	sceneChanged_ = false;
	stableFrames_ = 0;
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

		/* Mean green level, to notice when the camera points elsewhere */
		const float level = stats->numPixels_
					    ? static_cast<float>(stats->sum_.g()) / stats->numPixels_
					    : 0.0f;

		/* The first frame after the final move sets the references */
		if (!focusedLevel_) {
			focusedLevel_ = level;
			lastLevel_ = level;
		}

		if (!sceneChanged_ &&
		    std::abs(level - focusedLevel_) > focusedLevel_ * sceneChange_) {
			sceneChanged_ = true;
			stableFrames_ = 0;
		}

		/*
		 * After a scene change, rescan once the framing is steady and
		 * the exposure has settled: while the AGC still changes the
		 * gain, the noise skews the sharpness of the first positions.
		 */
		if (sceneChanged_) {
			if (std::abs(level - lastLevel_) < lastLevel_ * 0.05f)
				stableFrames_++;
			else
				stableFrames_ = 0;
			lastLevel_ = level;
			if (stableFrames_ >= 3) {
				LOG(IPASoftIspAf, Debug) << "Scene changed, rescanning";
				startScan(context);
				return;
			}
		}
		lastLevel_ = level;

		/*
		 * A sharpness staying well below the focused one also means the
		 * scene changed. Count the low frames down rather than reset
		 * them, so that a few frames near the threshold do not delay
		 * the rescan.
		 */
		if (sharpness > reference_) {
			reference_ = sharpness;
		} else if (sharpness < reference_ * rescanRatio_) {
			/* Rescan once the framing and the exposure are steady */
			if (++lowFrames_ >= rescanFrames_ && !sceneChanged_) {
				LOG(IPASoftIspAf, Debug) << "Sharpness dropped";
				sceneChanged_ = true;
				stableFrames_ = 0;
			}
		} else if (lowFrames_) {
			lowFrames_--;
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
	minSharpness_ = std::min(minSharpness_, sharpness);

	/*
	 * Stop early once at least two steps past a clear peak, when the
	 * sharpness has fallen back more than halfway towards the lowest one
	 * seen. Out of focus images keep a base sharpness from noise and fine
	 * texture, so the fall is measured from that base rather than from
	 * zero, and a peak that barely stands out (a scene without detail)
	 * lets the scan go on.
	 */
	const float rise = bestSharpness_ - minSharpness_;
	const bool pastPeak = position_ - bestPosition_ >= 2 * step_ &&
			      rise > bestSharpness_ * kMinPeakRise &&
			      sharpness < minSharpness_ + rise * 0.5f;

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
