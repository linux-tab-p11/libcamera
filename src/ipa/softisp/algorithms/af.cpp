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
 *     pdaf:			# optional, phase detection pixels
 *       pairs: [ [ 0, 1, 1 ], [ 3, 2, 0 ] ]	# row of A, row of B, column, in the period
 *       columns: [ 2, 10 ]	# pixel of each sample column in the period of 16
 *       dacPerPixel: 23		# lens units per pixel of phase
 *       offset: 0		# phase in focus, pixels
 *       minConfidence: 0.6	# normalised correlation of the detail
 *       maxShift: 96		# pixels
 *       focusedError: 1.5	# pixels, end of the jumps
 *       refocusError: 4		# pixels, refocus when focused
 *       refocusFrames: 5
 *       maxJumps: 3
 *       fineRange: 32		# half range of the fine pass after the jumps
 *       centreBonus: 0.05	# zone choice: confidence bonus of the centre
 *       crossBonus: 0.02	# and of the zones beside it
 *       sideError: 0.5		# pixels, end of the jumps outside the centre
 * \endcode
 *
 * With phase detection (PD) pixels, the statistics carry for each zone of a
 * 3x3 grid the mean of every PD sample of the period of 16x16 pixels over
 * the periods of a column. The pairs of shielded pixels (A, B) of the central
 * zone give two profiles, with one sample every 16 / pairs pixels, whose
 * shift is the phase. A search focuses on the zone with the most reliable
 * phase, the centre first when about as reliable; outside the centre, which
 * the contrast statistics cover alone, it converges on the phase only. A scan then starts by moving the lens straight to the
 * position the phase gives, a few times if needed, and refines with the fine
 * contrast pass only; without a reliable phase it scans the whole range. In
 * continuous mode a phase error that stays large also starts a new scan.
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

	const ValueNode &pd = tuningData["pdaf"];
	if (pd.isDictionary()) {
		std::vector<unsigned int> columns =
			pd["columns"].get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
		for (const ValueNode &pair : pd["pairs"].asList()) {
			std::vector<unsigned int> v =
				pair.get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
			if (v.size() != 3 || v[2] >= columns.size() || columns[v[2]] >= 16) {
				LOG(IPASoftIspAf, Error) << "Invalid PDAF pair";
				return -EINVAL;
			}
			pdafPairs_.push_back({ v[0], v[1], v[2], columns[v[2]] });
		}
		std::sort(pdafPairs_.begin(), pdafPairs_.end(),
			  [](const PdafPair &a, const PdafPair &b) { return a.x < b.x; });
		pdafDacPerPixel_ = pd["dacPerPixel"].get<float>(0.0f);
		pdafOffset_ = pd["offset"].get<float>(0.0f);
		pdafMinConfidence_ = pd["minConfidence"].get<float>(0.6f);
		pdafMaxShift_ = pd["maxShift"].get<float>(96.0f);
		pdafFocusedError_ = pd["focusedError"].get<float>(1.5f);
		pdafRefocusError_ = pd["refocusError"].get<float>(4.0f);
		pdafRefocusFrames_ = pd["refocusFrames"].get<uint32_t>(5);
		pdafMaxJumps_ = pd["maxJumps"].get<uint32_t>(3);
		pdafFineRange_ = pd["fineRange"].get<int32_t>(2 * fineStep_);
		pdafCentreBonus_ = pd["centreBonus"].get<float>(0.05f);
		pdafCrossBonus_ = pd["crossBonus"].get<float>(0.02f);
		pdafSideError_ = pd["sideError"].get<float>(0.5f);
		if (pdafPairs_.empty() || pdafDacPerPixel_ == 0.0f)
			pdafPairs_.clear();
		else
			LOG(IPASoftIspAf, Debug) << "Phase detection with " << pdafPairs_.size() << " pairs";
	}

	if (coarseStep_ <= 0 || fineStep_ <= 0 || fineStep_ > coarseStep_) {
		LOG(IPASoftIspAf, Error) << "Invalid scan steps";
		return -EINVAL;
	}

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, controls::AfModeContinuous);
	context.ctrlMap[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues);
	if (!pdafPairs_.empty()) {
		context.ctrlMap[&controls::AfMetering] =
			ControlInfo(controls::AfMeteringValues, controls::AfMeteringAuto);
		context.ctrlMap[&controls::AfWindows] =
			ControlInfo(Rectangle{}, Rectangle(0, 0, 65535, 65535), Rectangle{});
	}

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
	position_ = context.configuration.lens.minPosition;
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

	/*
	 * The windows (only the first one counts) pick the phase detection
	 * zone; new windows in continuous mode start a new search.
	 */
	const auto &metering = controls.get(controls::AfMetering);
	const auto &windows = controls.get(controls::AfWindows);
	bool windowsChanged = false;
	if (metering.has_value() &&
	    *metering != static_cast<int32_t>(metering_)) {
		metering_ = static_cast<controls::AfMeteringEnum>(*metering);
		windowsChanged = true;
	}
	if (windows.has_value()) {
		std::vector<Rectangle> w(windows->begin(), windows->end());
		if (w != windows_) {
			windows_ = std::move(w);
			windowsChanged = metering_ == controls::AfMeteringWindows;
		}
	}
	if (windowsChanged && mode_ == controls::AfModeContinuous &&
	    state_ != State::Idle) {
		LOG(IPASoftIspAf, Debug) << "New autofocus windows, new search";
		startScan(context);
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
	/* With phase detection, the next statistics decide where to jump */
	fineExtensions_ = 0;
	fromPdaf_ = false;
	if (!pdafPairs_.empty()) {
		state_ = State::PdafJump;
		pdafJumps_ = 0;
		/* The phase is measured where the lens is known to be */
		moveLens(context, position_);
		return;
	}

	state_ = State::Coarse;
	step_ = coarseStep_;
	passEnd_ = context.configuration.lens.maxPosition;
	bestSharpness_ = -1.0f;
	minSharpness_ = std::numeric_limits<float>::max();
	bestPosition_ = context.configuration.lens.minPosition;
	moveLens(context, context.configuration.lens.minPosition);
}

/* The fine pass around \a centre, then the best position */
void Af::startFinePass(IPAContext &context, int32_t centre)
{
	state_ = State::Fine;
	step_ = fineStep_;
	bestSharpness_ = -1.0f;
	minSharpness_ = std::numeric_limits<float>::max();
	bestPosition_ = centre;
	fineHalfRange_ = fromPdaf_ ? pdafFineRange_ : coarseStep_ - fineStep_;
	passEnd_ = centre + fineHalfRange_;
	moveLens(context, centre - fineHalfRange_);
}

/*
 * Phase of a zone, in pixels, from the normalised correlation of the
 * A and B profiles. False without PD statistics, or with too little detail.
 */
bool Af::measurePhase(const SwIspStats *stats, unsigned int zone,
		      float &phase, float &confidence) const
{
	if (!stats->pdafValid || pdafPairs_.empty())
		return false;

	const unsigned int tc = stats->pdafTileCols;
	const unsigned int tiles = stats->pdafTileRows * tc;
	const unsigned int length = stats->pdafLength;
	const unsigned int zones = SwIspStats::kPdafZonesX * SwIspStats::kPdafZonesY;
	if (zone >= zones || !length)
		return false;

	for (const PdafPair &p : pdafPairs_)
		if (p.rowA >= stats->pdafTileRows || p.rowB >= stats->pdafTileRows || p.col >= tc)
			return false;

	/* Interleave the pairs: one sample every 16 / pairs pixels */
	const unsigned int n = pdafPairs_.size();
	const float *profiles = &stats->pdaf[zone * tiles * length];
	std::vector<float> a(n * length), b(n * length);
	for (unsigned int k = 0; k < length; k++) {
		for (unsigned int i = 0; i < n; i++) {
			const PdafPair &p = pdafPairs_[i];
			a[k * n + i] = profiles[(p.rowA * tc + p.col) * length + k];
			b[k * n + i] = profiles[(p.rowB * tc + p.col) * length + k];
		}
	}

	/*
	 * Remove the slow trends (shading, gradients of the scene), which are
	 * the same in A and B and would make any shift look correlated: keep
	 * the detail, the difference from a moving mean of 9 samples.
	 */
	auto detrend = [](std::vector<float> &v) {
		constexpr int half = 4;
		const int size = v.size();
		std::vector<float> out(size);
		for (int i = 0; i < size; i++) {
			float sum = 0;
			for (int k = -half; k <= half; k++)
				sum += v[std::clamp(i + k, 0, size - 1)];
			out[i] = v[i] - sum / (2 * half + 1);
		}
		v = std::move(out);
	};
	detrend(a);
	detrend(b);

	auto normalise = [](std::vector<float> &v) {
		double sum = 0, sum2 = 0;
		for (float x : v) {
			sum += x;
			sum2 += x * x;
		}
		const double mean = sum / v.size();
		const double sd = std::sqrt(std::max(sum2 / v.size() - mean * mean, 0.0));
		for (float &x : v)
			x = sd > 0 ? (x - mean) / sd : 0.0f;
		return sd;
	};
	/* A flat zone has no phase */
	if (normalise(a) < 0.1 || normalise(b) < 0.1)
		return false;

	const float spacing = 16.0f / n;
	const int maxShift = std::min<int>(pdafMaxShift_ / spacing, a.size() / 3);
	std::vector<float> corr;
	for (int s = -maxShift; s <= maxShift; s++) {
		double c = 0;
		unsigned int count = 0;
		for (int i = std::max(0, s); i < static_cast<int>(a.size()) + std::min(0, s); i++) {
			c += a[i] * b[i - s];
			count++;
		}
		corr.push_back(count ? c / count : 0);
	}

	const auto best = std::max_element(corr.begin(), corr.end());
	const int i = best - corr.begin();
	float frac = 0.0f;
	if (i > 0 && i + 1 < static_cast<int>(corr.size())) {
		const float d = corr[i - 1] - 2 * corr[i] + corr[i + 1];
		if (d < 0)
			frac = 0.5f * (corr[i - 1] - corr[i + 1]) / d;
	}
	/* At the edge of the search the true phase may be larger */
	if (i == 0 || i + 1 == static_cast<int>(corr.size()))
		return false;

	phase = (i - maxShift + frac) * spacing;
	confidence = *best;
	return true;
}

/*
 * The zone to focus on: the one with the most reliable phase, with a small
 * preference for the centre and then for the zones beside it. -1 without any
 * reliable zone.
 */
/* The zone of the centre of the first autofocus window, -1 without one */
int Af::windowZone(const SwIspStats *stats) const
{
	if (metering_ != controls::AfMeteringWindows || windows_.empty() ||
	    !stats->pdafFrameWidth || !stats->pdafFrameHeight)
		return -1;

	const Rectangle &w = windows_.front();
	if (w.isNull())
		return -1;

	const Point c = w.center();
	const unsigned int zx = std::clamp<int>(c.x * SwIspStats::kPdafZonesX /
						    static_cast<int>(stats->pdafFrameWidth),
						0, SwIspStats::kPdafZonesX - 1);
	const unsigned int zy = std::clamp<int>(c.y * SwIspStats::kPdafZonesY /
						    static_cast<int>(stats->pdafFrameHeight),
						0, SwIspStats::kPdafZonesY - 1);
	return zy * SwIspStats::kPdafZonesX + zx;
}

int Af::selectZone(const SwIspStats *stats, float &phase, float &confidence) const
{
	/* An autofocus window decides, if its zone has a reliable phase */
	const int window = windowZone(stats);
	if (window >= 0) {
		if (measurePhase(stats, window, phase, confidence) &&
		    confidence >= pdafMinConfidence_)
			return window;
		return -1;
	}

	constexpr unsigned int zx = SwIspStats::kPdafZonesX;
	constexpr unsigned int zy = SwIspStats::kPdafZonesY;
	int best = -1;
	float bestScore = 0.0f;

	for (unsigned int z = 0; z < zx * zy; z++) {
		float p, c;
		if (!measurePhase(stats, z, p, c) || c < pdafMinConfidence_)
			continue;

		const bool cross = z % zx == zx / 2 || z / zx == zy / 2;
		const float score = c + (z == kCentreZone ? pdafCentreBonus_
					 : cross ? pdafCrossBonus_ : 0.0f);
		if (best < 0 || score > bestScore) {
			best = z;
			bestScore = score;
			phase = p;
			confidence = c;
		}
	}

	return best;
}

/*
 * One step of the jumps: move to the position the phase gives, or end them.
 * False when the phase can't be used, to fall back to the contrast scan.
 */
bool Af::pdafJump(IPAContext &context, const SwIspStats *stats)
{
	float phase, confidence;

	/* The first measurement of a search picks the zone, the jumps keep it */
	if (!pdafJumps_) {
		int zone = selectZone(stats, phase, confidence);
		if (zone < 0)
			return false;
		pdafZone_ = zone;
	} else if (!measurePhase(stats, pdafZone_, phase, confidence) ||
		   confidence < pdafMinConfidence_) {
		return false;
	}

	const float error = phase - pdafOffset_;
	LOG(IPASoftIspAf, Debug)
		<< "PD zone " << pdafZone_ << " at " << position_ << ": phase "
		<< phase << " px, confidence " << confidence << ", jump " << pdafJumps_;

	/*
	 * The contrast statistics cover the centre only: outside it, converge
	 * on the phase alone, closer to zero.
	 */
	if (pdafZone_ != kCentreZone) {
		if (std::abs(error) <= pdafSideError_ || pdafJumps_ >= pdafMaxJumps_ + 2) {
			finishPdaf();
			return true;
		}
	} else if (std::abs(error) <= pdafFocusedError_ || pdafJumps_ >= pdafMaxJumps_) {
		fromPdaf_ = true;
		startFinePass(context, position_);
		return true;
	}

	pdafJumps_++;
	moveLens(context, position_ + std::lround(error * pdafDacPerPixel_));
	return true;
}

/* Focused where the phase jumps ended, outside the contrast statistics */
void Af::finishPdaf()
{
	state_ = State::Focused;
	reference_ = 0.0f;
	lowFrames_ = 0;
	focusedLevel_ = 0.0f;
	sceneChanged_ = false;
	stableFrames_ = 0;
	LOG(IPASoftIspAf, Debug) << "Focused at " << position_ << " on zone " << pdafZone_;
}

/* Go from the coarse pass to the fine one, or from the fine pass to the best position */
void Af::finishPass(IPAContext &context)
{
	const bool finePass = state_ == State::Fine;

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
		fineHalfRange_ = coarseStep_ - fineStep_;
		passEnd_ = bestPosition_ + coarseStep_ - fineStep_;
		moveLens(context, bestPosition_ - coarseStep_ + fineStep_);
		bestSharpness_ = -1.0f;
		minSharpness_ = std::numeric_limits<float>::max();
		return;
	}

	/*
	 * After a phase jump, a fine pass without a clear peak means the phase
	 * was wrong (a zone with several depths, little detail): scan the whole
	 * range.
	 */
	if (finePass && fromPdaf_ &&
	    bestSharpness_ - minSharpness_ < bestSharpness_ * kMinPeakRise) {
		LOG(IPASoftIspAf, Debug) << "No peak near the phase, contrast scan";
		fromPdaf_ = false;
		state_ = State::Coarse;
		step_ = coarseStep_;
		passEnd_ = context.configuration.lens.maxPosition;
		bestSharpness_ = -1.0f;
		minSharpness_ = std::numeric_limits<float>::max();
		bestPosition_ = context.configuration.lens.minPosition;
		moveLens(context, context.configuration.lens.minPosition);
		return;
	}

	/*
	 * A fine pass whose sharpest position is at one of its ends hasn't
	 * found the peak (after a phase jump, the phase was off): go on in
	 * that direction, a few times at most.
	 */
	const int32_t passStart = passEnd_ - 2 * fineHalfRange_;
	const bool atHigh = bestPosition_ >= passEnd_ &&
			    passEnd_ < context.configuration.lens.maxPosition;
	const bool atLow = bestPosition_ <= passStart &&
			   passStart > context.configuration.lens.minPosition;
	if (finePass && (atHigh || atLow) && fineExtensions_ < kMaxFineExtensions) {
		fineExtensions_++;
		LOG(IPASoftIspAf, Debug)
			<< "Peak at the " << (atHigh ? "end" : "start")
			<< " of the fine pass, going on";
		startFinePass(context, bestPosition_ +
					       (atHigh ? 1 : -1) * fineHalfRange_);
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
	case State::PdafJump:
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

	if (!pdafPairs_.empty() && stats->valid) {
		float phase, confidence;
		if (measurePhase(stats, pdafZone_, phase, confidence))
			LOG(IPASoftIspAf, Debug)
				<< "frame " << frame << " pd " << stats->pdafSequence
				<< " lens " << position_ << " phase " << phase
				<< " conf " << confidence;
	}

	if (!stats->valid || state_ == State::Idle || frame < settleUntil_)
		return;

	const float sharpness = stats->sum_.g()
				      ? static_cast<float>(stats->sharpness_) / stats->sum_.g()
				      : 0.0f;

	if (state_ == State::PdafJump) {
		if (!pdafJump(context, stats)) {
			/* No usable phase: scan the whole range */
			LOG(IPASoftIspAf, Debug) << "No reliable phase, contrast scan";
			state_ = State::Coarse;
			step_ = coarseStep_;
			passEnd_ = context.configuration.lens.maxPosition;
			bestSharpness_ = -1.0f;
			minSharpness_ = std::numeric_limits<float>::max();
			bestPosition_ = context.configuration.lens.minPosition;
			moveLens(context, context.configuration.lens.minPosition);
		}
		return;
	}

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

		/* A reliable phase error that lasts means the subject moved */
		float phase, confidence;
		if (measurePhase(stats, pdafZone_, phase, confidence) &&
		    confidence >= pdafMinConfidence_ &&
		    std::abs(phase - pdafOffset_) > pdafRefocusError_) {
			if (++pdafOffFrames_ >= pdafRefocusFrames_) {
				LOG(IPASoftIspAf, Debug) << "Phase " << phase << " px, refocusing";
				pdafOffFrames_ = 0;
				startScan(context);
				return;
			}
		} else {
			pdafOffFrames_ = 0;
		}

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
