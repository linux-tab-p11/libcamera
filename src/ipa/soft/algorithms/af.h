/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus
 */

#pragma once

#include <vector>

#include <libcamera/geometry.h>

#include <libcamera/control_ids.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::soft::algorithms {

class Af : public Algorithm
{
public:
	Af() = default;
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	enum class State {
		Idle,
		Coarse,
		Fine,
		Focused,
		PdafJump,
	};

	/* Phase detection: A and B samples of a pair, in the period of 16x16 */
	struct PdafPair {
		unsigned int rowA, rowB, col;
		unsigned int x;		/* pixel of the column in the period */
	};

	void startScan(IPAContext &context);
	void moveLens(IPAContext &context, int32_t position);
	void finishPass(IPAContext &context);
	bool measurePhase(const SwIspStats *stats, unsigned int zone,
			  float &phase, float &confidence) const;
	int selectZone(const SwIspStats *stats, float &phase, float &confidence) const;
	bool pdafJump(IPAContext &context, const SwIspStats *stats);
	void startFinePass(IPAContext &context, int32_t centre);
	void finishPdaf(IPAContext &context);

	/* Tuning */
	int32_t coarseStep_;
	int32_t fineStep_;
	unsigned int settleFrames_;
	unsigned int startupFrames_;
	float rescanRatio_;
	unsigned int rescanFrames_;
	float sceneChange_;
	int32_t fallbackPosition_;

	/* Phase detection tuning */
	std::vector<PdafPair> pdafPairs_;
	float pdafDacPerPixel_ = 0.0f;
	float pdafOffset_ = 0.0f;
	float pdafMinConfidence_ = 0.6f;
	float pdafMaxShift_ = 96.0f;
	float pdafFocusedError_ = 1.5f;
	float pdafRefocusError_ = 4.0f;
	unsigned int pdafRefocusFrames_ = 5;
	unsigned int pdafMaxJumps_ = 3;
	static constexpr unsigned int kCentreZone = 4;
	unsigned int pdafZone_ = kCentreZone;
	float pdafCentreBonus_ = 0.05f;
	float pdafCrossBonus_ = 0.02f;
	float pdafSideError_ = 0.5f;
	int32_t pdafFineRange_ = 32;

	/* Autofocus windows, in the frame out of the sensor */
	controls::AfMeteringEnum metering_ = controls::AfMeteringAuto;
	std::vector<Rectangle> windows_;
	int windowZone(const SwIspStats *stats) const;

	/* Phase detection state */
	unsigned int pdafJumps_ = 0;
	static constexpr unsigned int kMaxFineExtensions = 6;
	unsigned int fineExtensions_ = 0;
	bool fromPdaf_ = false;
	int32_t fineHalfRange_ = 0;
	unsigned int pdafOffFrames_ = 0;

	controls::AfModeEnum mode_;
	State state_;
	int32_t position_;
	int32_t passEnd_;
	int32_t step_;
	int32_t bestPosition_;
	float bestSharpness_;
	float minSharpness_;
	uint32_t lastFrame_;
	uint32_t settleUntil_;
	float reference_;
	unsigned int lowFrames_;
	float focusedLevel_;
	float lastLevel_;
	bool sceneChanged_;
	unsigned int stableFrames_;
};

} /* namespace ipa::soft::algorithms */

} /* namespace libcamera */
