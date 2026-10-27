/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus
 */

#pragma once

#include <libcamera/control_ids.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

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
	};

	void startScan(IPAContext &context);
	void moveLens(IPAContext &context, int32_t position);
	void finishPass(IPAContext &context);

	/* Tuning */
	int32_t coarseStep_;
	int32_t fineStep_;
	unsigned int settleFrames_;
	unsigned int startupFrames_;
	float rescanRatio_;
	unsigned int rescanFrames_;
	float sceneChange_;
	int32_t fallbackPosition_;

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

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
