/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Flicker detection from the row sums of hardware ISPs
 */

#pragma once

#include <array>

#include <libcamera/base/utils.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Flicker : public Algorithm
{
public:
	Flicker() = default;
	~Flicker() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	/* Candidate flicker frequencies: 100 Hz (50 Hz mains), 120 Hz (60 Hz) */
	static constexpr std::array<double, 2> kFrequencies = { 100.0, 120.0 };
	/* Drift of the bands per frame, in cycles, to see them in the ratio */
	static constexpr double kMinDrift = 0.12;
	/* Smallest amplitude of the bands, relative to the level */
	static constexpr double kMinAmplitude = 0.002;
	/* Amplitude over the other frequency when the bands of both move */
	static constexpr double kMinRatio = 1.5;

	double fit(const SwIspStats *stats, double lineDuration, double frequency,
		   double *noise) const;

	utils::Duration defaultPeriod_;
	double threshold_ = 4.0;
	unsigned int confirmFrames_ = 6;

	std::array<uint32_t, SwIspStats::kRowSumsSize> previous_;
	unsigned int previousCount_ = 0;
	uint32_t previousSequence_ = 0;
	uint64_t previousTimestamp_ = 0;
	std::array<unsigned int, 2> hits_ = {};
	utils::Duration period_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
