/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Global tone mapping of hardware ISPs
 */

#pragma once

#include <array>

#include <linux/qcom/camss-config.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Gtm : public Algorithm
{
public:
	Gtm() = default;
	~Gtm() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Params *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	/* Tuning */
	float middleTone_;
	float strength_;
	float maxGain_;
	float temporalWeight_;
	float minPercentile_;
	float maxPercentile_;
	float minThreshold_;
	float whitePoint_;
	float outputMax_;

	/* State */
	bool filterValid_ = false;
	float key_ = 0.0f;
	float a_ = 0.0f;
	float min_ = 0.0f;
	bool curveValid_ = false;
	std::array<uint16_t, CAMSS_GTM_KNOTS_V1_2> gain_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
