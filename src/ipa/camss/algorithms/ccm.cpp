/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024, Ideas On Board
 * Copyright (C) 2024-2026, Red Hat Inc.
 */

#include "ccm.h"

#include "libcamera/internal/ipa_helpers.h"
#include "libcamera/internal/matrix.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssCcm)

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Ccm::init(IPAContext &context, const ValueNode &tuningData)
{
	return ccmAlgo_.init(tuningData, context.ctrlMap);
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Ccm::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	return ccmAlgo_.configure(context.activeState.ccm,
				  context.activeState.awb.automatic.colourTemperature);
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Ccm::queueRequest(IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	/* Nothing to do here, the ccm will be calculated in prepare() */
	if (frameContext.awb.autoEnabled)
		return;

	ccmAlgo_.queueRequest(context.activeState.ccm, frameContext.ccm, controls);
}

void Ccm::prepare(IPAContext &context, const uint32_t frame,
		  IPAFrameContext &frameContext, CamssParams *params)
{
	if (frameContext.awb.autoEnabled)
		ccmAlgo_.prepare(context.activeState.ccm, frameContext.ccm,
				 frame, frameContext.awb.colourTemperature);

	Matrix<float, 3, 3> ccm = frameContext.ccm.ccm;

	IpaHelpers::applySaturation<float>(ccm, context.activeState.adjust.saturation);

	/*
	 * a[] contains green input contributions to GBR output
	 * b[] contains blue input contributions to GBR output
	 * c[] contains red input contributions to GBR output
	 * k[] contains offset for GBR output
	 */
	auto colorCorrect = params->block<CamssBlocks::ColorCorrectV1_3>();
	colorCorrect.setEnabled(true);
	colorCorrect->qfactor = 1; /* Select 12sQ8 format for matrix values */
	colorCorrect->a[0] = std::clamp(ccm[1][1], -8.0f, 7.9f) * 256;
	colorCorrect->a[1] = std::clamp(ccm[2][1], -8.0f, 7.9f) * 256;
	colorCorrect->a[2] = std::clamp(ccm[0][1], -8.0f, 7.9f) * 256;
	colorCorrect->b[0] = std::clamp(ccm[1][2], -8.0f, 7.9f) * 256;
	colorCorrect->b[1] = std::clamp(ccm[2][2], -8.0f, 7.9f) * 256;
	colorCorrect->b[2] = std::clamp(ccm[0][2], -8.0f, 7.9f) * 256;
	colorCorrect->c[0] = std::clamp(ccm[1][0], -8.0f, 7.9f) * 256;
	colorCorrect->c[1] = std::clamp(ccm[2][0], -8.0f, 7.9f) * 256;
	colorCorrect->c[2] = std::clamp(ccm[0][0], -8.0f, 7.9f) * 256;
	colorCorrect->k[0] = 0;
	colorCorrect->k[1] = 0;
	colorCorrect->k[2] = 0;
}

void Ccm::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] const SwIspStats *stats,
		  ControlList &metadata)
{
	ccmAlgo_.process(frameContext.ccm, metadata);
}

REGISTER_IPA_ALGORITHM(Ccm, "Ccm")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
