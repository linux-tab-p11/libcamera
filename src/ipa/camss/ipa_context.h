/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024-2026 Red Hat, Inc.
 */

#pragma once

#include <array>
#include <memory>
#include <stdint.h>

#include <linux/qcom/camss-config.h>

#include <libcamera/controls.h>

#include <libipa/agc.h>
#include <libipa/awb.h>
#include <libipa/camera_sensor_helper.h>
#include <libipa/ccm.h>
#include <libipa/fc_queue.h>

#include "core_ipa_interface.h"

namespace libcamera {

namespace ipa::camss {

struct IPASessionConfiguration {
	ipa::agc::Session agc;
	struct {
		uint16_t level;
	} blc;

	/* Range of the focus lens, when the camera has one */
	struct {
		bool available;
		int32_t minPosition;
		int32_t maxPosition;
	} lens;
};

struct IPAActiveState {
	ipa::awb::ActiveState awb;
	ipa::ccm::ActiveState ccm;
	ipa::agc::ActiveState agc;

	struct {
		float gamma;
		/* 0..2 range, 1.0 = normal */
		float contrast;
		float saturation;
		bool updateGlut;
	} adjust;

	struct {
		/* Period of the flicker of the lights, zero for none */
		utils::Duration period;
	} flicker;

	/*
	 * Lens shading gains of the tables of the LscMesh algorithm, without
	 * the tintless correction, for the R, G and B channels at the nodes of
	 * the VFE mesh, which spans the frame, row-major
	 */
	struct {
		bool valid;
		std::array<std::array<float, CAMSS_LSC_MESH_SIZE_V3_5>, 3> gains;
	} lsc;

	/*
	 * Correction of the residual colour shading by the Tintless algorithm:
	 * gains of the R and B channels at the nodes of the VFE mesh, which
	 * multiply the lens shading gains
	 */
	struct {
		bool enabled;
		std::array<std::array<float, CAMSS_LSC_MESH_SIZE_V3_5>, 2> gains;
	} tintless;

	/* Focus lens position set by the Af algorithm, and whether it changed */
	struct {
		int32_t lensPosition;
		bool lensUpdated;
	} af;
};

struct IPAFrameContext : public FrameContext {
	ipa::awb::FrameContext awb;
	ipa::ccm::FrameContext ccm;
	ipa::agc::FrameContext agc;

	struct {
		uint32_t exposure;
		double gain;
	} sensor;

	float gamma;
	float contrast;
	float saturation;
};

struct IPAContext {
	IPAContext(unsigned int frameContextSize)
		: frameContexts(frameContextSize)
	{
	}

	IPACameraSensorInfo sensorInfo;
	ControlInfoMap sensorControls;
	std::unique_ptr<CameraSensorHelper> camHelper;
	IPASessionConfiguration configuration;
	IPAActiveState activeState;
	FCQueue<IPAFrameContext> frameContexts;
	ControlInfoMap::Map ctrlMap;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
