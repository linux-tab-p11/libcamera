/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023-2026 Red Hat Inc.
 *
 * Authors:
 * Hans de Goede <hdegoede@redhat.com>
 *
 * DebayerParams header
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/vector.h"

namespace libcamera {

struct DebayerParams {
	Matrix<float, 3, 3> combinedMatrix = { { 1.0, 0.0, 0.0,
						 0.0, 1.0, 0.0,
						 0.0, 0.0, 1.0 } };
	RGB<double> blackLevel = RGB<double>({ 0.0, 0.0, 0.0 });
	float gamma = 1.0;
	float contrastExp = 1.0;
	RGB<double> gains = RGB<double>({ 1.0, 1.0, 1.0 });

	/**
	 * To prevent OpenGL alignment issues, the number of bytes in each row
	 * must be a multiple of 4 (the initial value of GL_UNPACK_ALIGNMENT)
	 * and lscLut is also aligned to 4 bytes.
	 **/
	static constexpr unsigned int kLscGridSize = 17;
	static constexpr unsigned int kLscValuesPerCell = 4;
	static constexpr unsigned int kLscBytesPerCell =
		kLscValuesPerCell * sizeof(uint8_t);
	using LscLookupTable =
		std::array<uint8_t, kLscGridSize * kLscGridSize * kLscValuesPerCell>;
	static constexpr auto identityLscLut = [] {
		LscLookupTable lut = {};
		/* lut.fill(64) could be used, but it fails with older gcc versions */
		for (size_t i = 0; kLscValuesPerCell * i < lut.size(); i++) {
			lut[i * kLscValuesPerCell + 0] = 64; /* == UQ<2, 6>(1.0f).quantized() */
			lut[i * kLscValuesPerCell + 1] = 64;
			lut[i * kLscValuesPerCell + 2] = 64;
		}
		return lut;
	}();
	alignas(4) LscLookupTable lscLut = identityLscLut;
	uint64_t lscLutVersion = 0;

	/*
	 * Lens shading mesh for the VFE (LscMesh algorithm): gains for the R,
	 * Gr, Gb and B channels on a grid spanning the whole sensor pixel array,
	 * in the sensor native orientation, stored row-major.
	 */
	static constexpr unsigned int kLscMaxGridSize = 32;
	bool lscEnabled = false;
	unsigned int lscGridWidth = 0;
	unsigned int lscGridHeight = 0;
	std::array<float, kLscMaxGridSize * kLscMaxGridSize> lscGains[4] = {};

	/*
	 * Correction of the residual colour shading left by the lens shading
	 * grids (tintless): gains for the red and the blue channels on a grid
	 * of nodes spanning the frame, edges included, in the frame
	 * orientation, stored row-major. They multiply the lens shading gains.
	 */
	static constexpr unsigned int kTintlessGridWidth = 17;
	static constexpr unsigned int kTintlessGridHeight = 13;
	bool tintlessEnabled = false;
	std::array<float, kTintlessGridWidth * kTintlessGridHeight> tintlessGains[2] = {};

	/*
	 * Phase detection autofocus pixels, corrected from their same colour
	 * horizontal neighbours: a pattern repeated with the given period over
	 * the pixel array, in the frame orientation, in modes without binning.
	 */
	static constexpr unsigned int kPdMaxPixels = 32;
	bool pdEnabled = false;
	unsigned int pdPeriodWidth = 0;
	unsigned int pdPeriodHeight = 0;
	unsigned int pdCount = 0;
	std::array<uint16_t, kPdMaxPixels> pdX = {};
	std::array<uint16_t, kPdMaxPixels> pdY = {};

	/*
	 * Bad pixel correction and adaptive Bayer filter of the hardware ISPs
	 * that have them (the OPE of the Qualcomm CAMSS), in the units of the
	 * hardware registers. The CPU debayer ignores them.
	 */
	static constexpr unsigned int kAbfNoiseLutSize = 65;
	struct BpcAbf {
		uint8_t bpcFmax, bpcFmin, bpcMaxShift, bpcMinShift;
		uint16_t bpcOffset;
		uint8_t fmax, fmin;
		uint16_t bpcFilterOffset, bccOffset, correctionThresh;
		uint16_t anchorLo, anchorGap;
		uint16_t rbLo, grgbLo;
		int16_t rbSlope, grgbSlope;
		uint8_t rbShift, grgbShift;
		bool hotPixelCorrectionDisable, coldPixelCorrectionDisable;
		bool sameChannelRecovery;
		std::array<uint8_t, 3> distanceKerRb, distanceKerGrgb;
		std::array<uint8_t, 4> curveOffset;
		std::array<uint16_t, kAbfNoiseLutSize> noiseLut;
	};
	bool bpcAbfEnabled = false;
	BpcAbf bpcAbf = {};

	/*
	 * Wavelet noise reduction of the hardware ISPs that have one (the OPE
	 * of the Qualcomm CAMSS), in the units of the hardware registers. The
	 * CPU debayer ignores it.
	 */
	struct Wnr {
		std::array<uint8_t, 3> lumaLayerEnable, lumaWeight;
		std::array<uint8_t, 3> lumaRadialEnable, lumaWeightRadialEnable;
		std::array<uint16_t, 3> lumaThreshold;
		std::array<uint32_t, 3> lumaNoiseInv;
		std::array<uint8_t, 4> chromaLayerEnable, chromaWeight, chromaFlag;
		std::array<uint8_t, 4> chromaRadialEnable, chromaWeightRadialEnable;
		std::array<std::array<uint16_t, 4>, 2> chromaThreshold;
		std::array<std::array<uint32_t, 4>, 2> chromaNoiseInv;
		std::array<uint16_t, 4> radialAnchor;
		std::array<uint8_t, 4> lumaStrengthCf, lumaWeightCf;
		std::array<uint8_t, 4> chromaStrengthCf, chromaWeightCf;
	};
	bool wnrEnabled = false;
	Wnr wnr = {};

	/*
	 * Adaptive spatial filter (sharpening) of the hardware ISPs that have
	 * one (the OPE of the Qualcomm CAMSS), in the units of the hardware
	 * registers. The CPU debayer ignores it.
	 */
	static constexpr unsigned int kAsfLuts = 8;
	static constexpr unsigned int kAsfLutSize = 256;
	struct Asf {
		uint8_t mode, strength;
		uint8_t lumaTarget, gainCap;
		uint8_t medianBlendUpper, medianBlendLower;
		uint8_t activityClampThreshold;
		int16_t clampUpper, clampLower;
		std::array<uint8_t, 8> nzFlags;
		std::array<int16_t, 10> sharpenCoeff, lpfCoeff;
		std::array<uint8_t, 5> contrastCoeff;
		std::array<uint16_t, 4> radialAnchor, activityCf, gainCf;
		std::array<std::array<uint8_t, kAsfLutSize>, kAsfLuts> lut;
	};
	bool asfEnabled = false;
	Asf asf = {};

	/*
	 * Global tone mapping of the hardware ISPs that have one (the OPE of
	 * the Qualcomm CAMSS): gains (Q10) at the knots of the input levels.
	 * The CPU debayer ignores it.
	 */
	static constexpr unsigned int kGtmKnots = 65;
	bool gtmEnabled = false;
	std::array<uint16_t, kGtmKnots> gtmGain = {};

	/*
	 * Chroma suppression and memory colours of the hardware ISPs that have
	 * them (the CSMCE module of the Qualcomm OPE): its configuration
	 * registers. The CPU debayer ignores them.
	 */
	static constexpr unsigned int kCsmceRegs = 12;
	bool csmceEnabled = false;
	std::array<uint32_t, kCsmceRegs> csmceCfg = {};

	/*
	 * Local tone mapping of the hardware ISPs that have one (the OPE of
	 * the Qualcomm CAMSS), in the units of the hardware: module flags,
	 * RGB to Y weights, interpolation configuration and the packed lookup
	 * tables. The CPU debayer ignores it.
	 */
	static constexpr unsigned int kLtmLutSize = 248;
	struct Ltm {
		uint8_t flags;
		std::array<uint8_t, 4> rgb2y;
		std::array<uint16_t, 2> ipCfg;
		uint16_t dcMinStep;
		std::array<uint32_t, kLtmLutSize> lut;
	};
	bool ltmEnabled = false;
	Ltm ltm = {};
};

} /* namespace libcamera */
