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
	RGB<float> blackLevel = RGB<float>({ 0.0, 0.0, 0.0 });
	float gamma = 1.0;
	float contrastExp = 1.0;
	RGB<float> gains = RGB<float>({ 1.0, 1.0, 1.0 });

	/*
	 * Lens shading correction: gains for the R, Gr, Gb and B channels on a
	 * grid spanning the whole sensor pixel array, in the sensor native
	 * orientation, stored row-major.
	 */
	static constexpr unsigned int kLscMaxGridSize = 32;
	bool lscEnabled = false;
	unsigned int lscGridWidth = 0;
	unsigned int lscGridHeight = 0;
	std::array<float, kLscMaxGridSize * kLscMaxGridSize> lscGains[4] = {};
};

} /* namespace libcamera */
