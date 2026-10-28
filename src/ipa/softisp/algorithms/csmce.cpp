/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Chroma suppression and memory colours of hardware ISPs
 */

#include "csmce.h"

#include <algorithm>
#include <vector>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspCsmce)

/**
 * \class Csmce
 * \brief Chroma suppression and memory colour enhancement
 *
 * The CSMCE module of the Qualcomm OPE lowers the chroma of the darkest and
 * brightest pixels and adjusts three memory colour ranges. The camera tuning
 * has a single region, for all the light levels: the tuning file holds its
 * registers, computed and packed for the OPE, and the
 * algorithm passes them on. The CPU debayer ignores them.
 *
 * Tuning:
 *
 *   - Csmce:
 *       cfg: [ ... ]	# 12 configuration registers
 */

int Csmce::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	std::vector<uint32_t> cfg =
		tuningData["cfg"].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});

	if (cfg.size() != cfg_.size()) {
		LOG(IPASoftIspCsmce, Error) << "Expected " << cfg_.size() << " registers";
		return -EINVAL;
	}

	std::copy(cfg.begin(), cfg.end(), cfg_.begin());

	return 0;
}

void Csmce::prepare([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const uint32_t frame,
		    [[maybe_unused]] IPAFrameContext &frameContext,
		    DebayerParams *params)
{
	params->csmceEnabled = true;
	params->csmceCfg = cfg_;
}

REGISTER_IPA_ALGORITHM(Csmce, "Csmce")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
