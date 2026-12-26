/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Chroma suppression and memory colours of hardware ISPs
 */

#include "csmce.h"

#include <algorithm>
#include <vector>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssCsmce)

/**
 * \class Csmce
 * \brief Chroma suppression and memory colour enhancement
 *
 * The CSMCE module of the Qualcomm OPE lowers the chroma of the darkest and
 * brightest pixels and adjusts three memory colour ranges. The camera tuning
 * has a single region, for all the light levels: the tuning file holds its
 * registers, computed and packed for the OPE, and the algorithm passes them
 * on.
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
		LOG(IPACamssCsmce, Error) << "Expected " << cfg_.size() << " registers";
		return -EINVAL;
	}

	std::copy(cfg.begin(), cfg.end(), cfg_.begin());

	return 0;
}

void Csmce::prepare([[maybe_unused]] IPAContext &context,
		    [[maybe_unused]] const uint32_t frame,
		    [[maybe_unused]] IPAFrameContext &frameContext,
		    Params *params)
{
	auto csmce = params->ope.block<CamssBlocks::CsmceV1_1>();

	csmce.setEnabled(true);
	std::copy(cfg_.begin(), cfg_.end(), csmce->cfg);
}

REGISTER_IPA_ALGORITHM(Csmce, "Csmce")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
