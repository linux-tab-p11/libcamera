/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS ISP Parameters
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#pragma once

#include <optional>
#include <stdint.h>

#include <linux/qcom/camss-config.h>
#include <linux/videodev2.h>

#include <libipa/v4l2_params.h>

namespace libcamera {

namespace ipa::camss {

enum class CamssBlocks : uint16_t {
	AwbGainsV1_4,
	ChromaEnhV1_2,
	ColorCorrectV1_3,
	GlutV1_5,
	LscV3_5,
	BpcAbfV4_1,
	WnrV2_4,
	AsfV3_2,
	GtmV1_2,
	LtmV1_5,
	CsmceV1_1,
};

namespace details {

template<CamssBlocks B>
struct block_type {
};

#define CAMSS_DEFINE_BLOCK_TYPE(id, cfgType, blkType)                    \
	template<>                                                       \
	struct block_type<CamssBlocks::id> {                             \
		using type = struct camss_params_##cfgType;              \
		static constexpr camss_params_block_type blockType =     \
			camss_params_block_type::CAMSS_PARAMS_##blkType; \
	}

CAMSS_DEFINE_BLOCK_TYPE(AwbGainsV1_4, wb_gain_v1_4, WB_GAIN_V1_4);
CAMSS_DEFINE_BLOCK_TYPE(ChromaEnhV1_2, chroma_enhan_v1_2, CHROMA_ENHAN_V1_2);
CAMSS_DEFINE_BLOCK_TYPE(ColorCorrectV1_3, color_correct_v1_3, COLOR_CORRECT_V1_3);
CAMSS_DEFINE_BLOCK_TYPE(GlutV1_5, glut_v1_5, GLUT_V1_5);
CAMSS_DEFINE_BLOCK_TYPE(LscV3_5, lsc_v3_5, LSC_V3_5);
CAMSS_DEFINE_BLOCK_TYPE(BpcAbfV4_1, bpcabf_v4_1, BPCABF_V4_1);
CAMSS_DEFINE_BLOCK_TYPE(WnrV2_4, wnr_v2_4, WNR_V2_4);
CAMSS_DEFINE_BLOCK_TYPE(AsfV3_2, asf_v3_2, ASF_V3_2);
CAMSS_DEFINE_BLOCK_TYPE(GtmV1_2, gtm_v1_2, GTM_V1_2);
CAMSS_DEFINE_BLOCK_TYPE(LtmV1_5, ltm_v1_5, LTM_V1_5);
CAMSS_DEFINE_BLOCK_TYPE(CsmceV1_1, csmce_v1_1, CSMCE_V1_1);

struct param_traits {
	using id_type = CamssBlocks;

	template<id_type Id>
	using id_to_details = block_type<Id>;
};

} /* namespace details */

class CamssParams : public V4L2Params<details::param_traits>
{
public:
	CamssParams(std::span<uint8_t> data)
		: V4L2Params(data, V4L2_ISP_PARAMS_VERSION_V1)
	{
	}
};

/*
 * The parameters of a frame: the OPE processes it, the VFE takes parameters
 * that change seldom (the lens shading), when one of its buffers is free.
 */
struct Params {
	CamssParams ope;
	std::optional<CamssParams> vfe;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
