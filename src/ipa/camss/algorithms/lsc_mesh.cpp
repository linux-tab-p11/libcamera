/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#include "lsc_mesh.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/transform.h>

#include "libcamera/internal/bayer_format.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssLscMesh)

/**
 * \class LscMesh
 * \brief Lens shading correction from gain grids
 *
 * The tuning data holds grids of gains for each Bayer channel, spanning the
 * whole sensor pixel array in the sensor native orientation (without flips).
 * A single set of grids applies in every condition:
 *
 * \code{.yaml}
 * - LscMesh:
 *     grid: [ 17, 13 ]	# width, height
 *     strength: 1.0	# optional, scales the correction
 *     r: [ ... ]	# width x height gains, row-major
 *     gr: [ ... ]
 *     gb: [ ... ]
 *     b: [ ... ]
 * \endcode
 *
 * Or the grids depend on the colour temperature and on the analogue gain,
 * like the shading tables of camera modules usually do: the correction gets
 * weaker in low light, where it would mostly amplify noise.
 *
 * \code{.yaml}
 * - LscMesh:
 *     grid: [ 17, 13 ]
 *     levels:
 *       - gain: [ 1.0, 4.0 ]		# analogue gain range
 *         sets:
 *           - ct: [ 0, 2900 ]		# colour temperature range
 *             r: [ ... ]
 *             gr: [ ... ]
 *             gb: [ ... ]
 *             b: [ ... ]
 *           - ct: [ 3400, 4100 ]
 *             ...
 *       - gain: [ 16.0, 28.0 ]
 *         sets: ...
 * \endcode
 *
 * Inside a range the grids of the range apply; between two ranges they are
 * interpolated linearly, and beyond the outer ranges the nearest ones apply.
 *
 * The VFE corrects the frames with a mesh of gains spanning the image out of
 * the sensor, by position in the 2x2 Bayer pattern: the algorithm samples
 * the grids at the nodes of the mesh, through the analogue crop and the flips
 * of the sensor, multiplies the mesh by the gains of the Tintless algorithm,
 * and sends it when it changes.
 */

namespace {

/* Largest grid of the tuning data, to bound its size */
constexpr unsigned int kMaxGridSize = 64;

/* Colour temperature and gain changes that update the grids */
constexpr unsigned int kCtThreshold = 100;
constexpr float kGainThreshold = 0.05f;

/*
 * Weights to interpolate between consecutive ranges for x: the index of the
 * first range and the weight of the next one.
 */
template<typename T, typename F>
std::pair<size_t, float> rangeWeights(const std::vector<T> &ranges, float x,
				      F bounds)
{
	if (ranges.size() == 1)
		return { 0, 0.0f };

	for (size_t i = 0; i < ranges.size(); i++) {
		auto [lo, hi] = bounds(ranges[i]);
		if (x <= hi) {
			if (x >= lo || i == 0)
				return { i, 0.0f };

			auto [plo, phi] = bounds(ranges[i - 1]);
			float w = (x - phi) / std::max(lo - phi, 1e-3f);
			return { i - 1, std::clamp(w, 0.0f, 1.0f) };
		}
	}

	return { ranges.size() - 1, 0.0f };
}

void blend(const std::array<std::vector<float>, 4> &a,
	   const std::array<std::vector<float>, 4> &b, float w,
	   std::array<std::vector<float>, 4> &out)
{
	for (unsigned int c = 0; c < 4; c++) {
		out[c].resize(a[c].size());
		for (size_t i = 0; i < a[c].size(); i++)
			out[c][i] = a[c][i] + (b[c][i] - a[c][i]) * w;
	}
}

} /* namespace */

int LscMesh::parseTables(const ValueNode &node, float strength, Tables &tables) const
{
	static constexpr const char *channels[] = { "r", "gr", "gb", "b" };

	for (unsigned int c = 0; c < 4; c++) {
		std::vector<float> gains =
			node[channels[c]].get<std::vector<float>>().value_or(std::vector<float>{});
		if (gains.size() != gridWidth_ * gridHeight_) {
			LOG(IPACamssLscMesh, Error)
				<< "Invalid '" << channels[c] << "' gains: expected "
				<< gridWidth_ * gridHeight_ << " values, got "
				<< gains.size();
			return -EINVAL;
		}

		for (float &gain : gains)
			gain = 1.0f + (std::max(gain, 0.0f) - 1.0f) * strength;

		tables[c] = std::move(gains);
	}

	return 0;
}

int LscMesh::parseLevel(const ValueNode &node, float strength, Level &level) const
{
	std::vector<float> gain =
		node["gain"].get<std::vector<float>>().value_or(std::vector<float>{ 1.0f, 1.0f });
	if (gain.size() != 2 || gain[0] > gain[1]) {
		LOG(IPACamssLscMesh, Error) << "Invalid 'gain' range";
		return -EINVAL;
	}
	level.gainMin = gain[0];
	level.gainMax = gain[1];

	for (const auto &setNode : node["sets"].asList()) {
		Set set;
		std::vector<unsigned int> ct =
			setNode["ct"].get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
		if (ct.size() != 2 || ct[0] > ct[1]) {
			LOG(IPACamssLscMesh, Error) << "Invalid 'ct' range";
			return -EINVAL;
		}
		set.ctMin = ct[0];
		set.ctMax = ct[1];

		int ret = parseTables(setNode, strength, set.gains);
		if (ret)
			return ret;

		level.sets.push_back(std::move(set));
	}

	if (level.sets.empty()) {
		LOG(IPACamssLscMesh, Error) << "Level without sets";
		return -EINVAL;
	}

	std::sort(level.sets.begin(), level.sets.end(),
		  [](const Set &a, const Set &b) { return a.ctMin < b.ctMin; });

	return 0;
}

int LscMesh::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	std::vector<unsigned int> grid =
		tuningData["grid"].get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
	if (grid.size() != 2 || grid[0] < 2 || grid[1] < 2 ||
	    grid[0] > kMaxGridSize || grid[1] > kMaxGridSize) {
		LOG(IPACamssLscMesh, Error) << "Invalid 'grid' size";
		return -EINVAL;
	}

	gridWidth_ = grid[0];
	gridHeight_ = grid[1];

	const float strength = tuningData["strength"].get<float>(1.0f);
	int ret;

	if (tuningData.contains("levels")) {
		for (const auto &levelNode : tuningData["levels"].asList()) {
			Level level;
			ret = parseLevel(levelNode, strength, level);
			if (ret)
				return ret;
			levels_.push_back(std::move(level));
		}

		if (levels_.empty()) {
			LOG(IPACamssLscMesh, Error) << "No levels";
			return -EINVAL;
		}

		std::sort(levels_.begin(), levels_.end(),
			  [](const Level &a, const Level &b) { return a.gainMin < b.gainMin; });
	} else {
		Level level{ 0.0f, 0.0f, {} };
		Set set{ 0, 0, {} };

		ret = parseTables(tuningData, strength, set.gains);
		if (ret)
			return ret;

		level.sets.push_back(std::move(set));
		levels_.push_back(std::move(level));
	}

	LOG(IPACamssLscMesh, Debug)
		<< "Lens shading grid " << gridWidth_ << "x" << gridHeight_
		<< ", " << levels_.size() << " gain level(s), strength " << strength;

	return 0;
}

void LscMesh::interpolateCt(const Level &level, unsigned int ct, Tables &out) const
{
	auto [i, w] = rangeWeights(level.sets, static_cast<float>(ct),
				   [](const Set &s) {
					   return std::pair<float, float>(s.ctMin, s.ctMax);
				   });

	if (w == 0.0f)
		out = level.sets[i].gains;
	else
		blend(level.sets[i].gains, level.sets[i + 1].gains, w, out);
}

int LscMesh::configure([[maybe_unused]] IPAContext &context,
		       const IPAConfigInfo &configInfo)
{
	static constexpr unsigned int R = 0, Gr = 1, Gb = 2, B = 3;

	switch (static_cast<BayerFormat::Order>(configInfo.bayerOrder)) {
	case BayerFormat::BGGR:
		channel_ = { B, Gb, Gr, R };
		break;
	case BayerFormat::GBRG:
		channel_ = { Gb, B, R, Gr };
		break;
	case BayerFormat::GRBG:
		channel_ = { Gr, R, B, Gb };
		break;
	case BayerFormat::RGGB:
		channel_ = { R, Gr, Gb, B };
		break;
	default:
		LOG(IPACamssLscMesh, Error) << "The sensor gives no Bayer frames";
		return -EINVAL;
	}

	Transform transform = static_cast<Transform>(configInfo.transform);
	hflip_ = !!(transform & Transform::HFlip);
	vflip_ = !!(transform & Transform::VFlip);

	valid_ = false;
	meshQueued_ = false;

	return 0;
}

/*
 * Sample the grids of current_ at the nodes of the VFE mesh, and give the
 * gains by colour to the tintless correction
 */
void LscMesh::sampleMesh(IPAContext &context)
{
	constexpr unsigned int meshW = CAMSS_LSC_MESH_WIDTH_V3_5;
	constexpr unsigned int meshH = CAMSS_LSC_MESH_HEIGHT_V3_5;
	const Rectangle &crop = context.sensorInfo.analogCrop;
	const Size active = context.sensorInfo.activeArea.size();

	for (unsigned int y = 0; y < meshH; y++) {
		float fy = static_cast<float>(y) / (meshH - 1);
		if (vflip_)
			fy = 1.0f - fy;
		float py = (crop.y + fy * crop.height) / active.height;
		float gy = std::clamp(py, 0.0f, 1.0f) * (gridHeight_ - 1);
		unsigned int y0 = std::min(static_cast<unsigned int>(gy), gridHeight_ - 2);
		float wy = gy - y0;

		for (unsigned int x = 0; x < meshW; x++) {
			float fx = static_cast<float>(x) / (meshW - 1);
			if (hflip_)
				fx = 1.0f - fx;
			float px = (crop.x + fx * crop.width) / active.width;
			float gx = std::clamp(px, 0.0f, 1.0f) * (gridWidth_ - 1);
			unsigned int x0 = std::min(static_cast<unsigned int>(gx), gridWidth_ - 2);
			float wx = gx - x0;
			unsigned int i0 = y0 * gridWidth_ + x0;
			unsigned int i1 = i0 + gridWidth_;

			for (unsigned int pos = 0; pos < 4; pos++) {
				const std::vector<float> &g = current_[channel_[pos]];
				base_[pos][y * meshW + x] =
					(g[i0] * (1 - wx) + g[i0 + 1] * wx) * (1 - wy) +
					(g[i1] * (1 - wx) + g[i1 + 1] * wx) * wy;
			}
		}
	}

	static constexpr unsigned int R = 0, Gr = 1, Gb = 2, B = 3;
	auto &lsc = context.activeState.lsc;
	for (unsigned int pos = 0; pos < 4; pos++) {
		const unsigned int ch = channel_[pos];
		if (ch == R)
			lsc.gains[0] = base_[pos];
		else if (ch == B)
			lsc.gains[2] = base_[pos];
	}
	for (unsigned int i = 0; i < CAMSS_LSC_MESH_SIZE_V3_5; i++) {
		float g = 0.0f;
		for (unsigned int pos = 0; pos < 4; pos++)
			if (channel_[pos] == Gr || channel_[pos] == Gb)
				g += base_[pos][i];
		lsc.gains[1][i] = g / 2;
	}
	lsc.valid = true;
}

void LscMesh::prepare(IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      Params *params)
{
	/*
	 * The colour temperature of the AWB state: the algorithm may run before
	 * the AWB prepares the frame context.
	 */
	const auto &awb = context.activeState.awb;
	unsigned int ct = awb.autoEnabled ? awb.automatic.colourTemperature
					  : awb.manual.colourTemperature;
	const auto &agc = context.activeState.agc;
	float gain = static_cast<float>(agc.autoGainEnabled ? agc.automatic.gain
							    : agc.manual.gain);

	if (!valid_ || utils::abs_diff(ct, lastCt_) >= kCtThreshold ||
	    std::abs(gain - lastGain_) >= kGainThreshold * lastGain_) {
		auto [l, w] = rangeWeights(levels_, gain,
					   [](const Level &lv) {
						   return std::pair<float, float>(lv.gainMin, lv.gainMax);
					   });
		interpolateCt(levels_[l], ct, current_);
		if (w != 0.0f) {
			Tables next;
			interpolateCt(levels_[l + 1], ct, next);
			blend(current_, next, w, current_);
		}

		lastCt_ = ct;
		lastGain_ = gain;
		valid_ = true;

		sampleMesh(context);
	}

	/* The mesh of the VFE: the gains of the tables with the tintless ones */
	static constexpr unsigned int R = 0, B = 3;
	const auto &tintless = context.activeState.tintless;
	for (unsigned int pos = 0; pos < 4; pos++) {
		const unsigned int ch = channel_[pos];
		const bool tinted = tintless.enabled && (ch == R || ch == B);

		for (unsigned int i = 0; i < CAMSS_LSC_MESH_SIZE_V3_5; i++) {
			float v = base_[pos][i];
			if (tinted)
				v *= tintless.gains[ch == R ? 0 : 1][i];
			uint16_t q10 = std::clamp(std::lround(v * 1024.0f), 0L, 0x1fffL);
			if (mesh_[pos][i] != q10) {
				mesh_[pos][i] = q10;
				meshQueued_ = false;
			}
		}
	}

	if (meshQueued_ || !params->vfe)
		return;

	auto block = params->vfe->block<CamssBlocks::LscV3_5>();
	block->black_level = context.configuration.blc.level;
	for (unsigned int pos = 0; pos < 4; pos++)
		std::copy(mesh_[pos].begin(), mesh_[pos].end(), block->gain[pos]);
	meshQueued_ = true;

	LOG(IPACamssLscMesh, Debug)
		<< "VFE lens shading: centre " << mesh_[0][CAMSS_LSC_MESH_SIZE_V3_5 / 2]
		<< ", corner " << mesh_[0][0] << " " << mesh_[1][0]
		<< " " << mesh_[2][0] << " " << mesh_[3][0] << " (Q10), tintless "
		<< tintless.enabled;
}

REGISTER_IPA_ALGORITHM(LscMesh, "LscMesh")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
