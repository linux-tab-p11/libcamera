/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#include "lsc_mesh.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspLscMesh)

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
 * The debayer, or the hardware, maps every frame pixel to the pixel array and
 * interpolates the gains bilinearly.
 */

namespace {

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
			LOG(IPASoftIspLscMesh, Error)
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
		LOG(IPASoftIspLscMesh, Error) << "Invalid 'gain' range";
		return -EINVAL;
	}
	level.gainMin = gain[0];
	level.gainMax = gain[1];

	for (const auto &setNode : node["sets"].asList()) {
		Set set;
		std::vector<unsigned int> ct =
			setNode["ct"].get<std::vector<unsigned int>>().value_or(std::vector<unsigned int>{});
		if (ct.size() != 2 || ct[0] > ct[1]) {
			LOG(IPASoftIspLscMesh, Error) << "Invalid 'ct' range";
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
		LOG(IPASoftIspLscMesh, Error) << "Level without sets";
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
	    grid[0] > DebayerParams::kLscMaxGridSize ||
	    grid[1] > DebayerParams::kLscMaxGridSize) {
		LOG(IPASoftIspLscMesh, Error) << "Invalid 'grid' size";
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
			LOG(IPASoftIspLscMesh, Error) << "No levels";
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

	LOG(IPASoftIspLscMesh, Debug)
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

void LscMesh::prepare(IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      DebayerParams *params)
{
	/*
	 * The colour temperature of the AWB state: the algorithm may run before
	 * the AWB prepares the frame context.
	 */
	const auto &awb = context.activeState.awb;
	unsigned int ct = awb.autoEnabled ? awb.automatic.colourTemperature
					  : awb.manual.colourTemperature;
	float gain = static_cast<float>(context.activeState.agc.again);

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
	}

	params->lscEnabled = true;
	params->lscGridWidth = gridWidth_;
	params->lscGridHeight = gridHeight_;
	for (unsigned int c = 0; c < 4; c++)
		std::copy(current_[c].begin(), current_[c].end(),
			  params->lscGains[c].begin());
}

REGISTER_IPA_ALGORITHM(LscMesh, "LscMesh")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
