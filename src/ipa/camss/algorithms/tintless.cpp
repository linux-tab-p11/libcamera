/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Correction of the residual colour shading (tintless)
 */

#include "tintless.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdio.h>

#include <libcamera/base/utils.h>

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssTintless)

/**
 * \class Tintless
 * \brief Correction of the colour shading left by the lens shading tables
 *
 * The lens shading tables of a camera module are calibrated on a few units
 * under a few lights. The colour shading of a given unit, under a given light,
 * departs from them a little: a faint tint towards the corners, which shows
 * on plain surfaces (a wall, the sky). The algorithm estimates that residual
 * shading from a grid of statistics of the frame after the lens shading
 * correction, and corrects it with gains on the red and blue channels that
 * multiply the lens shading gains.
 *
 * The residual shading is smooth and small, the colours of the scene are
 * not. Inside a plain surface the ratios of red and blue to green of two
 * neighbouring regions differ by the shading only: the algorithm compares
 * the log ratios of each pair of neighbouring regions, leaves out the pairs
 * that differ more than a little (edges of objects, colour changes) or in
 * brightness, and fits the differences of the remaining pairs with a smooth
 * model, zero at the centre of the frame:
 *
 *   t(u, v) = a0 u + a1 v + a2 r^2 + a3 u r^2 + a4 v r^2 + a5 r^4
 *
 * with u, v the coordinates from the centre and r = 1 at the corners. The
 * fit is a weighted least squares with a prior on the size of the terms, the
 * linear ones smaller (a gradient across the frame is more often the light
 * than the lens), over normal equations averaged over the scenes: a still
 * camera adds a single scene, the scene colours average out as the camera
 * moves, the shading stays. The correction of each channel is
 * exp(-strength * t), limited.
 *
 * \code{.yaml}
 * - Tintless:
 *     strength: 1.0		# scale of the correction
 *     strength-r: 1.0		# of the red channel only, default strength
 *     strength-b: 1.0		# of the blue channel only, default strength
 *     max-correction: 0.15	# largest log gain
 *     max-step: 0.03		# largest log ratio change between neighbours
 *     max-luma-step: 0.1	# largest log green change between neighbours
 *     min-level: 8		# smallest green mean (8 bits, without black)
 *     max-gain: 8.0		# no learning above this analogue gain
 *     min-pairs: 200		# pairs needed to learn from a frame
 *     scene-noise: 0.15	# noise of the log ratio of a pair, from the scene
 *     scene-change: 0.1	# mean log green change of a new scene
 *     max-scenes: 200		# scenes in the average
 *     min-scene-frames: 10	# statistics between two new scenes
 *     radial-prior: 0.05	# size of the radial terms
 *     linear-prior: 0.02	# size of the linear terms
 * \endcode
 *
 * The centre of the frame keeps its colour: the white balance does not move.
 *
 * The defaults come from a recording of the rear camera of the Lenovo Tab
 * P11 (OV13B10) replayed offline against a flat field: the red channel
 * falls 7 to 13% short at the corners with the tuning tables, the blue one
 * is right within 2%, and the scenes bias its estimate more than that.
 * Where the tables already get a channel right, set its strength to 0.
 */

int Tintless::init(IPAContext &context, const ValueNode &tuningData)
{
	const float strength = tuningData["strength"].get<float>(1.0f);
	strength_[0] = tuningData["strength-r"].get<float>(strength);
	strength_[1] = tuningData["strength-b"].get<float>(strength);
	maxCorrection_ = tuningData["max-correction"].get<float>(maxCorrection_);
	maxStep_ = tuningData["max-step"].get<float>(maxStep_);
	maxLumaStep_ = tuningData["max-luma-step"].get<float>(maxLumaStep_);
	minLevel_ = tuningData["min-level"].get<float>(minLevel_);
	maxGain_ = tuningData["max-gain"].get<float>(maxGain_);
	minPairs_ = tuningData["min-pairs"].get<unsigned int>(minPairs_);
	sceneNoise_ = tuningData["scene-noise"].get<float>(sceneNoise_);
	sceneChange_ = tuningData["scene-change"].get<float>(sceneChange_);
	maxScenes_ = std::max(tuningData["max-scenes"].get<unsigned int>(maxScenes_), 1U);
	minSceneFrames_ = tuningData["min-scene-frames"].get<unsigned int>(minSceneFrames_);
	radialPrior_ = tuningData["radial-prior"].get<float>(radialPrior_);
	linearPrior_ = tuningData["linear-prior"].get<float>(linearPrior_);

	/*
	 * The average of the scenes takes minutes of use to build: keep it in
	 * a file per sensor, when a directory is given for it.
	 */
	const char *dir = utils::secure_getenv("LIBCAMERA_IPA_STATE_DIR");
	if (dir && *dir && !context.sensorInfo.model.empty()) {
		stateFile_ = std::string(dir) + "/tintless-" +
			     context.sensorInfo.model + ".state";
		loadState();
	}

	return 0;
}

int Tintless::configure(IPAContext &context,
			[[maybe_unused]] const IPAConfigInfo &configInfo)
{
	const Size &size = context.sensorInfo.outputSize;
	if (!size.isNull()) {
		const float d = std::hypot(static_cast<float>(size.width),
					   static_cast<float>(size.height));
		sx_ = size.width / d;
		sy_ = size.height / d;
	}

	/* The residual shading depends on the unit and the light: keep it */
	if (!learnt_ && !restored_) {
		for (Channel &ch : channels_)
			ch = {};
		scenes_ = 0.0;
		for (auto &g : gains_)
			g.fill(1.0f);
	}

	/* The gains follow the geometry of the frame */
	if (!learnt_ && restored_) {
		solveModel(false);
		updateGains();
	}

	frames_ = 0;
	return 0;
}

Tintless::Vector Tintless::basis(float fx, float fy) const
{
	/* r = 1 at the corners */
	const double u = (2.0 * fx - 1.0) * sx_;
	const double v = (2.0 * fy - 1.0) * sy_;
	const double r2 = u * u + v * v;

	return { u, v, r2, u * r2, v * r2, r2 * r2 };
}

/* Gaussian elimination with partial pivoting, false if singular */
bool Tintless::solve(Matrix m, Vector v, Vector &x)
{
	for (unsigned int c = 0; c < kTerms; c++) {
		unsigned int p = c;
		for (unsigned int r = c + 1; r < kTerms; r++)
			if (std::abs(m[r][c]) > std::abs(m[p][c]))
				p = r;
		if (std::abs(m[p][c]) < 1e-12)
			return false;
		std::swap(m[c], m[p]);
		std::swap(v[c], v[p]);

		for (unsigned int r = c + 1; r < kTerms; r++) {
			const double f = m[r][c] / m[c][c];
			for (unsigned int k = c; k < kTerms; k++)
				m[r][k] -= f * m[c][k];
			v[r] -= f * v[c];
		}
	}

	for (int r = kTerms - 1; r >= 0; r--) {
		double s = v[r];
		for (unsigned int k = r + 1; k < kTerms; k++)
			s -= m[r][k] * x[k];
		x[r] = s / m[r][r];
	}

	return true;
}

void Tintless::updateGains()
{
	constexpr unsigned int W = CAMSS_LSC_MESH_WIDTH_V3_5;
	constexpr unsigned int H = CAMSS_LSC_MESH_HEIGHT_V3_5;

	for (unsigned int c = 0; c < 2; c++) {
		const Vector &a = channels_[c].coeffs;

		for (unsigned int y = 0; y < H; y++) {
			for (unsigned int x = 0; x < W; x++) {
				Vector phi = basis(static_cast<float>(x) / (W - 1),
						   static_cast<float>(y) / (H - 1));
				double t = 0.0;
				for (unsigned int k = 0; k < kTerms; k++)
					t += a[k] * phi[k];

				t = std::clamp(-strength_[c] * t,
					       static_cast<double>(-maxCorrection_),
					       static_cast<double>(maxCorrection_));
				gains_[c][y * W + x] = std::exp(t);
			}
		}
	}
}

/*
 * Solve the model from the average of the scenes, with or without the
 * current one
 */
void Tintless::solveModel(bool current)
{
	const double count = scenes_ + (current ? 1.0 : 0.0);
	if (count <= 0.0)
		return;

	const double n = count * kPairs / (sceneNoise_ * sceneNoise_);
	for (Channel &ch : channels_) {
		Matrix m;
		Vector v;
		for (unsigned int k = 0; k < kTerms; k++) {
			for (unsigned int l = 0; l < kTerms; l++)
				m[k][l] = (ch.sa[k][l] * scenes_ +
					   (current ? ch.a[k][l] : 0.0)) / count * n;
			v[k] = (ch.sb[k] * scenes_ +
				(current ? ch.b[k] : 0.0)) / count * n;
			const double prior = k < 2 ? linearPrior_ : radialPrior_;
			m[k][k] += 1.0 / (prior * prior);
		}

		Vector x;
		if (solve(m, v, x))
			ch.coeffs = x;
	}
}

void Tintless::loadState()
{
	std::ifstream in(stateFile_);
	if (!in)
		return;

	std::string magic;
	unsigned int version = 0, terms = 0;
	double scenes = 0.0;
	in >> magic >> version >> terms >> scenes;
	if (!in || magic != "tintless" || version != 1 || terms != kTerms ||
	    !(scenes >= 1.0) || scenes > maxScenes_) {
		LOG(IPACamssTintless, Warning)
			<< "Ignoring the state in " << stateFile_;
		return;
	}

	std::array<Channel, 2> channels{};
	for (Channel &ch : channels) {
		for (Vector &row : ch.sa)
			for (double &value : row)
				in >> value;
		for (double &value : ch.sb)
			in >> value;
	}

	bool finite = !in.fail();
	for (const Channel &ch : channels) {
		for (const Vector &row : ch.sa)
			for (double value : row)
				finite = finite && std::isfinite(value);
		for (double value : ch.sb)
			finite = finite && std::isfinite(value);
	}
	if (!finite) {
		LOG(IPACamssTintless, Warning)
			<< "Ignoring the state in " << stateFile_;
		return;
	}

	channels_ = channels;
	scenes_ = scenes;
	restored_ = true;

	LOG(IPACamssTintless, Info)
		<< "Average of " << scenes_ << " scenes from " << stateFile_;
}

void Tintless::saveState()
{
	if (stateFile_.empty())
		return;

	const std::string tmp = stateFile_ + ".tmp";
	{
		std::ofstream out(tmp, std::ios::trunc);
		out.precision(17);
		out << "tintless 1 " << kTerms << " " << scenes_ << "\n";
		for (const Channel &ch : channels_) {
			for (const Vector &row : ch.sa) {
				for (double value : row)
					out << value << " ";
				out << "\n";
			}
			for (double value : ch.sb)
				out << value << " ";
			out << "\n";
		}
		out.flush();
		if (!out) {
			LOG(IPACamssTintless, Warning)
				<< "Failed to write " << tmp;
			stateFile_.clear();
			return;
		}
	}

	if (rename(tmp.c_str(), stateFile_.c_str())) {
		LOG(IPACamssTintless, Warning)
			<< "Failed to rename " << tmp;
		stateFile_.clear();
	}
}

void Tintless::process(IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const SwIspStats *stats,
		       [[maybe_unused]] ControlList &metadata)
{
	constexpr unsigned int GW = SwIspStats::kTintlessGridWidth;
	constexpr unsigned int GH = SwIspStats::kTintlessGridHeight;

	if (!stats || !stats->valid || !stats->tintlessValid ||
	    !context.activeState.lsc.valid)
		return;

	/* The first frames run with the exposure still settling */
	if (++frames_ < 8)
		return;

	if (frameContext.sensor.gain > maxGain_) {
		LOG(IPACamssTintless, Debug)
			<< "Gain " << frameContext.sensor.gain << " too high";
		return;
	}

	/*
	 * Log ratios to green and log green of the usable regions, through the
	 * lens shading gains of the tables, without the black level
	 */
	constexpr unsigned int meshW = CAMSS_LSC_MESH_WIDTH_V3_5;
	constexpr unsigned int meshH = CAMSS_LSC_MESH_HEIGHT_V3_5;
	const auto &lscGains = context.activeState.lsc.gains;
	const float black = context.configuration.blc.level / 256.0f;
	std::array<float, SwIspStats::kTintlessRegions> lr, lb, lg;
	std::array<float, SwIspStats::kTintlessRegions> var;
	std::array<bool, SwIspStats::kTintlessRegions> ok;
	for (unsigned int i = 0; i < SwIspStats::kTintlessRegions; i++) {
		const RGB<float> &raw = stats->tintless[i];
		/* Saturated regions have no mean (zero) */
		if (raw.g() == 0.0f) {
			ok[i] = false;
			continue;
		}

		const float fx = stats->tintlessX0 + (i % GW) * stats->tintlessStepX;
		const float fy = stats->tintlessY0 + (i / GW) * stats->tintlessStepY;
		const float gx = std::clamp(fx, 0.0f, 1.0f) * (meshW - 1);
		const float gy = std::clamp(fy, 0.0f, 1.0f) * (meshH - 1);
		const unsigned int x0 = std::min(static_cast<unsigned int>(gx), meshW - 2);
		const unsigned int y0 = std::min(static_cast<unsigned int>(gy), meshH - 2);
		const float wx = gx - x0, wy = gy - y0;
		const unsigned int n0 = y0 * meshW + x0, n1 = n0 + meshW;
		RGB<float> m;
		for (unsigned int c = 0; c < 3; c++) {
			const auto &g = lscGains[c];
			const float gain = (g[n0] * (1 - wx) + g[n0 + 1] * wx) * (1 - wy) +
					   (g[n1] * (1 - wx) + g[n1 + 1] * wx) * wy;
			m[c] = (raw[c] - black) * gain;
		}

		ok[i] = m.g() >= minLevel_ && m.r() >= 1.0f && m.b() >= 1.0f;
		if (!ok[i])
			continue;

		lr[i] = std::log(m.r() / m.g());
		lb[i] = std::log(m.b() / m.g());
		lg[i] = std::log(m.g());
		/* Shot noise of the log ratios, relative */
		var[i] = 1.0f / m.r() + 1.0f / m.g() + 1.0f / m.b();
	}

	std::array<Matrix, 2> fa{};
	std::array<Vector, 2> fb{};
	double weights = 0.0;
	unsigned int pairs = 0;

	auto addPair = [&](unsigned int i, unsigned int j) {
		if (!ok[i] || !ok[j])
			return;
		if (std::abs(lg[j] - lg[i]) > maxLumaStep_)
			return;

		const float dr = lr[j] - lr[i];
		const float db = lb[j] - lb[i];
		if (std::abs(dr) > maxStep_ || std::abs(db) > maxStep_)
			return;

		const float fxi = stats->tintlessX0 + (i % GW) * stats->tintlessStepX;
		const float fyi = stats->tintlessY0 + (i / GW) * stats->tintlessStepY;
		const float fxj = stats->tintlessX0 + (j % GW) * stats->tintlessStepX;
		const float fyj = stats->tintlessY0 + (j / GW) * stats->tintlessStepY;
		Vector pi = basis(fxi, fyi), pj = basis(fxj, fyj);
		Vector d;
		for (unsigned int k = 0; k < kTerms; k++)
			d[k] = pj[k] - pi[k];

		const double w = 1.0 / (var[i] + var[j] + 1e-3);
		for (unsigned int c = 0; c < 2; c++) {
			const double y = c ? db : dr;
			for (unsigned int k = 0; k < kTerms; k++) {
				for (unsigned int l = 0; l < kTerms; l++)
					fa[c][k][l] += w * d[k] * d[l];
				fb[c][k] += w * d[k] * y;
			}
		}
		weights += w;
		pairs++;
	};

	for (unsigned int y = 0; y < GH; y++) {
		for (unsigned int x = 0; x < GW; x++) {
			const unsigned int i = y * GW + x;
			if (x + 1 < GW)
				addPair(i, i + 1);
			if (y + 1 < GH)
				addPair(i, i + GW);
		}
	}

	if (pairs < minPairs_ || weights <= 0.0) {
		LOG(IPACamssTintless, Debug) << "Only " << pairs << " pairs";
		return;
	}

	/*
	 * A frame of the same scene as the one before refines it, a new scene
	 * adds to the average: the frames of a still camera count once. The
	 * scene changed when the log green of the regions moved, apart from a
	 * common offset (the exposure).
	 */
	bool newScene = !learnt_;
	if (learnt_) {
		std::array<float, SwIspStats::kTintlessRegions> diff;
		unsigned int n = 0;
		for (unsigned int i = 0; i < SwIspStats::kTintlessRegions; i++)
			if (ok[i] && refOk_[i])
				diff[n++] = lg[i] - refLg_[i];

		if (n < SwIspStats::kTintlessRegions / 2) {
			newScene = true;
		} else {
			std::nth_element(diff.begin(), diff.begin() + n / 2, diff.begin() + n);
			const float offset = diff[n / 2];
			float change = 0.0f;
			for (unsigned int i = 0; i < n; i++)
				change += std::abs(diff[i] - offset);
			newScene = change / n > sceneChange_;
		}

		/* A moving camera sees a new scene at most every so often */
		if (sinceScene_ < minSceneFrames_)
			newScene = false;
	}
	sinceScene_ = newScene ? 0 : sinceScene_ + 1;

	if (newScene) {
		if (learnt_) {
			/* The current scene joins the average of the scenes */
			const double w = 1.0 / (scenes_ + 1.0);
			for (Channel &ch : channels_) {
				for (unsigned int k = 0; k < kTerms; k++) {
					for (unsigned int l = 0; l < kTerms; l++)
						ch.sa[k][l] += w * (ch.a[k][l] - ch.sa[k][l]);
					ch.sb[k] += w * (ch.b[k] - ch.sb[k]);
				}
			}
			scenes_ = std::min(scenes_ + 1.0, static_cast<double>(maxScenes_));

			/* Scenes change fast while the camera moves */
			const auto now = std::chrono::steady_clock::now();
			if (now - lastSave_ >= std::chrono::seconds(10)) {
				lastSave_ = now;
				saveState();
			}
		}
		refLg_ = lg;
		refOk_ = ok;
	}

	/* The current scene: its last frame, per pair */
	for (unsigned int c = 0; c < 2; c++) {
		Channel &ch = channels_[c];
		for (unsigned int k = 0; k < kTerms; k++) {
			for (unsigned int l = 0; l < kTerms; l++)
				ch.a[k][l] = fa[c][k][l] / weights;
			ch.b[k] = fb[c][k] / weights;
		}
	}
	learnt_ = true;

	/*
	 * Posterior of the terms: the pairs of each scene, against the prior
	 * on the size of the terms. The colours of a scene vary over the frame
	 * much more than the residual shading, and their gradients are
	 * correlated over the pairs: each pair gets the noise of the scene, one
	 * scene alone moves the terms little, what the scenes have in common
	 * stays.
	 */
	solveModel(true);
	updateGains();

	constexpr unsigned int W = CAMSS_LSC_MESH_WIDTH_V3_5;
	constexpr unsigned int H = CAMSS_LSC_MESH_HEIGHT_V3_5;
	LOG(IPACamssTintless, Debug)
		<< "Pairs " << pairs << ", scenes " << scenes_ + 1
		<< (newScene ? " (new)" : "")
		<< ", R corners " << gains_[0][0] << " " << gains_[0][W - 1]
		<< " " << gains_[0][(H - 1) * W] << " " << gains_[0][H * W - 1]
		<< ", B corners " << gains_[1][0] << " " << gains_[1][W - 1]
		<< " " << gains_[1][(H - 1) * W] << " " << gains_[1][H * W - 1]
		<< ", r2 terms R " << channels_[0].coeffs[2]
		<< " B " << channels_[1].coeffs[2];
}

void Tintless::prepare(IPAContext &context,
		       [[maybe_unused]] const uint32_t frame,
		       [[maybe_unused]] IPAFrameContext &frameContext,
		       [[maybe_unused]] Params *params)
{
	auto &tintless = context.activeState.tintless;
	tintless.enabled = learnt_ || restored_;
	if (tintless.enabled)
		tintless.gains = gains_;
}

REGISTER_IPA_ALGORITHM(Tintless, "Tintless")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
