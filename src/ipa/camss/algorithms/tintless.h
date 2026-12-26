/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Correction of the residual colour shading (tintless)
 */

#pragma once

#include <array>
#include <chrono>
#include <string>

#include "libcamera/internal/software_isp/debayer_params.h"

#include <linux/qcom/camss-config.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Tintless : public Algorithm
{
public:
	Tintless() = default;
	~Tintless() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Params *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

	/* Terms of the model of the residual shading, all zero at the centre */
	static constexpr unsigned int kTerms = 6;

private:
	using Vector = std::array<double, kTerms>;
	using Matrix = std::array<Vector, kTerms>;

	struct Channel {
		Matrix sa;		/* normal equations, average of the scenes */
		Vector sb;
		Matrix a;		/* normal equations of the current scene */
		Vector b;
		Vector coeffs;		/* model of the log ratio to green */
	};

	/* Pairs of a scene in the posterior, about the pairs of a frame */
	static constexpr double kPairs = 1000.0;

	Vector basis(float fx, float fy) const;
	static bool solve(Matrix m, Vector v, Vector &x);
	void solveModel(bool current);
	void updateGains();
	void loadState();
	void saveState();

	/* Tuning */
	std::array<float, 2> strength_ = { 1.0f, 1.0f };	/* R, B */
	float maxCorrection_ = 0.15f;
	float maxStep_ = 0.03f;
	float maxLumaStep_ = 0.1f;
	float minLevel_ = 8.0f;
	float maxGain_ = 8.0f;
	unsigned int minPairs_ = 200;
	float sceneNoise_ = 0.15f;
	float sceneChange_ = 0.1f;
	unsigned int maxScenes_ = 200;
	unsigned int minSceneFrames_ = 10;
	float radialPrior_ = 0.05f;
	float linearPrior_ = 0.02f;

	/* Frame geometry: half axes relative to the half diagonal */
	float sx_ = 0.8f, sy_ = 0.6f;

	std::array<Channel, 2> channels_;	/* R, B */
	bool learnt_ = false;
	bool restored_ = false;		/* average of the scenes read from the file */
	std::string stateFile_;
	std::chrono::steady_clock::time_point lastSave_;
	double scenes_ = 0.0;		/* scenes in the average */
	unsigned int sinceScene_ = 0;	/* statistics since the last new scene */
	std::array<float, SwIspStats::kTintlessRegions> refLg_;
	std::array<bool, SwIspStats::kTintlessRegions> refOk_;
	unsigned int frames_ = 0;
	/* Gains of the R and B channels at the nodes of the VFE mesh */
	std::array<std::array<float, CAMSS_LSC_MESH_SIZE_V3_5>, 2> gains_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
