/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Flicker detection from the row sums of hardware ISPs
 */

#include "flicker.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspFlicker)

/**
 * \class Flicker
 * \brief Detect the flicker of the lights from the row sums of the frames
 *
 * Lights on the mains flicker at twice its frequency. With a rolling shutter
 * the flicker shows as bands along the rows, which move from a frame to the
 * next when the frame rate is not a submultiple of the flicker frequency.
 * The ratio of the row sums of two consecutive frames cancels the scene and
 * keeps the moving bands: a sine of the rows, at the flicker frequency in
 * the time of the rows. Fit both candidate frequencies to the ratio, a
 * frequency whose amplitude stands above the residual noise for a few frames
 * is detected, and stays: the exposure in multiples of its period then hides
 * the bands.
 *
 * Bands that do not move between frames (120 Hz at 30 or 60 fps) cancel in
 * the ratio and go undetected; the default period from the tuning covers
 * them. As the rows of a frame span less than two periods, the fits of the
 * two frequencies do not tell them apart well: when the bands of only one
 * of them can move at the frame rate, the bands are its; when both can, the
 * amplitude of one must stand above the other.
 *
 * The algorithm sets the flicker period in the active state, which the Agc
 * algorithm uses to quantise the exposure time.
 *
 * Tuning:
 *
 *   - Flicker:
 *       period: 10000		# default flicker period in microseconds, 0 for none
 *       threshold: 4.0		# amplitude of the bands over its standard error
 *       frames: 6		# detections needed, less the misses
 */

int Flicker::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	defaultPeriod_ = std::chrono::microseconds(tuningData["period"].get<uint32_t>(0));
	threshold_ = tuningData["threshold"].get<double>(4.0);
	confirmFrames_ = tuningData["frames"].get<uint32_t>(6);

	return 0;
}

int Flicker::configure(IPAContext &context,
		       [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	previousCount_ = 0;
	hits_ = {};
	period_ = defaultPeriod_;
	context.activeState.flicker.period = period_;

	return 0;
}

/*
 * Least squares fit of a sine at the frequency, with an offset and a slope,
 * to the ratio of the rows of the frame to the previous one. Return the
 * amplitude of the sine and its standard error, from the residual.
 */
double Flicker::fit(const SwIspStats *stats, double lineDuration, double frequency,
		    double *noise) const
{
	const unsigned int count = stats->rowSumsCount;
	const double rowTime = lineDuration * stats->rowSumsLines;
	std::array<std::array<double, 5>, 4> m = {};
	std::array<double, 4> c;
	unsigned int n = 0;

	for (unsigned int r = 0; r < count; r++) {
		if (previous_[r] < 64 || stats->rowSums[r] < 64)
			continue;

		const double t = r * rowTime;
		const double v = static_cast<double>(stats->rowSums[r]) / previous_[r] - 1.0;
		const double x[4] = { std::sin(2 * M_PI * frequency * t),
				      std::cos(2 * M_PI * frequency * t), 1.0, t * 100.0 };

		for (unsigned int i = 0; i < 4; i++) {
			for (unsigned int j = 0; j < 4; j++)
				m[i][j] += x[i] * x[j];
			m[i][4] += x[i] * v;
		}
		n++;
	}

	if (n < count / 2 || n < 16)
		return 0.0;

	/* Gaussian elimination with partial pivoting */
	for (unsigned int i = 0; i < 4; i++) {
		unsigned int p = i;
		for (unsigned int k = i + 1; k < 4; k++)
			if (std::abs(m[k][i]) > std::abs(m[p][i]))
				p = k;
		std::swap(m[i], m[p]);
		if (std::abs(m[i][i]) < 1e-12)
			return 0.0;
		for (unsigned int k = i + 1; k < 4; k++) {
			const double f = m[k][i] / m[i][i];
			for (unsigned int j = i; j < 5; j++)
				m[k][j] -= f * m[i][j];
		}
	}
	for (int i = 3; i >= 0; i--) {
		double v = m[i][4];
		for (unsigned int j = i + 1; j < 4; j++)
			v -= m[i][j] * c[j];
		c[i] = v / m[i][i];
	}

	double residual = 0.0;
	for (unsigned int r = 0; r < count; r++) {
		if (previous_[r] < 64 || stats->rowSums[r] < 64)
			continue;

		const double t = r * rowTime;
		const double v = static_cast<double>(stats->rowSums[r]) / previous_[r] - 1.0;
		const double e = v - c[0] * std::sin(2 * M_PI * frequency * t) -
				 c[1] * std::cos(2 * M_PI * frequency * t) - c[2] - c[3] * t * 100.0;
		residual += e * e;
	}
	*noise = std::sqrt(residual / n) * std::sqrt(2.0 / n);

	return std::hypot(c[0], c[1]);
}

void Flicker::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      const SwIspStats *stats, ControlList &metadata)
{
	if (period_ > utils::Duration(0))
		metadata.set(controls::AeFlickerDetected,
			     static_cast<int32_t>(period_.get<std::micro>()));

	if (!stats->rowSumsCount || stats->rowSumsSequence == previousSequence_)
		return;

	const bool consecutive = previousCount_ == stats->rowSumsCount &&
				 stats->rowSumsSequence == previousSequence_ + 1;

	if (consecutive) {
		const double lineDuration =
			context.configuration.agc.lineDuration.get<std::ratio<1>>();
		const double frameTime =
			(stats->rowSumsTimestamp - previousTimestamp_) / 1e9;
		std::array<double, 2> amplitude = {}, noise = {};
		std::array<bool, 2> moving;

		for (unsigned int i = 0; i < kFrequencies.size(); i++) {
			/* Cycles of the flicker per frame, away from an integer */
			const double cycles = kFrequencies[i] * frameTime;
			moving[i] = std::abs(cycles - std::round(cycles)) > kMinDrift;
			if (moving[i])
				amplitude[i] = fit(stats, lineDuration, kFrequencies[i], &noise[i]);
		}

		for (unsigned int i = 0; i < kFrequencies.size(); i++) {
			const unsigned int other = 1 - i;
			const bool hit = moving[i] && noise[i] > 0.0 &&
					 amplitude[i] > threshold_ * noise[i] &&
					 amplitude[i] > kMinAmplitude &&
					 (!moving[other] || amplitude[i] > kMinRatio * amplitude[other]);

			/* A miss takes back one hit: noise and motion spoil some frames */
			hits_[i] = hit ? hits_[i] + 1 : (hits_[i] ? hits_[i] - 1 : 0);

			LOG(IPASoftIspFlicker, Debug)
				<< kFrequencies[i] << " Hz amplitude " << amplitude[i]
				<< " noise " << noise[i] << " moving " << moving[i]
				<< " frame " << frameTime * 1e3 << " ms hits " << hits_[i];

			if (hits_[i] < confirmFrames_)
				continue;

			const utils::Duration period =
				std::chrono::duration<double>(1.0 / kFrequencies[i]);
			if (period != period_) {
				LOG(IPASoftIspFlicker, Info)
					<< "Flicker at " << kFrequencies[i] << " Hz";
				period_ = period;
				context.activeState.flicker.period = period_;
			}
		}
	}

	std::copy(stats->rowSums.begin(), stats->rowSums.end(), previous_.begin());
	previousCount_ = stats->rowSumsCount;
	previousSequence_ = stats->rowSumsSequence;
	previousTimestamp_ = stats->rowSumsTimestamp;
}

REGISTER_IPA_ALGORITHM(Flicker, "Flicker")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
