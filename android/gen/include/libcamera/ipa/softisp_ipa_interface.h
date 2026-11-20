/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Image Processing Algorithm interface for softisp
 *
 * This file is auto-generated. Do not edit.
 */

#pragma once


#include <string>
#include <type_traits>
#include <utility>


#include <libcamera/base/flags.h>
#include <libcamera/base/signal.h>

#include <libcamera/controls.h>
#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>

#include <libcamera/ipa/core_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>

namespace libcamera {

namespace ipa {

namespace softisp {




enum class _SoftIspCmd {
	Exit = 0,
	Init = 1,
	Start = 2,
	Stop = 3,
	Configure = 4,
	QueueRequest = 5,
	ComputeParams = 6,
	ProcessStats = 7,
};

enum class _SoftIspEventCmd {
	SetSensorControls = 1,
	ParamsComputed = 2,
	SetLensControls = 3,
	MetadataReady = 4,
};


struct IPAConfigInfo
{
public:
#ifndef __DOXYGEN__
	IPAConfigInfo() = default;

	template<
		typename T1 = ControlInfoMap,
		typename T2 = IPACameraSensorInfo,
		typename T3 = uint32_t,
		typename T4 = ControlInfoMap,
		std::enable_if_t<std::is_convertible_v<T1&&, ControlInfoMap>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T2&&, IPACameraSensorInfo>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T3&&, uint32_t>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T4&&, ControlInfoMap>> * = nullptr
	>
	IPAConfigInfo(T1 &&_sensorControls, T2 &&_sensorInfo, T3 &&_transform, T4 &&_lensControls)
		: sensorControls(std::forward<T1>(_sensorControls))
		, sensorInfo(std::forward<T2>(_sensorInfo))
		, transform(std::forward<T3>(_transform))
		, lensControls(std::forward<T4>(_lensControls))
	{
	}
#endif


	ControlInfoMap sensorControls;
	IPACameraSensorInfo sensorInfo;
	uint32_t transform{ 0 };
	ControlInfoMap lensControls;
};

class IPASoftIspInterface : public IPAInterface
{
public:

	virtual int32_t init(
		const IPASettings &settings,
		const SharedFD &fdStats,
		const SharedFD &fdParams,
		const IPACameraSensorInfo &sensorInfo,
		const ControlInfoMap &sensorControls,
		ControlInfoMap *ipaControls,
		bool *ccmEnabled,
		bool *lscEnabled) = 0;

	virtual int32_t start() = 0;

	virtual void stop() = 0;

	virtual int32_t configure(
		const IPAConfigInfo &configInfo,
		ControlInfoMap *ipaControls) = 0;

	virtual void queueRequest(
		const uint32_t frame,
		const ControlList &sensorControls) = 0;

	virtual void computeParams(
		const uint32_t frame) = 0;

	virtual void processStats(
		const uint32_t frame,
		const uint32_t bufferId,
		const ControlList &sensorControls) = 0;

	Signal<const ControlList &> setSensorControls;

	Signal<uint32_t> paramsComputed;

	Signal<const ControlList &> setLensControls;

	Signal<uint32_t, const ControlList &> metadataReady;
};

} /* namespace softisp */

} /* namespace ipa */

} /* namespace libcamera */