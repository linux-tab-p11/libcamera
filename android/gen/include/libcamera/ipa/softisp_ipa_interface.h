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
	MetadataReady = 3,
};


struct IPAConfigInfo
{
public:
#ifndef __DOXYGEN__
	IPAConfigInfo() = default;

	template<
		typename T1 = IPACameraSensorInfo,
		typename T2 = ControlInfoMap,
		std::enable_if_t<std::is_convertible_v<T1&&, IPACameraSensorInfo>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T2&&, ControlInfoMap>> * = nullptr
	>
	IPAConfigInfo(T1 &&_sensorInfo, T2 &&_sensorControls)
		: sensorInfo(std::forward<T1>(_sensorInfo))
		, sensorControls(std::forward<T2>(_sensorControls))
	{
	}
#endif


	IPACameraSensorInfo sensorInfo;
	ControlInfoMap sensorControls;
};

struct InitResult
{
public:
#ifndef __DOXYGEN__
	InitResult() = default;

	template<
		typename T1 = ControlInfoMap,
		typename T2 = bool,
		typename T3 = Size,
		std::enable_if_t<std::is_convertible_v<T1&&, ControlInfoMap>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T2&&, bool>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T3&&, Size>> * = nullptr
	>
	InitResult(T1 &&_ipaControls, T2 &&_ccmEnabled, T3 &&_lscGridSize)
		: ipaControls(std::forward<T1>(_ipaControls))
		, ccmEnabled(std::forward<T2>(_ccmEnabled))
		, lscGridSize(std::forward<T3>(_lscGridSize))
	{
	}
#endif


	ControlInfoMap ipaControls;
	bool ccmEnabled{ 0 };
	Size lscGridSize;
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
		InitResult *result) = 0;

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

	Signal<uint32_t, const ControlList &> metadataReady;
};

} /* namespace softisp */

} /* namespace ipa */

} /* namespace libcamera */