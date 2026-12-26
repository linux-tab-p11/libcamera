/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Image Processing Algorithm interface for camss
 *
 * This file is auto-generated. Do not edit.
 */

#pragma once


#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <libcamera/base/flags.h>
#include <libcamera/base/signal.h>

#include <libcamera/controls.h>
#include <libcamera/framebuffer.h>
#include <libcamera/geometry.h>

#include <libcamera/ipa/core_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>

namespace libcamera {

namespace ipa {

namespace camss {




enum class _CamssCmd {
	Exit = 0,
	Init = 1,
	Start = 2,
	Stop = 3,
	Configure = 4,
	MapBuffers = 5,
	UnmapBuffers = 6,
	QueueRequest = 7,
	ComputeParams = 8,
	ProcessStats = 9,
};

enum class _CamssEventCmd {
	MetadataReady = 1,
	ParamsComputed = 2,
	SetSensorControls = 3,
	SetLensControls = 4,
};


struct IPAConfigInfo
{
public:
#ifndef __DOXYGEN__
	IPAConfigInfo() = default;

	template<
		typename T1 = IPACameraSensorInfo,
		typename T2 = ControlInfoMap,
		typename T3 = ControlInfoMap,
		typename T4 = uint32_t,
		typename T5 = uint32_t,
		std::enable_if_t<std::is_convertible_v<T1&&, IPACameraSensorInfo>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T2&&, ControlInfoMap>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T3&&, ControlInfoMap>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T4&&, uint32_t>> * = nullptr,
		std::enable_if_t<std::is_convertible_v<T5&&, uint32_t>> * = nullptr
	>
	IPAConfigInfo(T1 &&_sensorInfo, T2 &&_sensorControls, T3 &&_lensControls, T4 &&_transform, T5 &&_bayerOrder)
		: sensorInfo(std::forward<T1>(_sensorInfo))
		, sensorControls(std::forward<T2>(_sensorControls))
		, lensControls(std::forward<T3>(_lensControls))
		, transform(std::forward<T4>(_transform))
		, bayerOrder(std::forward<T5>(_bayerOrder))
	{
	}
#endif


	IPACameraSensorInfo sensorInfo;
	ControlInfoMap sensorControls;
	ControlInfoMap lensControls;
	uint32_t transform{ 0 };
	uint32_t bayerOrder{ 0 };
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

class IPACamssInterface : public IPAInterface
{
public:

	virtual int32_t init(
		const IPASettings &settings,
		const SharedFD &fdStats,
		const IPACameraSensorInfo &sensorInfo,
		const ControlInfoMap &sensorControls,
		ControlInfoMap *ipaControls) = 0;

	virtual int32_t start() = 0;

	virtual void stop() = 0;

	virtual int32_t configure(
		const IPAConfigInfo &configInfo,
		ControlInfoMap *ipaControls) = 0;

	virtual void mapBuffers(
		const std::vector<libcamera::IPABuffer> &buffers) = 0;

	virtual void unmapBuffers(
		const std::vector<uint32_t> &ids) = 0;

	virtual void queueRequest(
		const uint32_t frame,
		const ControlList &sensorControls) = 0;

	virtual void computeParams(
		const uint32_t frame,
		const uint32_t bufferId,
		const uint32_t vfeBufferId) = 0;

	virtual void processStats(
		const uint32_t frame,
		const uint32_t bufferId,
		const ControlList &sensorControls) = 0;

	Signal<uint32_t, const ControlList &> metadataReady;

	Signal<uint32_t, uint32_t, uint32_t> paramsComputed;

	Signal<const ControlList &> setSensorControls;

	Signal<const ControlList &> setLensControls;
};

} /* namespace camss */

} /* namespace ipa */

} /* namespace libcamera */