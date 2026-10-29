/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS CSI phy/decoder and VFE handling
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Partially based on other pipeline-handlers which are:
 * Copyright (C) 2020, Laurent Pinchart
 * Copyright (C) 2019, Martijn Braam
 * Copyright (C) 2019, Google Inc.
 */

#pragma once

#include <linux/qcom/camss-config.h>

#include <map>
#include <memory>
#include <optional>
#include <queue>
#include <span>
#include <vector>

#include <libcamera/base/signal.h>

#include <libcamera/transform.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "camss_pdaf.h"

namespace libcamera {

class CameraSensor;
class CamssIsp;
class FrameBuffer;
class MediaDevice;
class PixelFormat;
class Request;
class Size;
class SizeRange;
struct StreamConfiguration;

class CamssCsiCamera
{
public:
	CamssCsiCamera();

	StreamConfiguration generateConfiguration(void) const;
	StreamConfiguration validate(const StreamConfiguration &req,
				     CamssIsp *isp) const;
	int configure(const StreamConfiguration &cfg, const Transform &transform);
	int exportBuffers(unsigned int count,
			  std::vector<std::unique_ptr<FrameBuffer>> *buffers);

	PixelFormat mbusCodeToPixelFormat(unsigned int code) const;
	unsigned int PixelFormatToMbusCode(const PixelFormat &format) const;

	bool acquireDevice();
	void releaseDevice();

	int start();
	void stop();

	CameraSensor *sensor() { return sensor_.get(); }
	const CameraSensor *sensor() const { return sensor_.get(); }

	/* ISP parameters node of the VFE, when the pixel path is in use */
	V4L2VideoDevice *params() { return params_.get(); }
	bool pixelPath() const { return pixelPath_; }
	const Transform &transform() const { return transform_; }

	/*
	 * Buffers of the parameters node of the VFE while streaming: a free
	 * one is taken for the IPA, then queued with the blocks it wrote or
	 * given back when it wrote none.
	 */
	const std::vector<std::unique_ptr<FrameBuffer>> &paramsBuffers() const
	{
		return paramsBuffers_;
	}
	FrameBuffer *takeParamsBuffer();
	void queueParamsBuffer(FrameBuffer *buffer, unsigned int bytesused);
	void releaseParamsBuffer(FrameBuffer *buffer);
	/* Statistics of each frame of the pixel path, computed by the VFE */
	Signal<const camss_stats_tfe &> statsReady;

	/*
	 * Phase detection (PD) pixels: the pixel path of the VFE picks them out
	 * of the full resolution frame and sends them to RDI2.
	 */
	struct PdafLayout {
		uint16_t linePattern;	/* lines kept in each period of 16 */
		uint16_t pixelPattern;	/* pixels kept in each period of 16 */
	};
	bool pdafSupported() const;
	/* A rectangle of the active area in the frame out of the sensor */
	Rectangle frameRect(const Rectangle &rect) const;
	bool pdafActive() const { return pdafActive_; }
	const Size &pdafSize() const { return pdafSize_; }
	/* PD samples of a frame */
	Signal<const CamssPdafFrame &> pdafReady;

	FrameBuffer *queueBuffer(Request *request, FrameBuffer *rawBuffer);
	void tryReturnBuffer(FrameBuffer *buffer);
	Signal<FrameBuffer *> &bufferReady() { return output_->bufferReady; }
	/*
	 * \todo camss kernel driver does not support this atm. Once supported
	 * this needs to take frameStart signal from the csi-decoder.
	 */
	Signal<uint32_t> &frameStart() { return links_[0].sinkSubdev->frameStart; }
	bool supportsFrameStart() { return false; }

	Signal<> bufferAvailable;
	Stream rawStream_;

private:
	friend class CamssCsi;

	static constexpr unsigned int kBufferCount = 4;
	static constexpr unsigned int kParamsBufferCount = 4;

	/* 3 links: sensor -> phy, phy -> csid, csid->vfe */
	enum LinkIndex {
		SensorPhyLink,
		PhyCsidLink,
		CsidVfeLink,
		LinkCount
	};

	struct linkInfo {
		MediaLink *link;
		std::unique_ptr<V4L2Subdevice> sinkSubdev;
	};

	V4L2PixelFormat mbusCodeToV4L2PixelFormat(unsigned int code) const;
	V4L2SubdeviceFormat getSensorFormat(Size size = {},
					    const PixelFormat &format = {},
					    CamssIsp *isp = nullptr) const;
	Size outputSize(const Size &sensorSize) const;
	int tryFormat(const V4L2SubdeviceFormat &sensorFormat, StreamConfiguration &cfg) const;
	void freeBuffers();
	int startParams();
	void stopParams();
	int startStats();
	void stopStats();
	void statsBufferReady(FrameBuffer *buffer);
	void orderBayerGrids(camss_stats_tfe &stats) const;
	std::optional<PdafLayout> pdafLayout(const Transform &transform) const;
	int configurePdaf(const V4L2SubdeviceFormat &sensorFormat,
			  const Transform &transform);
	int startPdaf();
	void stopPdaf();
	void pdafBufferReady(FrameBuffer *buffer);
	int queuePdafSelection();

	std::unique_ptr<CameraSensor> sensor_;
	std::unique_ptr<V4L2VideoDevice> output_;
	std::unique_ptr<V4L2VideoDevice> params_;
	std::unique_ptr<V4L2VideoDevice> stats_;
	bool pixelPath_ = false;

	/* PD pixels: CSID -> RDI2 link, RDI2 subdevice and video node */
	MediaLink *pdafLink_ = nullptr;
	std::unique_ptr<V4L2Subdevice> pdafCsid_;
	std::unique_ptr<V4L2Subdevice> pdafSubdev_;
	std::unique_ptr<V4L2VideoDevice> pdaf_;
	bool pdafActive_ = false;
	PdafLayout pdafLayout_ = {};
	Size pdafSize_;
	unsigned int pdafStride_ = 0;
	static constexpr unsigned int kPdafBufferCount = 4;
	std::vector<std::unique_ptr<FrameBuffer>> pdafBuffers_;
	std::map<FrameBuffer *, MappedFrameBuffer> pdafMaps_;
	unsigned int pdafDumpCount_ = 0;


	/* Statistics of the VFE */
	static constexpr unsigned int kStatsBufferCount = 4;
	std::vector<std::unique_ptr<FrameBuffer>> statsBuffers_;
	std::map<FrameBuffer *, MappedFrameBuffer> statsMaps_;
	std::array<linkInfo, LinkCount> links_;

	std::vector<std::unique_ptr<FrameBuffer>> buffers_;
	std::queue<FrameBuffer *> availableBuffers_;
	unsigned int bufferCount_;

	Transform transform_ = Transform::Identity;
	BayerFormat::Order bayerOrder_ = BayerFormat::RGGB;
	/* Size of the frames out of the sensor, and their area of the pixel array */
	Size sensorSize_;
	Rectangle analogCrop_;
	std::vector<std::unique_ptr<FrameBuffer>> paramsBuffers_;
	std::queue<FrameBuffer *> freeParamsBuffers_;
};

class CamssCsi
{
public:
	using Cameras = std::vector<std::unique_ptr<CamssCsiCamera>>;

	CamssCsi();
	Cameras match(PipelineHandler *pipe, DeviceEnumerator *enumerator);
private:
	void getEntities(std::vector<MediaEntity *> &ents, const char *fmt, unsigned int max);
	std::unique_ptr<CamssCsiCamera> enumCamera(MediaEntity *phy);

	static constexpr unsigned int kMaxCsiPhys = 5;
	static constexpr unsigned int kMinCsiDecoders = 2;
	static constexpr unsigned int kMaxCsiDecoders = 7;
	static constexpr unsigned int kMinVfes = 2;
	static constexpr unsigned int kMaxVfes = 7;
	std::shared_ptr<MediaDevice> camssMediaDev_;
	std::vector<MediaEntity *> phys_;
	std::vector<MediaEntity *> csids_;
	std::vector<MediaEntity *> vfes_;
};

} /* namespace libcamera */
