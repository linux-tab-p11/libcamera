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

#include "camss_csi.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <limits>
#include <span>
#include <stdlib.h>
#include <string.h>

#include <linux/media-bus-format.h>

#include <libcamera/base/utils.h>

#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/stream.h>
#include <libcamera/transform.h>

#include <libcamera/ipa/core_ipa_interface.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/v4l2_subdevice.h"

#include "camss_isp.h"
#include "camss_util.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Camss)

CamssCsiCamera::CamssCsiCamera()
{
}

/**
 * \brief Get output V4L2PixelFormat for media bus code
 *
 * Get output video node V4L2PixelFormat for the given media bus code.
 * \param[in] code The media bus code
 *
 * \return V4L2PixelFormat
 */
V4L2PixelFormat CamssCsiCamera::mbusCodeToV4L2PixelFormat(unsigned int code) const
{
	V4L2VideoDevice::Formats formats = output_->formats(code);

	if (formats.empty()) {
		LOG(Camss, Error)
			<< "No formats for media bus code " << code;
		return V4L2PixelFormat();
	}

	/*
	 * camss supports only 1 V4L2 output format per media bus code and not
	 * multiple (e.g. not mipi-packed + sparse for raw-bayer).
	 */
	return formats.begin()->first;
}

/**
 * \brief Get output PixelFormat for media bus code
 *
 * Get output video node PixelFormat for the given media bus code.
 * \param[in] code The media bus code
 *
 * \return PixelFormat
 */
PixelFormat CamssCsiCamera::mbusCodeToPixelFormat(unsigned int code) const
{
	V4L2PixelFormat v4l2Format = mbusCodeToV4L2PixelFormat(code);
	if (!v4l2Format.isValid())
		return PixelFormat();

	return v4l2Format.toPixelFormat();
}

/**
 * \brief Get media bus code for desired output PixelFormat
 *
 * Get the media bus code for a desired output video node PixelFormat.
 * \param[in] format The PixelFormat
 *
 * \return Media bus code or 0 if no matching code is found
 */
unsigned int CamssCsiCamera::PixelFormatToMbusCode(const PixelFormat &format) const
{
	for (unsigned int code : sensor_->mbusCodes()) {
		PixelFormat pixelFormat = mbusCodeToPixelFormat(code);
		if (pixelFormat == format)
			return code;
	}

	return 0;
}

/**
 * \brief Retrieve the best sensor format for a desired output size and format
 * \param[in] size The desired size
 * \param[in] format The desired PixelFormat
 * \param[in] isp Optional CamssIsp pointer for taking ISP debayering margins into account
 *
 * \a size indicates the desired size at the output of the sensor. This method
 * selects the best media bus code and size supported by the sensor according
 * to the following criteria.
 *
 * - The desired \a size shall fit in the sensor output size to avoid the need
 *   to up-scale.
 * - The aspect ratio of sensor output size shall be as close as possible to
 *   the sensor's native resolution field of view.
 * - The sensor output size shall be as small as possible to lower the required
 *   bandwidth.
 *
 * When \a format is empty and multiple media bus codes can produce the same
 * size, the media bus code with the highest bits-per-pixel is selected.
 *
 * The returned sensor output format is guaranteed to be acceptable by the
 * setFormat() method without any modification.
 *
 * \return The best sensor output format matching the desired size and format
 * on success, or an empty format otherwise.
 */
V4L2SubdeviceFormat CamssCsiCamera::getSensorFormat(Size size,
						    const PixelFormat &format,
						    CamssIsp *isp) const
{
	unsigned int desiredArea = size.width * size.height;
	unsigned int bestArea = std::numeric_limits<unsigned int>::max();
	const Size &resolution = sensor_->resolution();
	std::vector<unsigned int> mbusCodes;
	float desiredRatio = static_cast<float>(resolution.width) /
			     resolution.height;
	float bestRatio = std::numeric_limits<float>::max();
	unsigned int desiredCode = 0;
	uint32_t bestCode = 0;
	uint8_t bestDepth = 0;
	Size bestSize;

	/* If no desired size use the sensor resolution. */
	if (size.isNull())
		size = resolution;

	if (format.isValid())
		desiredCode = PixelFormatToMbusCode(format);

	if (desiredCode)
		mbusCodes.push_back(desiredCode);
	else
		mbusCodes = sensor_->mbusCodes();

	for (unsigned int code : mbusCodes) {
		PixelFormat pixelFormat = mbusCodeToPixelFormat(code);
		BayerFormat bayerFormat = BayerFormat::fromPixelFormat(pixelFormat);
		Size margin;

		/* Only Bayer formats are supported for now */
		if (!bayerFormat.isValid())
			continue;

		const auto sizes = sensor_->sizes(code);
		if (!sizes.size())
			continue;

		if (isp)
			margin = isp->getMargins(pixelFormat);

		for (const Size &sz : sizes) {
			if (sz.width < (size.width + margin.width) ||
			    sz.height < (size.height + margin.height))
				continue;

			float ratio = static_cast<float>(sz.width) / sz.height;
			/*
			 * Ratios can differ by small mantissa difference which
			 * can affect the selection of the sensor output size
			 * wildly. We are interested in selection of the closest
			 * size with respect to the desired output size, hence
			 * comparing it with a single precision digit is enough.
			 */
			ratio = static_cast<unsigned int>(ratio * 10) / 10.0;
			float ratioDiff = std::abs(ratio - desiredRatio);
			unsigned int area = (sz.width - margin.width) *
					    (sz.height - margin.height);
			unsigned int areaDiff = area - desiredArea;

			if (ratioDiff > bestRatio)
				continue;

			if ((ratioDiff < bestRatio || areaDiff < bestArea) ||
			    (ratioDiff == bestRatio && areaDiff == bestArea &&
			     bayerFormat.bitDepth > bestDepth)) {
				bestRatio = ratioDiff;
				bestArea = areaDiff;
				bestSize = sz;
				bestCode = code;
				bestDepth = bayerFormat.bitDepth;
			}
		}
	}

	if (bestSize.isNull()) {
		LOG(Camss, Warning) << "No supported format or size found";
		return {};
	}

	V4L2SubdeviceFormat sensorFormat{};
	sensorFormat.code = bestCode;
	sensorFormat.size = bestSize;

	return sensorFormat;
}

/*
 * The pixel path writes lines in multiples of 16 pixels: the VFE crops the
 * image to that, centred (with an even offset, which keeps the Bayer order).
 */
Size CamssCsiCamera::outputSize(const Size &sensorSize) const
{
	if (!pixelPath_)
		return sensorSize;

	return { sensorSize.width & ~15U, sensorSize.height };
}

int CamssCsiCamera::tryFormat(const V4L2SubdeviceFormat &sensorFormat,
			      StreamConfiguration &cfg) const
{
	/* Try format to get stride and framesize */
	V4L2DeviceFormat format;
	format.fourcc = mbusCodeToV4L2PixelFormat(sensorFormat.code);
	format.size = outputSize(sensorFormat.size);
	format.planesCount = 1;

	int ret = output_->tryFormat(&format);
	if (ret < 0)
		return ret;

	if (format.planesCount != 1)
		return -EINVAL;

	cfg.size = format.size;
	cfg.pixelFormat = format.fourcc.toPixelFormat();
	cfg.stride = format.planes[0].bpl;
	cfg.frameSize = format.planes[0].size;

	return 0;
}

StreamConfiguration CamssCsiCamera::generateConfiguration(void) const
{
	std::map<PixelFormat, std::vector<SizeRange>> formats;

	for (unsigned int code : sensor_->mbusCodes()) {
		PixelFormat pixelFormat = mbusCodeToPixelFormat(code);
		if (!pixelFormat)
			continue;

		std::vector<SizeRange> sizes;
		for (const Size &sz : sensor_->sizes(code))
			sizes.emplace_back(sz);

		formats[pixelFormat] = sizes;
	}

	StreamConfiguration cfg{ StreamFormats{ formats } };

	V4L2SubdeviceFormat sensorFormat = getSensorFormat();

	if (tryFormat(sensorFormat, cfg))
		return {};

	cfg.bufferCount = kBufferCount;

	return cfg;
}

StreamConfiguration CamssCsiCamera::validate(const StreamConfiguration &req,
					     CamssIsp *isp) const
{
	StreamConfiguration cfg;

	/* Query the sensor static information for closest match. */
	V4L2SubdeviceFormat sensorFormat = getSensorFormat(req.size, req.pixelFormat, isp);

	if (tryFormat(sensorFormat, cfg))
		return {};

	cfg.bufferCount = std::max(kBufferCount, req.bufferCount);

	return cfg;
}

/**
 * \brief Configure the CamssCsi unit
 * \param[in] cfg Requested CamssCsi stream config from an earlier validate() call
 * \param[in] transform The transformation to be applied on the image sensor
 * \return 0 on success or a negative error code otherwise
 */
int CamssCsiCamera::configure(const StreamConfiguration &cfg, const Transform &transform)
{
	V4L2SubdeviceFormat sensorFormat;
	V4L2DeviceFormat outputFormat;
	int ret;

	for (auto &link : links_) {
		ret = link.sinkSubdev->entity()->disableLinks();
		if (ret)
			return ret;
	}

	sensorFormat = getSensorFormat(cfg.size, cfg.pixelFormat);
	/* This updates sensorFormat with the actual established format */
	ret = sensor_->setFormat(&sensorFormat, transform);
	if (ret)
		return ret;

	for (auto &link : links_) {
		if (!(link.link->flags() & MEDIA_LNK_FL_ENABLED)) {
			ret = link.link->setEnabled(true);
			if (ret)
				return ret;
		}

		MediaPad *sink = link.link->sink();
		ret = link.sinkSubdev->setFormat(sink->index(), &sensorFormat,
						 V4L2Subdevice::ActiveFormat);
		if (ret)
			return ret;
	}

	ret = configurePdaf(sensorFormat, transform);
	if (ret)
		return ret;

	outputFormat.fourcc = mbusCodeToV4L2PixelFormat(sensorFormat.code);
	outputFormat.size = outputSize(sensorFormat.size);
	outputFormat.planesCount = 1;

	/* This updates outputFormat with the actual established format */
	ret = output_->setFormat(&outputFormat);
	if (ret)
		return ret;

	if (!camssV4L2DeviceFormatMatchesStreamConfig(outputFormat, cfg, "CSI configure"))
		return -EIO; /* Must match the tryFormat() from validate() */

	bufferCount_ = cfg.bufferCount;
	transform_ = transform;
	bayerOrder_ = BayerFormat::fromMbusCode(sensorFormat.code).order;
	sensorSize_ = sensorFormat.size;
	IPACameraSensorInfo sensorInfo;
	if (!sensor_->sensorInfo(&sensorInfo))
		analogCrop_ = sensorInfo.analogCrop;
	else
		analogCrop_ = Rectangle(sensorFormat.size);

	return 0;
}

int CamssCsiCamera::exportBuffers(unsigned int count,
				  std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	return output_->exportBuffers(count, buffers);
}

bool CamssCsiCamera::acquireDevice()
{
	for (auto &link : links_) {
		if (!link.sinkSubdev->lock()) {
			releaseDevice();
			return false;
		}
	}

	return true;
}

void CamssCsiCamera::releaseDevice()
{
	for (auto &link : links_)
		link.sinkSubdev->unlock();
}

int CamssCsiCamera::start()
{
	/* The parameters node first, so that they apply from the first frame */
	int ret = startParams();
	if (ret)
		return ret;

	ret = output_->exportBuffers(bufferCount_, &buffers_);
	if (ret < 0) {
		stopParams();
		return ret;
	}

	ret = output_->importBuffers(bufferCount_);
	if (ret)
		LOG(Camss, Error) << "Failed to import CamssCsi buffers";

	for (std::unique_ptr<FrameBuffer> &buffer : buffers_)
		availableBuffers_.push(buffer.get());

	ret = startStats();
	if (ret)
		LOG(Camss, Warning) << "VFE statistics unavailable: " << strerror(-ret);

	ret = startPdaf();
	if (ret)
		LOG(Camss, Warning) << "PD pixels unavailable: " << strerror(-ret);

	ret = output_->streamOn();
	if (ret) {
		stopPdaf();
		stopStats();
		freeBuffers();
		stopParams();
		return ret;
	}

	return 0;
}

void CamssCsiCamera::stop()
{
	if (output_->streamOff())
		LOG(Camss, Error) << "CamssCsi stream off failed";

	stopPdaf();
	stopStats();
	freeBuffers();
	stopParams();
}

int CamssCsiCamera::startStats()
{
	if (!stats_)
		return 0;

	int ret = stats_->allocateBuffers(kStatsBufferCount, &statsBuffers_);
	if (ret < 0)
		return ret;

	for (std::unique_ptr<FrameBuffer> &buffer : statsBuffers_) {
		MappedFrameBuffer map(buffer.get(), MappedFrameBuffer::MapFlag::ReadWrite);
		if (!map.isValid() || map.planes()[0].size() < sizeof(camss_stats_tfe)) {
			stopStats();
			return -ENOMEM;
		}
		statsMaps_.emplace(buffer.get(), std::move(map));
	}

	for (std::unique_ptr<FrameBuffer> &buffer : statsBuffers_) {
		ret = stats_->queueBuffer(buffer.get());
		if (ret) {
			stopStats();
			return ret;
		}
	}

	ret = stats_->streamOn();
	if (ret) {
		stopStats();
		return ret;
	}

	return 0;
}

void CamssCsiCamera::stopStats()
{
	if (!stats_)
		return;

	stats_->streamOff();
	statsMaps_.clear();
	statsBuffers_.clear();
	stats_->releaseBuffers();
}

void CamssCsiCamera::statsBufferReady(FrameBuffer *buffer)
{
	if (buffer->metadata().status != FrameMetadata::FrameSuccess)
		return;

	auto it = statsMaps_.find(buffer);
	if (it == statsMaps_.end())
		return;

	auto *stats = reinterpret_cast<camss_stats_tfe *>(it->second.planes()[0].data());
	orderBayerGrids(*stats);
	if (stats->flags)
		statsReady.emit(*stats);

	stats_->queueBuffer(buffer);
}

/*
 * The Bayer grids of the VFE take the channels by position, as for a GRBG
 * sensor: the green of the red lines is the top left pixel of each 2x2
 * block, red the top right one, blue the bottom left one. Reorder the sums
 * of the other orders (the BGGR modes of the ov8856) to the channels of
 * struct camss_stats_bg_region, or the white balance takes the green for
 * red and blue.
 */
void CamssCsiCamera::orderBayerGrids(camss_stats_tfe &stats) const
{
	/* Grid channel holding the green of the red lines, of the blue lines, red, blue */
	static constexpr unsigned int kBggr[4] = { 3, 2, 1, 0 };
	static constexpr unsigned int kGbrg[4] = { 1, 0, 3, 2 };
	static constexpr unsigned int kRggb[4] = { 2, 3, 0, 1 };
	const unsigned int *src;

	switch (bayerOrder_) {
	case BayerFormat::BGGR:
		src = kBggr;
		break;
	case BayerFormat::GBRG:
		src = kGbrg;
		break;
	case BayerFormat::RGGB:
		src = kRggb;
		break;
	default:
		return;
	}

	auto reorder = [src](std::span<camss_stats_bg_region> regions) {
		for (camss_stats_bg_region &region : regions) {
			const camss_stats_bg_region in = region;
			for (unsigned int c = 0; c < 4; c++) {
				region.sum[c] = in.sum[src[c]];
				region.count[c] = in.count[src[c]];
			}
		}
	};

	if (stats.flags & CAMSS_STATS_FL_AEC_BG)
		reorder(stats.aec_bg);
	if (stats.flags & CAMSS_STATS_FL_AWB_BG)
		reorder(stats.awb_bg);
	if (stats.flags & CAMSS_STATS_FL_TL_BG)
		reorder(stats.tl_bg);
}

int CamssCsiCamera::startParams()
{
	if (!params_)
		return 0;

	int ret = params_->allocateBuffers(kParamsBufferCount, &paramsBuffers_);
	if (ret < 0)
		return ret;

	for (std::unique_ptr<FrameBuffer> &buffer : paramsBuffers_)
		freeParamsBuffers_.push(buffer.get());

	ret = params_->streamOn();
	if (ret) {
		stopParams();
		return ret;
	}

	/* The PD pixel selection, before RDI2 and the pixel path start */
	if (pdafActive_) {
		ret = queuePdafSelection();
		if (ret) {
			stopParams();
			return ret;
		}
	}

	return 0;
}

void CamssCsiCamera::stopParams()
{
	if (!params_)
		return;

	params_->streamOff();
	freeParamsBuffers_ = {};
	paramsBuffers_.clear();
	params_->releaseBuffers();
}

/*
 * Send the selection of the PD pixels (the whole frame, at full resolution)
 * in a parameters buffer of the VFE, before the stream starts: the TFE
 * needs it to set up RDI2.
 */
int CamssCsiCamera::queuePdafSelection()
{
	FrameBuffer *buffer = takeParamsBuffer();
	if (!buffer)
		return -ENOBUFS;

	MappedFrameBuffer map(buffer, MappedFrameBuffer::MapFlag::Write);
	if (!map.isValid() ||
	    map.planes()[0].size() < sizeof(v4l2_isp_params_buffer) + sizeof(camss_params_pdaf)) {
		releaseParamsBuffer(buffer);
		return -ENOMEM;
	}

	auto *params = reinterpret_cast<v4l2_isp_params_buffer *>(map.planes()[0].data());
	auto *block = reinterpret_cast<camss_params_pdaf *>(params->data);
	const Size &size = sensor_->resolution();

	params->version = V4L2_ISP_PARAMS_VERSION_V1;
	params->data_size = sizeof(*block);
	*block = {};
	block->header.type = CAMSS_PARAMS_PDAF;
	block->header.size = sizeof(*block);
	block->x_first = 0;
	block->x_last = size.width - 1;
	block->y_first = 0;
	block->y_last = size.height - 1;
	block->line_pattern = pdafLayout_.linePattern;
	block->pixel_pattern = pdafLayout_.pixelPattern;

	queueParamsBuffer(buffer, offsetof(v4l2_isp_params_buffer, data) + sizeof(*block));
	return 0;
}

FrameBuffer *CamssCsiCamera::takeParamsBuffer()
{
	if (freeParamsBuffers_.empty())
		return nullptr;

	FrameBuffer *buffer = freeParamsBuffers_.front();
	freeParamsBuffers_.pop();
	return buffer;
}

void CamssCsiCamera::queueParamsBuffer(FrameBuffer *buffer, unsigned int bytesused)
{
	buffer->_d()->metadata().planes()[0].bytesused = bytesused;
	if (params_->queueBuffer(buffer)) {
		LOG(Camss, Error) << "Failed to queue the VFE parameters";
		freeParamsBuffers_.push(buffer);
	}
}

void CamssCsiCamera::releaseParamsBuffer(FrameBuffer *buffer)
{
	freeParamsBuffers_.push(buffer);
}

FrameBuffer *CamssCsiCamera::queueBuffer(Request *request, FrameBuffer *rawBuffer)
{
	FrameBuffer *buffer = rawBuffer;

	/* If no buffer is provided in the request, use an internal one. */
	if (!buffer) {
		if (availableBuffers_.empty()) {
			LOG(Camss, Debug) << "CamssCsi buffer underrun";
			return nullptr;
		}

		buffer = availableBuffers_.front();
		availableBuffers_.pop();
		buffer->_d()->setRequest(request);
	}

	int ret = output_->queueBuffer(buffer);
	if (ret)
		return nullptr;

	return buffer;
}

void CamssCsiCamera::tryReturnBuffer(FrameBuffer *buffer)
{
	/*
	 * \todo Once more pipelines deal with buffers that may be allocated
	 * internally or externally this pattern might become a common need. At
	 * that point this check should be moved to something clever in
	 * FrameBuffer.
	 */
	for (const std::unique_ptr<FrameBuffer> &buf : buffers_) {
		if (buf.get() == buffer) {
			availableBuffers_.push(buffer);
			break;
		}
	}

	bufferAvailable.emit();
}

/*
 * Phase detection pixels of the sensors that have them, in the orientation
 * set by the flips: lines and pixels to keep in each period of 16, measured
 * on the full resolution mode.
 */
std::optional<CamssCsiCamera::PdafLayout>
CamssCsiCamera::pdafLayout(const Transform &transform) const
{
	if (sensor_->model() != "ov13b10")
		return std::nullopt;

	/*
	 * ov13b10: 16 PD pixels in each 32x32 block, pairs of shielded pixels
	 * 4 lines apart on the same column, at lines 1, 5, 9 and 13 of each 16.
	 */
	if (transform == Transform::Identity)
		return PdafLayout{ 0x2222, 0x4040 };
	if (transform == Transform::Rot180)
		return PdafLayout{ 0x2222, 0x0404 };

	return std::nullopt;
}

/*
 * The PD pixels need the full resolution mode of the sensor, the pixel path
 * of the VFE (which picks them) and its parameters node (which selects them).
 * LIBCAMERA_CAMSS_PDAF=0 keeps the old behaviour (binned modes, no PD).
 */
bool CamssCsiCamera::pdafSupported() const
{
	const char *env = utils::secure_getenv("LIBCAMERA_CAMSS_PDAF");
	if (env && !strcmp(env, "0"))
		return false;

	return pixelPath_ && params_ && pdaf_ && pdafLink_ &&
	       pdafLayout(Transform::Identity).has_value();
}

int CamssCsiCamera::configurePdaf(const V4L2SubdeviceFormat &sensorFormat,
				  const Transform &transform)
{
	pdafActive_ = false;
	if (!pdafLink_)
		return 0;

	std::optional<PdafLayout> layout = pdafLayout(transform);
	if (!pdafSupported() || !layout || sensorFormat.size != sensor_->resolution()) {
		if (pdafLink_->flags() & MEDIA_LNK_FL_ENABLED)
			return pdafLink_->setEnabled(false);
		return 0;
	}

	/* Kept lines and pixels of the frame */
	Size size;
	for (unsigned int x = 0; x < sensorFormat.size.width; x++)
		size.width += (layout->pixelPattern >> (x % 16)) & 1;
	for (unsigned int y = 0; y < sensorFormat.size.height; y++)
		size.height += (layout->linePattern >> (y % 16)) & 1;

	int ret = 0;
	if (!(pdafLink_->flags() & MEDIA_LNK_FL_ENABLED))
		ret = pdafLink_->setEnabled(true);
	if (ret)
		return ret;

	V4L2SubdeviceFormat format = sensorFormat;
	ret = pdafCsid_->setFormat(pdafLink_->source()->index(), &format);
	if (ret)
		return ret;
	format = sensorFormat;
	ret = pdafSubdev_->setFormat(0, &format);
	if (ret)
		return ret;
	format.code = MEDIA_BUS_FMT_Y16_1X16;
	format.size = size;
	ret = pdafSubdev_->setFormat(1, &format);
	if (ret)
		return ret;
	if (format.code != MEDIA_BUS_FMT_Y16_1X16 || format.size != size) {
		LOG(Camss, Warning) << "RDI2 can't output the PD pixels";
		return pdafLink_->setEnabled(false);
	}

	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = V4L2PixelFormat(V4L2_PIX_FMT_Y16);
	videoFormat.size = size;
	videoFormat.planesCount = 1;
	ret = pdaf_->setFormat(&videoFormat);
	if (ret)
		return ret;
	if (videoFormat.size != size) {
		LOG(Camss, Warning) << "RDI2 video node can't take the PD pixels";
		return pdafLink_->setEnabled(false);
	}

	pdafLayout_ = *layout;
	pdafSize_ = size;
	pdafStride_ = videoFormat.planes[0].bpl;
	pdafActive_ = true;

	LOG(Camss, Info)
		<< "PD pixels " << size << " (lines " << utils::hex(layout->linePattern, 4)
		<< ", pixels " << utils::hex(layout->pixelPattern, 4) << ")";

	return 0;
}

int CamssCsiCamera::startPdaf()
{
	if (!pdafActive_)
		return 0;

	int ret = pdaf_->allocateBuffers(kPdafBufferCount, &pdafBuffers_);
	if (ret < 0)
		return ret;

	for (std::unique_ptr<FrameBuffer> &buffer : pdafBuffers_) {
		MappedFrameBuffer map(buffer.get(), MappedFrameBuffer::MapFlag::Read);
		if (!map.isValid() ||
		    map.planes()[0].size() < pdafStride_ * pdafSize_.height) {
			stopPdaf();
			return -ENOMEM;
		}
		pdafMaps_.emplace(buffer.get(), std::move(map));
	}

	for (std::unique_ptr<FrameBuffer> &buffer : pdafBuffers_) {
		ret = pdaf_->queueBuffer(buffer.get());
		if (ret) {
			stopPdaf();
			return ret;
		}
	}

	ret = pdaf_->streamOn();
	if (ret) {
		stopPdaf();
		return ret;
	}

	pdafDumpCount_ = 0;
	return 0;
}

void CamssCsiCamera::stopPdaf()
{
	if (!pdaf_ || pdafBuffers_.empty())
		return;

	pdaf_->streamOff();
	pdafMaps_.clear();
	pdafBuffers_.clear();
	pdaf_->releaseBuffers();
}

void CamssCsiCamera::pdafBufferReady(FrameBuffer *buffer)
{
	auto it = pdafMaps_.find(buffer);
	if (it == pdafMaps_.end())
		return;

	const FrameMetadata &metadata = buffer->metadata();
	if (metadata.status == FrameMetadata::FrameSuccess) {
		std::span<const uint8_t> data = it->second.planes()[0];
		std::span<const uint16_t> samples(reinterpret_cast<const uint16_t *>(data.data()),
					     pdafStride_ / 2 * pdafSize_.height);

		/* Debug: LIBCAMERA_CAMSS_PDAF_DUMP=path, %u for numbered files */
		const char *dump = utils::secure_getenv("LIBCAMERA_CAMSS_PDAF_DUMP");
		if (dump && pdafDumpCount_++ % 30 == 0) {
			char name[256];
			snprintf(name, sizeof(name), dump, metadata.sequence);
			std::ofstream file(name, std::ios::binary);
			file.write(reinterpret_cast<const char *>(samples.data()),
				   samples.size_bytes());
		}

		CamssPdafFrame frame{
			metadata.sequence, samples, pdafStride_ / 2, pdafSize_,
			static_cast<unsigned int>(std::popcount(pdafLayout_.linePattern)),
			static_cast<unsigned int>(std::popcount(pdafLayout_.pixelPattern)),
			sensorSize_,
		};
		pdafReady.emit(frame);
	}

	/* Buffers cancelled by the stream off stay with us */
	if (metadata.status != FrameMetadata::FrameCancelled)
		pdaf_->queueBuffer(buffer);
}

/*
 * Map a rectangle of the pixel array active area, as the controls give them
 * (AfWindows), to the frame out of the sensor: through the analogue crop,
 * the binning and the flips.
 */
Rectangle CamssCsiCamera::frameRect(const Rectangle &rect) const
{
	if (sensorSize_.isNull() || analogCrop_.isNull())
		return {};

	const double sx = static_cast<double>(sensorSize_.width) / analogCrop_.width;
	const double sy = static_cast<double>(sensorSize_.height) / analogCrop_.height;
	auto mapX = [&](int x) {
		return std::clamp<int>(std::lround((x - analogCrop_.x) * sx), 0, sensorSize_.width);
	};
	auto mapY = [&](int y) {
		return std::clamp<int>(std::lround((y - analogCrop_.y) * sy), 0, sensorSize_.height);
	};

	int x0 = mapX(rect.x), x1 = mapX(rect.x + static_cast<int>(rect.width));
	int y0 = mapY(rect.y), y1 = mapY(rect.y + static_cast<int>(rect.height));
	if (!!(transform_ & Transform::HFlip)) {
		std::swap(x0, x1);
		x0 = sensorSize_.width - x0;
		x1 = sensorSize_.width - x1;
	}
	if (!!(transform_ & Transform::VFlip)) {
		std::swap(y0, y1);
		y0 = sensorSize_.height - y0;
		y1 = sensorSize_.height - y1;
	}

	return Rectangle(x0, y0, static_cast<unsigned int>(x1 - x0),
			 static_cast<unsigned int>(y1 - y0));
}

void CamssCsiCamera::freeBuffers()
{
	availableBuffers_ = {};
	buffers_.clear();

	if (output_->releaseBuffers())
		LOG(Camss, Error) << "Failed to release CamssCsi buffers";
}

CamssCsi::CamssCsi()
{
}

void CamssCsi::getEntities(std::vector<MediaEntity *> &ents, const char *fmt, unsigned int max)
{
	for (unsigned int i = 0; i < max; i++) {
		char name[16];
		snprintf(name, sizeof(name), fmt, i);
		MediaEntity *ent = camssMediaDev_->getEntityByName(name);
		if (ent)
			ents.push_back(ent);
	}
}

CamssCsi::Cameras CamssCsi::match(PipelineHandler *pipe, DeviceEnumerator *enumerator)
{
	DeviceMatch camssDm("qcom-camss");
	Cameras cameras;

	/*
	 * On SoCs where the CSI-phy is a separate dt-node (e.g. x1e), only
	 * actually used phys are there. So no match on "msm_csiphy%d".
	 */

	for (unsigned int i = 0; i < kMinCsiDecoders; i++)
		camssDm.add("msm_csid" + std::to_string(i));

	for (unsigned int i = 0; i < kMinVfes; i++) {
		camssDm.add("msm_vfe" + std::to_string(i) + "_rdi0");
		camssDm.add("msm_vfe" + std::to_string(i) + "_rdi1");
		camssDm.add("msm_vfe" + std::to_string(i) + "_rdi2");
	}

	camssMediaDev_ = pipe->acquireMediaDevice(enumerator, camssDm);
	if (!camssMediaDev_)
		return {};

	getEntities(phys_, "msm_csiphy%d", kMaxCsiPhys);
	getEntities(csids_, "msm_csid%d", kMaxCsiDecoders);

	/*
	 * Use the pixel path of the VFEs that have one: unlike the raw dump
	 * interfaces (RDI) it goes through the Bayer processing of the VFE,
	 * lens shading for instance. LIBCAMERA_CAMSS_RDI=1 forces RDI0.
	 */
	const char *forceRdi = utils::secure_getenv("LIBCAMERA_CAMSS_RDI");
	bool usePix = !forceRdi || !strcmp(forceRdi, "0");
	for (unsigned int i = 0; i < kMaxVfes; i++) {
		std::string base = "msm_vfe" + std::to_string(i);
		MediaEntity *ent = usePix ? camssMediaDev_->getEntityByName(base + "_pix") : nullptr;
		if (!ent)
			ent = camssMediaDev_->getEntityByName(base + "_rdi0");
		if (ent)
			vfes_.push_back(ent);
	}

	LOG(Camss, Info) << "Found "
			 << phys_.size() << " CSI phy(s) "
			 << csids_.size() << " CSI decoders "
			 << vfes_.size() << " VFEs";

	for (auto &phy : phys_) {
		std::unique_ptr<CamssCsiCamera> camera = enumCamera(phy);
		if (camera)
			cameras.push_back(std::move(camera));
	}

	return cameras;
}

std::unique_ptr<CamssCsiCamera> CamssCsi::enumCamera(MediaEntity *phy)
{
	std::unique_ptr<CamssCsiCamera> cam = std::make_unique<CamssCsiCamera>();
	int ret;

	/* CSI phy has a sink pad for the sensor at index 0. */
	if (phy->pads().empty() || phy->pads()[0]->links().empty())
		return nullptr;

	MediaEntity *sensor =
		phy->pads()[0]->links()[0]->source()->entity();
	cam->sensor_ = CameraSensorFactoryBase::create(sensor);
	if (!cam->sensor_)
		return nullptr;

	if (csids_.empty()) {
		LOG(Camss, Warning)
			<< "Not enough CSI decoders to enumerate all cameras\n";
		return nullptr;
	}

	if (vfes_.empty()) {
		LOG(Camss, Warning)
			<< "Not enough VFEs to enumerate all cameras\n";
		return nullptr;
	}

	MediaEntity *csid = csids_.front();
	MediaEntity *vfe = vfes_.front();

	for (unsigned int i = 0; i < CamssCsiCamera::LinkCount; i++) {
		auto &link = cam->links_[i];

		switch (i) {
		case CamssCsiCamera::SensorPhyLink:
			link.link = camssMediaDev_->link(sensor, 0, phy, 0);
			link.sinkSubdev = std::make_unique<V4L2Subdevice>(phy);
			break;
		case CamssCsiCamera::PhyCsidLink:
			link.link = camssMediaDev_->link(phy, 1, csid, 0);
			link.sinkSubdev = std::make_unique<V4L2Subdevice>(csid);
			break;
		case CamssCsiCamera::CsidVfeLink:
			/* The CSID source pad that feeds this VFE interface */
			link.link = nullptr;
			for (MediaPad *pad : csid->pads()) {
				for (MediaLink *l : pad->links()) {
					if (l->source() == pad &&
					    l->sink()->entity() == vfe &&
					    l->sink()->index() == 0) {
						link.link = l;
						break;
					}
				}
				if (link.link)
					break;
			}
			link.sinkSubdev = std::make_unique<V4L2Subdevice>(vfe);
			break;
		}

		if (!link.link) {
			LOG(Camss, Error) << "Error enumerating links";
			return nullptr;
		}

		ret = link.sinkSubdev->open();
		if (ret)
			return nullptr;
	}

	/* VFE has a source pad to its /dev/video# node at index 1. */
	if (vfe->pads().size() < 2 || vfe->pads()[1]->links().empty())
		return nullptr;

	MediaEntity *output =
		vfe->pads()[1]->links()[0]->sink()->entity();
	cam->output_ = std::make_unique<V4L2VideoDevice>(output);
	ret = cam->output_->open();
	if (ret)
		return nullptr;

	/* msm_vfeN_pix: the pixel path, which may have an ISP parameters node */
	const std::string &vfeName = vfe->name();
	if (vfeName.size() > 4 && vfeName.compare(vfeName.size() - 4, 4, "_pix") == 0) {
		cam->pixelPath_ = true;

		std::string statsName = vfeName.substr(0, vfeName.size() - 4) + "_stats";
		MediaEntity *statsEnt = camssMediaDev_->getEntityByName(statsName);
		if (statsEnt) {
			cam->stats_ = std::make_unique<V4L2VideoDevice>(statsEnt);
			if (cam->stats_->open())
				cam->stats_.reset();
			else
				cam->stats_->bufferReady.connect(cam.get(),
								 &CamssCsiCamera::statsBufferReady);
		}

		/* RDI2 of the same VFE, for the PD pixels */
		std::string base = vfeName.substr(0, vfeName.size() - 4);
		MediaEntity *rdi2 = camssMediaDev_->getEntityByName(base + "_rdi2");
		if (rdi2 && rdi2->pads().size() >= 2 && !rdi2->pads()[1]->links().empty()) {
			for (MediaPad *pad : csid->pads()) {
				for (MediaLink *l : pad->links()) {
					if (l->source() == pad && l->sink()->entity() == rdi2)
						cam->pdafLink_ = l;
				}
			}
			MediaEntity *node = rdi2->pads()[1]->links()[0]->sink()->entity();
			cam->pdafCsid_ = std::make_unique<V4L2Subdevice>(csid);
			cam->pdafSubdev_ = std::make_unique<V4L2Subdevice>(rdi2);
			cam->pdaf_ = std::make_unique<V4L2VideoDevice>(node);
			if (!cam->pdafLink_ || cam->pdafCsid_->open() ||
			    cam->pdafSubdev_->open() || cam->pdaf_->open()) {
				cam->pdafLink_ = nullptr;
				cam->pdaf_.reset();
			} else {
				cam->pdaf_->bufferReady.connect(cam.get(),
								&CamssCsiCamera::pdafBufferReady);
			}
		}

		std::string paramsName = vfeName.substr(0, vfeName.size() - 4) + "_params";
		MediaEntity *paramsEnt = camssMediaDev_->getEntityByName(paramsName);
		if (paramsEnt) {
			cam->params_ = std::make_unique<V4L2VideoDevice>(paramsEnt);
			if (cam->params_->open())
				cam->params_.reset();
			else
				cam->params_->bufferReady.connect(cam.get(),
								  &CamssCsiCamera::releaseParamsBuffer);
		}
	}

	LOG(Camss, Info)
		<< "Sensor " << cam->sensor_->entity()->name()
		<< " phy " << phy->name()
		<< " decoder " << csid->name()
		<< " VFE " << vfe->name();

	csids_.erase(csids_.begin());
	vfes_.erase(vfes_.begin());
	return cam;
}

} /* namespace libcamera */
