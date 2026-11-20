/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS OPE ISP class
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include "camss_isp_ope.h"

#include <algorithm>
#include <cmath>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera_manager.h"
#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/framebuffer.h" // FIXME drop once softIPA (ab)use is gone
#include "libcamera/internal/ipa_manager.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/software_isp/debayer_params.h"
#include "libcamera/internal/software_isp/swstats_cpu.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

#include "camss_frames.h"
#include "camss_params.h"
#include "camss_util.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Camss)

namespace {

static const std::map<PixelFormat, uint32_t> inputFormatToMediaBus = {
	{ formats::SBGGR8, MEDIA_BUS_FMT_SBGGR8_1X8 },
	{ formats::SGBRG8, MEDIA_BUS_FMT_SGBRG8_1X8 },
	{ formats::SGRBG8, MEDIA_BUS_FMT_SGRBG8_1X8 },
	{ formats::SRGGB8, MEDIA_BUS_FMT_SRGGB8_1X8 },
	{ formats::SBGGR10_CSI2P, MEDIA_BUS_FMT_SBGGR10_1X10 },
	{ formats::SGBRG10_CSI2P, MEDIA_BUS_FMT_SGBRG10_1X10 },
	{ formats::SGRBG10_CSI2P, MEDIA_BUS_FMT_SGRBG10_1X10 },
	{ formats::SRGGB10_CSI2P, MEDIA_BUS_FMT_SRGGB10_1X10 },
};

static const std::map<PixelFormat, uint32_t> outputFormatToMediaBus = {
	{ formats::NV12, MEDIA_BUS_FMT_YUYV8_1_5X8 },
	{ formats::NV21, MEDIA_BUS_FMT_YVYU8_1_5X8 },
	{ formats::NV16, MEDIA_BUS_FMT_YUYV8_2X8 },
	{ formats::NV61, MEDIA_BUS_FMT_YUYV8_2X8 },
	{ formats::NV24, MEDIA_BUS_FMT_YUV8_1X24 },
	{ formats::NV42, MEDIA_BUS_FMT_YUV8_1X24 },
	{ formats::R8, MEDIA_BUS_FMT_Y8_1X8 },
};

} /* namespace */

std::weak_ptr<MediaDevice> CamssIspOpe::sharedMediaDev_;
CamssIspOpe *CamssIspOpe::owner_ = nullptr;
bool CamssIspOpe::ownerStreaming_ = false;

/**
 * \class CamssIspOpe
 * \brief CAMSS ISP class for the Offline Processing Engine (OPE) ISP
 */

/**
 * \brief Constructs CamssIspOpe object
 * \param[in] pipe The pipeline handler in use
 * \param[in] opeMediaDev The OPE MediaDevice
 * \param[in] sensor Pointer to the CameraSensor instance owned by the pipeline
 * \param[in] frameInfos Pointer to CamssFrames instance owned by the pipeline
 * \param[out] ControlInfoMap to which to add ISP provided controls
 */
CamssIspOpe::CamssIspOpe(PipelineHandler *pipe, std::shared_ptr<MediaDevice> opeMediaDev,
			 const CameraSensor *sensor, CamssFrames *frameInfos,
			 ControlInfoMap *ispControls)
	: opeMediaDev_(std::move(opeMediaDev)), sensor_(sensor), frameInfos_(frameInfos)
{
	sharedParams_ = SharedMemObject<DebayerParams>("softIsp_params");
	if (!sharedParams_) {
		LOG(Camss, Error) << "Failed to create shared memory for parameters";
		return;
	}

	const CameraManager &cm = *pipe->cameraManager();

	stats_ = std::make_unique<SwStatsCpu>(cm);
	if (!stats_->isValid()) {
		LOG(Camss, Error) << "Failed to create SwStatsCpu object";
		return;
	}

	vfeStats_ = std::make_unique<camss_stats_tfe>();
	useVfeStats_ = !utils::secure_getenv("LIBCAMERA_CAMSS_CPU_STATS");

	stats_->statsReady.connect(this,
				   [&](uint32_t frame, uint32_t statsBufferId) {
					   SwIspStats &stats = stats_->sharedStats();

					   if (vfeStatsValid_)
						   applyVfeStats(stats);

					   /* The last row sums of the OPE, of an earlier frame */
					   stats.rowSumsCount = rowSumsCount_;
					   stats.rowSumsLines = rowSumsLines_;
					   stats.rowSumsSequence = rowSumsSequence_;
					   stats.rowSumsTimestamp = rowSumsTimestamp_;
					   std::copy(rowSums_.begin(), rowSums_.end(),
						     stats.rowSums.begin());
					   statsReady.emit(frame, statsBufferId);
				   });

	ipa_ = pipe->createIPA<ipa::softisp::IPAProxySoftIsp>(0, 0);
	if (!ipa_) {
		LOG(Camss, Error) << "Creating IPA failed";
		return;
	}

	/*
	 * The API tuning file is made from the sensor name. If the tuning file
	 * isn't found, fall back to the 'uncalibrated' file.
	 */
	std::string ipaTuningFile =
		ipa_->configurationFile(sensor->model() + ".yaml", "uncalibrated.yaml");

	IPACameraSensorInfo sensorInfo{};
	int ret = sensor->sensorInfo(&sensorInfo);
	if (ret) {
		LOG(Camss, Error) << "Camera sensor information not available";
		ipa_.reset();
		return;
	}

	bool ccmEnabled;
	bool lscEnabled;
	ret = ipa_->init(IPASettings{ ipaTuningFile, sensor->model() },
			 stats_->getStatsFD(),
			 sharedParams_.fd(),
			 sensorInfo,
			 sensor->controls(),
			 ispControls,
			 &ccmEnabled,
			 &lscEnabled);
	if (ret) {
		LOG(Camss, Error) << "IPA init failed";
		ipa_.reset();
		return;
	}

	ipa_->paramsComputed.connect(this, &CamssIspOpe::paramsComputed);
	ipa_->metadataReady.connect(this,
				    [&](uint32_t frame, const ControlList &metadata) {
					    metadataReady.emit(frame, metadata);
				    });
	ipa_->setSensorControls.connect(this,
					[&](const ControlList &sensorControls) {
						setSensorControls.emit(sensorControls);
					});
	ipa_->setLensControls.connect(this,
				      [&](const ControlList &lensControls) {
					      setLensControls.emit(lensControls);
				      });
}

CamssIspOpe::~CamssIspOpe()
{
	if (owner_ == this) {
		owner_ = nullptr;
		ownerStreaming_ = false;
	}
}

bool CamssIspOpe::isValid()
{
	return !!ipa_;
}

Size CamssIspOpe::getMargins([[maybe_unused]] PixelFormat inputFormat)
{
	/* TODO: Do we really not need any margins on OPE? */
	return Size();
}

int CamssIspOpe::init()
{
	MediaEntity *paramsEnt, *inputEnt, *procEnt, *dispEnt, *dispOutputEnt;
	int ret;

	if (!isValid())
		return -ENOMEM;

	paramsEnt = opeMediaDev_->getEntityByName("ope_params");
	inputEnt = opeMediaDev_->getEntityByName("ope_input");
	procEnt = opeMediaDev_->getEntityByName("ope_proc");
	dispEnt = opeMediaDev_->getEntityByName("ope_disp");
	dispOutputEnt = opeMediaDev_->getEntityByName("ope_disp_output");

	if (!paramsEnt || !inputEnt || !procEnt || !dispEnt || !dispOutputEnt) {
		LOG(Camss, Error) << "Did not find expected entities";
		return -EINVAL;
	}

	params_ = std::make_unique<V4L2VideoDevice>(paramsEnt);
	ret = params_->open();
	if (ret)
		return ret;

	params_->bufferReady.connect(this, &CamssIspOpe::parameterBufferReady);

	input_ = std::make_unique<V4L2VideoDevice>(inputEnt);
	ret = input_->open();
	if (ret)
		return ret;

	input_->bufferReady.connect(this, [&](FrameBuffer *f) {
		inputBufferReady.emit(f);
	});

	proc_ = std::make_unique<V4L2Subdevice>(procEnt);
	ret = proc_->open();
	if (ret)
		return ret;

	disp_ = std::make_unique<V4L2Subdevice>(dispEnt);
	ret = disp_->open();
	if (ret)
		return ret;

	output_ = std::make_unique<V4L2VideoDevice>(dispOutputEnt);
	ret = output_->open();
	if (ret)
		return ret;

	output_->bufferReady.connect(this, [&](FrameBuffer *f) {
		outputBufferReady.emit(f);
	});

	/* Older kernels have no statistics node */
	MediaEntity *statsEnt = opeMediaDev_->getEntityByName("ope_stats");
	if (statsEnt) {
		opeStats_ = std::make_unique<V4L2VideoDevice>(statsEnt);
		ret = opeStats_->open();
		if (ret)
			return ret;

		opeStats_->bufferReady.connect(this, &CamssIspOpe::opeStatsBufferReady);
	}

	return 0;
}

/* Note cfg is const / not modified when update_stride_and_size is false */
int CamssIspOpe::trySetVideoCfg(V4L2VideoDevice *v4l2Dev, StreamConfiguration &cfg,
				bool set, bool update_stride_and_size,
				const char *msgPrefix) const
{
	int ret;

	V4L2DeviceFormat v4l2Format;
	v4l2Format.fourcc = v4l2Dev->toV4L2PixelFormat(cfg.pixelFormat);
	v4l2Format.size = cfg.size;
	v4l2Format.planes[0].bpl = cfg.stride;
	v4l2Format.planesCount = 1;

	if (set)
		ret = v4l2Dev->setFormat(&v4l2Format);
	else
		ret = v4l2Dev->tryFormat(&v4l2Format);

	if (ret < 0) {
		LOG(Camss, Error) << msgPrefix << " error: " << strerror(-ret);
		return ret;
	}

	if (update_stride_and_size) {
		cfg.stride = v4l2Format.planes[0].bpl;
		cfg.frameSize = v4l2Format.planes[0].size;
	}

	if (!camssV4L2DeviceFormatMatchesStreamConfig(v4l2Format, cfg, msgPrefix))
		return -EINVAL;

	return 0;
}

StreamConfiguration CamssIspOpe::generateConfiguration(const StreamConfiguration &raw) const
{
	if (!inputFormatToMediaBus.count(raw.pixelFormat)) {
		LOG(Camss, Warning) << "Unsupported pixel format " << raw.pixelFormat;
		return {};
	}

	if (trySetVideoCfg(input_.get(), const_cast<StreamConfiguration &>(raw),
			   false, false, "OPE input try format"))
		return {};

	/* OPE always supports all output formats */
	std::vector<SizeRange> sizesVector = { SizeRange(kMinOutputSize, raw.size, 2, 2) };
	std::map<PixelFormat, std::vector<SizeRange>> formats;
	for (auto it = outputFormatToMediaBus.begin(); it != outputFormatToMediaBus.end(); it++)
		formats[it->first] = sizesVector;

	StreamConfiguration cfg{ StreamFormats{ formats } };
	cfg.size = raw.size;
	cfg.pixelFormat = formats::NV12; /* Default to NV12 output */
	cfg.bufferCount = kBufferCount;

	return cfg;
}

int CamssIspOpe::trySetSubdevFormat(V4L2Subdevice *subdev,
				    unsigned int pad,
				    const V4L2SubdeviceFormat &fmt,
				    V4L2Subdevice::Whence whence,
				    const char *msgPrefix) const
{
	V4L2SubdeviceFormat subdevFormat = fmt;

	int ret = subdev->setFormat(pad, &subdevFormat, whence);
	if (ret < 0) {
		LOG(Camss, Error) << msgPrefix << " try/set format error: " << strerror(-ret);
		return ret;
	}

	if (subdevFormat.size != fmt.size || subdevFormat.code != fmt.code) {
		LOG(Camss, Error) << msgPrefix << " mismatch asked "
				  << fmt.size << "/" << fmt.code << " got "
				  << subdevFormat.size << "/" << subdevFormat.code;
		return -EINVAL;
	}

	return 0;
}

int CamssIspOpe::trySetSubdevSelection(V4L2Subdevice *subdev,
				       unsigned int pad,
				       unsigned int target,
				       const Rectangle &rect,
				       V4L2Subdevice::Whence whence,
				       const char *msgPrefix) const
{
	struct Rectangle r = rect;

	int ret = subdev->setSelection(pad, target, &r, whence);
	if (ret < 0) {
		LOG(Camss, Error) << msgPrefix << " set selection error: " << strerror(-ret);
		return ret;
	}

	if (r != rect) {
		LOG(Camss, Error) << msgPrefix << " mismatch asked "
				  << rect << " got " << r;
		return -EINVAL;
	}

	return 0;
}

int CamssIspOpe::trySetPipelineConfig(const StreamConfiguration &inputCfg,
				      [[maybe_unused]] const StreamConfiguration &outputCfg,
				      V4L2Subdevice::Whence whence) const
{
	if (!inputFormatToMediaBus.count(inputCfg.pixelFormat)) {
		LOG(Camss, Warning) << "Unsupported pixel format " << inputCfg.pixelFormat;
		return -EINVAL;
	}

	V4L2SubdeviceFormat subdevFormat;
	subdevFormat.code = inputFormatToMediaBus.at(inputCfg.pixelFormat);
	subdevFormat.size = inputCfg.size;

	int ret = trySetSubdevFormat(proc_.get(), PROC_PAD_INPUT, subdevFormat,
				     whence, "OPE proc input");
	if (ret < 0)
		return ret;

	/*
	 * No input-crop, downscale instead to keep full field of view.
	 * \todo crop in x or y dimension to match requested output aspect,
	 * to keep square pixels after scaling.
	 */
	ret = trySetSubdevSelection(proc_.get(), PROC_PAD_INPUT, V4L2_SEL_TGT_CROP,
				    Rectangle(inputCfg.size), whence, "OPE input crop");
	if (ret < 0)
		return ret;

	ret = trySetSubdevSelection(proc_.get(), PROC_PAD_DISP, V4L2_SEL_TGT_COMPOSE,
				    Rectangle(outputCfg.size), whence, "OPE output compose");
	if (ret < 0)
		return ret;

	subdevFormat.code = outputFormatToMediaBus.at(outputCfg.pixelFormat);
	subdevFormat.size = outputCfg.size;

	ret = trySetSubdevFormat(proc_.get(), PROC_PAD_DISP, subdevFormat,
				 whence, "OPE proc disp out");
	if (ret < 0)
		return ret;

	ret = trySetSubdevFormat(disp_.get(), DISP_PAD_PROC, subdevFormat,
				 whence, "OPE disp proc in");
	if (ret < 0)
		return ret;

	ret = trySetSubdevFormat(disp_.get(), DISP_PAD_OUTPUT, subdevFormat,
				 whence, "OPE disp out");
	if (ret < 0)
		return ret;

	return 0;
}

StreamConfiguration CamssIspOpe::validate(const StreamConfiguration &raw, const StreamConfiguration &req) const
{
	if (trySetVideoCfg(input_.get(), const_cast<StreamConfiguration &>(raw),
			   false, false, "OPE input try format"))
		return {};

	StreamConfiguration cfg;

	for (auto it = outputFormatToMediaBus.begin(); it != outputFormatToMediaBus.end(); it++) {
		if (it->first == req.pixelFormat)
			cfg.pixelFormat = req.pixelFormat;
	}

	if (!cfg.pixelFormat.isValid())
		cfg.pixelFormat = formats::NV12; /* Default to NV12 output */

	if (SizeRange(kMinOutputSize, raw.size, 2, 2).contains(req.size))
		cfg.size = req.size;
	else
		cfg.size = raw.size;

	int ret = trySetPipelineConfig(raw, cfg, V4L2Subdevice::TryFormat);
	if (ret < 0)
		return {};

	ret = trySetVideoCfg(output_.get(), cfg, false, true, "OPE output try format");
	if (ret < 0)
		return {};

	cfg.bufferCount = std::max(kBufferCount, req.bufferCount);
	cfg.setStream(const_cast<Stream *>(&outStream_));

	return cfg;
}

int CamssIspOpe::configure(const StreamConfiguration &inputCfg,
			   const StreamConfiguration &outputCfg,
			   ControlInfoMap *ispControls)
{
	ipa::softisp::IPAConfigInfo configInfo;
	configInfo.sensorControls = sensor_->controls();
	CameraLens *lens = const_cast<CameraSensor *>(sensor_)->focusLens();
	if (lens)
		configInfo.lensControls = lens->controls();

	int ret = ipa_->configure(configInfo, ispControls);
	if (ret < 0)
		return ret;

	inputSize_ = inputCfg.size;

	ret = stats_->configure(inputCfg);
	if (ret < 0)
		return ret;

	/* Use 2/3 center of image to reduce CPU load */
	Rectangle statsWindow;
	statsWindow.width = inputCfg.size.width * 2 / 3;
	statsWindow.height = inputCfg.size.height * 2 / 3;
	statsWindow.x = (inputCfg.size.width - statsWindow.width) / 2;
	statsWindow.y = (inputCfg.size.height - statsWindow.height) / 2;
	/* stats_->setWindow() takes care of necessary alignment itself */
	stats_->setWindow(statsWindow);

	if (owner_ && owner_ != this && ownerStreaming_) {
		LOG(Camss, Error) << "The OPE is in use by another camera";
		return -EBUSY;
	}

	inputCfg_ = inputCfg;
	outputCfg_ = outputCfg;
	inputBufferCount_ = inputCfg.bufferCount;
	outputBufferCount_ = outputCfg.bufferCount;

	return applyFormats();
}

/* Program the formats of this camera on the shared OPE and take it */
int CamssIspOpe::applyFormats()
{
	int ret = trySetVideoCfg(input_.get(), inputCfg_, true, false,
				 "OPE input set format");
	if (ret < 0)
		return ret;

	ret = trySetPipelineConfig(inputCfg_, outputCfg_, V4L2Subdevice::ActiveFormat);
	if (ret < 0)
		return ret;

	ret = trySetVideoCfg(output_.get(), outputCfg_, true, false,
			     "OPE output set format");
	if (ret < 0)
		return ret;

	owner_ = this;
	return 0;
}

int CamssIspOpe::allocateBuffers(unsigned int bufferCount)
{
	int ret;

	if (owner_ != this) {
		if (owner_ && ownerStreaming_) {
			LOG(Camss, Error) << "The OPE is in use by another camera";
			return -EBUSY;
		}
		/* Another camera programmed the OPE since our configure() */
		ret = applyFormats();
		if (ret < 0)
			return ret;
	}
	ownerStreaming_ = true;

	ret = input_->importBuffers(inputBufferCount_);
	if (ret < 0)
		return ret;

	ret = output_->importBuffers(outputBufferCount_);
	if (ret < 0) {
		freeBuffers();
		return ret;
	}

	ret = params_->allocateBuffers(bufferCount, &paramBuffers_);
	if (ret < 0) {
		freeBuffers();
		return ret;
	}

	if (opeStats_) {
		ret = opeStats_->allocateBuffers(bufferCount, &opeStatsBuffers_);
		if (ret < 0) {
			freeBuffers();
			return ret;
		}

		for (std::unique_ptr<FrameBuffer> &buffer : opeStatsBuffers_) {
			MappedFrameBuffer map(buffer.get(), MappedFrameBuffer::MapFlag::Read);
			if (!map.isValid() ||
			    map.planes()[0].size() < sizeof(camss_stats_ope)) {
				freeBuffers();
				return -ENOMEM;
			}
			opeStatsMaps_.emplace(buffer.get(), std::move(map));
			opeStatsFree_.push_back(buffer.get());
		}
	}

	/* Map buffers to the IPA. */
	unsigned int ipaBufferId = 1;

	/* Lambda function for future re-use with statsBuffers. */
	auto pushBuffers = [&](const std::vector<std::unique_ptr<FrameBuffer>> &buffers) {
		for (const std::unique_ptr<FrameBuffer> &buffer : buffers) {
			std::span<const FrameBuffer::Plane> planes = buffer->planes();

			buffer->setCookie(ipaBufferId++);
			ipaBuffers_.emplace_back(buffer->cookie(),
						 std::vector<FrameBuffer::Plane>{ planes.begin(),
										  planes.end() });
		}
	};

	pushBuffers(paramBuffers_);

	/* FIXME drop once using own camss IPA, which will map on IPA side */
	for (const IPABuffer &buffer : ipaBuffers_) {
		const FrameBuffer fb(buffer.planes);
		mappedIpaBuffers_.emplace(buffer.id,
					  MappedFrameBuffer(&fb, MappedFrameBuffer::MapFlag::ReadWrite));
	}

	frameInfos_->init(paramBuffers_, {});
	return 0;
}

void CamssIspOpe::freeBuffers()
{
	frameInfos_->clear();

	/* FIXME drop once using own camss IPA, which will map on IPA side */
	mappedIpaBuffers_.clear();

	ipaBuffers_.clear();
	paramBuffers_.clear();
	params_->releaseBuffers();
	if (opeStats_) {
		opeStatsFree_.clear();
		opeStatsMaps_.clear();
		opeStatsBuffers_.clear();
		opeStats_->releaseBuffers();
	}
	rowSumsCount_ = 0;
	output_->releaseBuffers();
	input_->releaseBuffers();

	if (owner_ == this)
		ownerStreaming_ = false;
}

int CamssIspOpe::exportOutputBuffers([[maybe_unused]] const Stream *stream, unsigned int count,
				     std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	return output_->exportBuffers(count, buffers);
}

void CamssIspOpe::queueBuffers(Request *request, FrameBuffer *inputBuffer)
{
	uint32_t frame = request->sequence();

	DmaSyncer inputDmaSync(inputBuffer->planes()[0].fd, DmaSyncer::SyncType::Read);

	MappedFrameBuffer input(inputBuffer, MappedFrameBuffer::MapFlag::Read);
	if (!input.isValid()) {
		LOG(Camss, Error) << "mmap-ing buffer(s) failed";
		return;
	}

	ipa_->queueRequest(frame, request->controls());
	/*
	 * The statistics look for the near grey blocks with the current white
	 * balance gains, as the CPU debayer does.
	 */
	const DebayerParams &current = *sharedParams_;
	stats_->setWhiteBalance(current.gains, current.blackLevel[1] * 255.0);
	stats_->processFrame(frame, 0, input);
	ipa_->computeParams(frame);
	/* paramsComputed() will queue all the buffers once the params are known. */
}

void CamssIspOpe::paramsComputed(uint32_t frame)
{
	CamssFrames::Info *info = frameInfos_->find(frame);
	if (!info)
		return;

	FrameBuffer *outputBuffer = nullptr;
	for (const auto &[stream, buffer] : info->request->buffers()) {
		if (stream == &outStream_)
			outputBuffer = buffer;
	}
	if (!outputBuffer) {
		LOG(Camss, Error) << "Missing output buffer";
		return;
	}

	/*
	 * FIXME drop once using own camss IPA, which will do this on IPA side.
	 * IPA paramsComputed signal should also pass a bytesused value back.
	 */
	uint32_t bufferId = info->paramBuffer->cookie();
	ipa::camss::CamssParams params(mappedIpaBuffers_.at(bufferId).planes()[0]);

	auto awbGains = params.block<ipa::camss::CamssBlocks::AwbGains>();
	DebayerParams debayerParams = *sharedParams_;
	/*
	 * Convert gains to 15uQ10 and store. The OPE subtracts the black level
	 * before the gains: scale them back to the full range, as the CPU
	 * debayer does, or the saturated green stays below the saturated red
	 * and blue and the highlights turn pink.
	 */
	auto gain = [](double g, double black) {
		return std::clamp(g / std::max(1.0 - black, 0.5), 0.0, 31.0) * 1024;
	};
	awbGains->r_gain = gain(debayerParams.gains.r(), debayerParams.blackLevel.r());
	awbGains->g_gain = gain(debayerParams.gains.g(), debayerParams.blackLevel.g());
	awbGains->b_gain = gain(debayerParams.gains.b(), debayerParams.blackLevel.b());
	/* Convert blacklevel to 0-65535 (u16) and store */
	awbGains->r_sub = debayerParams.blackLevel.r() * 65535;
	awbGains->g_sub = debayerParams.blackLevel.g() * 65535;
	awbGains->b_sub = debayerParams.blackLevel.b() * 65535;
	/* Unused */
	awbGains->r_add = 0;
	awbGains->g_add = 0;
	awbGains->b_add = 0;

	/*
	 * Colour correction matrix, applied by the OPE after the white balance
	 * and the demosaic as the CPU debayer does. The combined matrix is
	 * [output][input] in R, G, B order; the OPE orders both as G, B, R:
	 * a[] are the G input coefficients, b[] the B ones, c[] the R ones,
	 * and index 0, 1, 2 of each are the G, B, R outputs.
	 */
	auto ccm = params.block<ipa::camss::CamssBlocks::ColorCorrect>();
	const Matrix<float, 3, 3> &m = debayerParams.combinedMatrix;
	float maxCoeff = 0.0f;
	for (unsigned int i = 0; i < 3; i++)
		for (unsigned int j = 0; j < 3; j++)
			maxCoeff = std::max(maxCoeff, std::abs(m[i][j]));
	/* 12 bit signed coefficients: Q10 up to 2.0, then Q9, Q8, Q7 */
	unsigned int q = 10;
	while (q > 7 && maxCoeff >= static_cast<float>(1 << (11 - q)))
		q--;
	auto coeff = [q](float v) {
		return static_cast<int16_t>(std::clamp<long>(std::lround(v * (1 << q)),
							    -2048, 2047));
	};
	static constexpr unsigned int R = 0, G = 1, B = 2;
	static constexpr unsigned int opeOut[3] = { G, B, R };
	for (unsigned int o = 0; o < 3; o++) {
		ccm->a[o] = coeff(m[opeOut[o]][G]);
		ccm->b[o] = coeff(m[opeOut[o]][B]);
		ccm->c[o] = coeff(m[opeOut[o]][R]);
		ccm->k[o] = 0;
	}
	/* qfactor 0 is Q7, 3 is Q10 */
	ccm->qfactor = q - 7;

	/* Bad pixel correction and adaptive Bayer filter */
	if (debayerParams.bpcAbfEnabled) {
		const DebayerParams::BpcAbf &v = debayerParams.bpcAbf;
		auto bpc = params.block<ipa::camss::CamssBlocks::BpcAbf>();

		bpc.setEnabled(true);
		bpc->bpc_enable = 1;
		bpc->abf_enable = 1;
		bpc->single_bpc_enable = 0;
		bpc->hot_pixel_correction_disable = v.hotPixelCorrectionDisable;
		bpc->cold_pixel_correction_disable = v.coldPixelCorrectionDisable;
		bpc->same_channel_recovery = v.sameChannelRecovery;
		bpc->cross_process_enable = 0;
		bpc->bpc_fmax = v.bpcFmax;
		bpc->bpc_fmin = v.bpcFmin;
		bpc->bpc_max_shift = v.bpcMaxShift;
		bpc->bpc_min_shift = v.bpcMinShift;
		bpc->bpc_offset = v.bpcOffset;
		/* 12-bit black level */
		bpc->bpc_black_level = std::clamp(std::lround(debayerParams.blackLevel.g() * 4095), 0L, 1023L);
		bpc->fmax = v.fmax;
		bpc->fmin = v.fmin;
		bpc->bcc_offset = v.bccOffset;
		bpc->bpc_filter_offset = v.bpcFilterOffset;
		bpc->correction_thresh = v.correctionThresh;
		std::copy(v.distanceKerRb.begin(), v.distanceKerRb.end(), bpc->distance_ker_rb);
		std::copy(v.distanceKerGrgb.begin(), v.distanceKerGrgb.end(), bpc->distance_ker_grgb);
		std::copy(v.curveOffset.begin(), v.curveOffset.end(), bpc->curve_offset);
		bpc->anchor_lo = v.anchorLo;
		bpc->anchor_gap = v.anchorGap;
		bpc->rb_lo = v.rbLo;
		bpc->rb_slope = v.rbSlope;
		bpc->rb_shift = v.rbShift;
		bpc->grgb_lo = v.grgbLo;
		bpc->grgb_slope = v.grgbSlope;
		bpc->grgb_shift = v.grgbShift;
		/* Neutral radial noise reduction */
		for (unsigned int i = 0; i < 4; i++) {
			bpc->rnr_anchor[i] = i * 4095 / 3;
			bpc->rnr_noise_base[i] = 255;
			bpc->rnr_thresh_base[i] = 255;
			bpc->rnr_noise_slope[i] = 0;
			bpc->rnr_thresh_slope[i] = 0;
			bpc->rnr_noise_shift[i] = 0;
			bpc->rnr_thresh_shift[i] = 0;
		}
		std::copy(v.noiseLut.begin(), v.noiseLut.end(), bpc->noise_lut);
	}

	/* Wavelet noise reduction */
	if (debayerParams.wnrEnabled) {
		const DebayerParams::Wnr &v = debayerParams.wnr;
		auto wnr = params.block<ipa::camss::CamssBlocks::Wnr>();

		wnr.setEnabled(true);
		wnr->luma_enable = 1;
		wnr->chroma_enable = 1;
		for (unsigned int l = 0; l < 3; l++) {
			wnr->luma_layer_enable[l] = v.lumaLayerEnable[l];
			wnr->luma_weight[l] = v.lumaWeight[l];
			wnr->luma_radial_enable[l] = v.lumaRadialEnable[l];
			wnr->luma_weight_radial_enable[l] = v.lumaWeightRadialEnable[l];
			wnr->luma_threshold[l] = v.lumaThreshold[l];
			wnr->luma_noise_inv[l] = v.lumaNoiseInv[l];
		}
		for (unsigned int l = 0; l < 4; l++) {
			wnr->chroma_layer_enable[l] = v.chromaLayerEnable[l];
			wnr->chroma_weight[l] = v.chromaWeight[l];
			wnr->chroma_flag[l] = v.chromaFlag[l];
			wnr->chroma_radial_enable[l] = v.chromaRadialEnable[l];
			wnr->chroma_weight_radial_enable[l] = v.chromaWeightRadialEnable[l];
			for (unsigned int c = 0; c < 2; c++) {
				wnr->chroma_threshold[c][l] = v.chromaThreshold[c][l];
				wnr->chroma_noise_inv[c][l] = v.chromaNoiseInv[c][l];
			}
			wnr->radial_anchor[l] = v.radialAnchor[l];
			wnr->luma_strength_cf[l] = v.lumaStrengthCf[l];
			wnr->luma_weight_cf[l] = v.lumaWeightCf[l];
			wnr->chroma_strength_cf[l] = v.chromaStrengthCf[l];
			wnr->chroma_weight_cf[l] = v.chromaWeightCf[l];
		}
	}

	/* Adaptive spatial filter */
	if (debayerParams.asfEnabled) {
		const DebayerParams::Asf &v = debayerParams.asf;
		auto asf = params.block<ipa::camss::CamssBlocks::Asf>();

		asf.setEnabled(true);
		asf->enable = 1;
		asf->mode = v.mode;
		asf->strength = v.strength;
		asf->luma_target = v.lumaTarget;
		asf->gain_cap = v.gainCap;
		asf->median_blend_upper = v.medianBlendUpper;
		asf->median_blend_lower = v.medianBlendLower;
		asf->activity_clamp_threshold = v.activityClampThreshold;
		asf->clamp_upper = v.clampUpper;
		asf->clamp_lower = v.clampLower;
		std::copy(v.nzFlags.begin(), v.nzFlags.end(), asf->nz_flags);
		std::copy(v.sharpenCoeff.begin(), v.sharpenCoeff.end(), asf->sharpen_coeff);
		std::copy(v.lpfCoeff.begin(), v.lpfCoeff.end(), asf->lpf_coeff);
		std::copy(v.contrastCoeff.begin(), v.contrastCoeff.end(), asf->contrast_coeff);
		std::copy(v.radialAnchor.begin(), v.radialAnchor.end(), asf->radial_anchor);
		std::copy(v.activityCf.begin(), v.activityCf.end(), asf->activity_cf);
		std::copy(v.gainCf.begin(), v.gainCf.end(), asf->gain_cf);
		for (unsigned int i = 0; i < DebayerParams::kAsfLuts; i++)
			std::copy(v.lut[i].begin(), v.lut[i].end(), asf->lut[i]);
	}

	/* Global tone mapping */
	if (debayerParams.csmceEnabled) {
		auto csmce = params.block<ipa::camss::CamssBlocks::Csmce>();

		csmce.setEnabled(true);
		std::copy(debayerParams.csmceCfg.begin(), debayerParams.csmceCfg.end(),
			  csmce->cfg);
	}

	if (debayerParams.gtmEnabled) {
		auto gtm = params.block<ipa::camss::CamssBlocks::Gtm>();

		gtm.setEnabled(true);
		std::copy(debayerParams.gtmGain.begin(), debayerParams.gtmGain.end(), gtm->gain);
	}

	/* Local tone mapping */
	if (debayerParams.ltmEnabled) {
		const DebayerParams::Ltm &v = debayerParams.ltm;
		auto ltm = params.block<ipa::camss::CamssBlocks::Ltm>();

		ltm.setEnabled(true);
		ltm->flags = v.flags;
		std::copy(v.rgb2y.begin(), v.rgb2y.end(), ltm->rgb2y);
		std::copy(v.ipCfg.begin(), v.ipCfg.end(), ltm->ip_cfg);
		ltm->dc_min_step = v.dcMinStep;
		std::copy(v.lut.begin(), v.lut.end(), ltm->lut);
	}

	info->paramBuffer->_d()->metadata().planes()[0].bytesused = params.bytesused();
	params_->queueBuffer(info->paramBuffer);

	/* Lens shading and the rest of the Bayer processing happen in the VFE */
	paramsReady.emit(debayerParams);
	if (opeStats_ && !opeStatsFree_.empty()) {
		FrameBuffer *statsBuffer = opeStatsFree_.back();
		opeStatsFree_.pop_back();
		opeStats_->queueBuffer(statsBuffer);
	}
	output_->queueBuffer(outputBuffer);
	input_->queueBuffer(info->rawBuffer);
}

void CamssIspOpe::parameterBufferReady(FrameBuffer *f)
{
	CamssFrames::Info *info = frameInfos_->find(f);
	if (!info)
		return;

	info->paramDequeued = true;

	paramBufferReady.emit(f);
}

/* Keep the profile of the rows, the mean of the regions of each row */
void CamssIspOpe::opeStatsBufferReady(FrameBuffer *f)
{
	auto it = opeStatsMaps_.find(f);
	if (it == opeStatsMaps_.end())
		return;

	if (f->metadata().status == FrameMetadata::FrameSuccess) {
		const auto *stats =
			reinterpret_cast<const camss_stats_ope *>(it->second.planes()[0].data());

		if (stats->flags & CAMSS_STATS_FL_RS) {
			const unsigned int rows = std::min<unsigned int>(stats->rs_rows,
									 SwIspStats::kRowSumsSize);

			for (unsigned int r = 0; r < rows; r++) {
				uint32_t sum = 0;
				for (unsigned int c = 0; c < CAMSS_STATS_RS_COLS; c++)
					sum += stats->rs[r][c];
				rowSums_[r] = sum;
			}
			rowSumsCount_ = rows;
			rowSumsLines_ = stats->rs_region_height;
			rowSumsSequence_ = stats->sequence;
			rowSumsTimestamp_ = f->metadata().timestamp;
		}
	}

	opeStatsFree_.push_back(f);
}

void CamssIspOpe::vfeStatsReady(const camss_stats_tfe &stats)
{
	if (!useVfeStats_ || !(stats.flags & CAMSS_STATS_FL_AWB_BG) ||
	    !(stats.flags & CAMSS_STATS_FL_BHIST))
		return;

	if (!vfeStatsValid_)
		LOG(Camss, Info) << "Using the statistics of the VFE";

	*vfeStats_ = stats;
	vfeStatsValid_ = true;

	/*
	 * DEBUG: dump the tintless grid every 30 frames, or every 6 frames to
	 * numbered files with a %u in the path
	 */
	static const char *tlDump = getenv("LIBCAMERA_CAMSS_TL_DUMP");
	const bool numbered = tlDump && strstr(tlDump, "%u");
	if (tlDump && (stats.flags & CAMSS_STATS_FL_TL_BG) &&
	    !(stats.sequence % (numbered ? 6 : 30))) {
		char path[256];
		if (numbered)
			snprintf(path, sizeof(path), tlDump, stats.sequence);
		else
			snprintf(path, sizeof(path), "%s", tlDump);
		FILE *f = fopen(path, "w");
		if (f) {
			fprintf(f, "# seq %u x %u y %u w %u h %u\n", stats.sequence,
				stats.tl_x, stats.tl_y, stats.tl_region_width,
				stats.tl_region_height);
			for (const camss_stats_bg_region &r : stats.tl_bg)
				fprintf(f, "%u %u %u %u %u %u %u %u\n",
					r.sum[0], r.sum[1], r.sum[2], r.sum[3],
					r.count[0], r.count[1], r.count[2], r.count[3]);
			fclose(f);
		}
	}
}

/*
 * Phase detection profiles: in each zone of a grid over the frame, the mean of
 * each sample of the period of 16x16 pixels over the periods of a column, so
 * that the IPA can pair the shielded pixels and correlate them horizontally.
 */
void CamssIspOpe::pdafReady(const CamssPdafFrame &frame)
{
	constexpr unsigned int zx = SwIspStats::kPdafZonesX;
	constexpr unsigned int zy = SwIspStats::kPdafZonesY;
	const unsigned int tr = frame.tileRows, tc = frame.tileCols;
	const unsigned int tiles = tr * tc;

	if (!tr || !tc || tiles > SwIspStats::kPdafMaxTileSamples ||
	    frame.size.width % tc || frame.size.height % tr)
		return;

	const unsigned int periodsX = frame.size.width / tc;
	const unsigned int periodsY = frame.size.height / tr;
	const unsigned int length = periodsX / zx;
	if (!length || length > SwIspStats::kPdafMaxLength ||
	    frame.samples.size() < static_cast<size_t>(frame.stride) * frame.size.height)
		return;

	pdaf_.assign(zx * zy * tiles * length, 0.0f);
	std::vector<uint32_t> sums(tiles * length);

	for (unsigned int z = 0; z < zy; z++) {
		const unsigned int p0 = periodsY * z / zy, p1 = periodsY * (z + 1) / zy;

		for (unsigned int x = 0; x < zx; x++) {
			const unsigned int c0 = length * x;
			std::fill(sums.begin(), sums.end(), 0);

			for (unsigned int p = p0; p < p1; p++) {
				for (unsigned int i = 0; i < tr; i++) {
					const uint16_t *line = &frame.samples[(p * tr + i) * frame.stride];
					for (unsigned int c = 0; c < length; c++)
						for (unsigned int j = 0; j < tc; j++)
							sums[(i * tc + j) * length + c] +=
								line[(c0 + c) * tc + j];
				}
			}

			float *out = &pdaf_[((z * zx + x) * tiles) * length];
			for (unsigned int k = 0; k < tiles * length; k++)
				out[k] = static_cast<float>(sums[k]) / (p1 - p0);
		}
	}

	pdafSequence_ = frame.sequence;
	pdafTileRows_ = tr;
	pdafTileCols_ = tc;
	pdafLength_ = length;
	pdafFrameSize_ = frame.frameSize;
}

/*
 * Replace the CPU statistics with the ones of the VFE, which cover the whole
 * frame: the sums and the near grey sums from the Bayer grid of the white
 * balance (regions as blocks, on 8 bits, as the CPU statistics), the
 * histogram from the Bayer histogram, the sharpness from the focus
 * statistics.
 */
void CamssIspOpe::applyVfeStats(SwIspStats &stats) const
{
	/* As the CPU statistics */
	constexpr float kSumSaturation = 250.0f;
	constexpr float kGreyTolerance = 5.0f;
	constexpr float kGreyMinimum = 8.0f;

	if (!stats.valid)
		return;

	const DebayerParams &params = *sharedParams_;
	const float black = static_cast<float>(params.blackLevel[1] * 255.0);
	RGB<uint64_t> sum{ { 0, 0, 0 } }, greySum{ { 0, 0, 0 } };
	uint64_t count = 0, greyCount = 0;

	for (const camss_stats_bg_region &region : vfeStats_->awb_bg) {
		/* Green of the red lines, green of the blue lines, red, blue */
		const uint64_t n = region.count[2];
		if (!n || !region.count[0] || !region.count[1] || !region.count[3])
			continue;

		const uint64_t r = region.sum[2];
		const uint64_t g = (static_cast<uint64_t>(region.sum[0]) * n / region.count[0] +
				    static_cast<uint64_t>(region.sum[1]) * n / region.count[1]) / 2;
		const uint64_t b = static_cast<uint64_t>(region.sum[3]) * n / region.count[3];
		const float mr = static_cast<float>(r) / n;
		const float mg = static_cast<float>(g) / n;
		const float mb = static_cast<float>(b) / n;

		if (std::max({ mr, mg, mb }) >= kSumSaturation)
			continue;

		sum += RGB<uint64_t>({ r, g, b });
		count += n;

		const float gg = mg - black;
		const float rr = (mr - black) * static_cast<float>(params.gains.r());
		const float bb = (mb - black) * static_cast<float>(params.gains.b());
		if (gg > kGreyMinimum && std::abs(rr - gg) * kGreyTolerance < gg &&
		    std::abs(bb - gg) * kGreyTolerance < gg) {
			greySum += RGB<uint64_t>({ r, g, b });
			greyCount += n;
		}
	}

	stats.sum_ = sum;
	stats.numPixels_ = count;
	stats.greySum_ = greySum;
	stats.greyCount_ = greyCount;

	/* 1024 bins of 10 bits to the 64 bins of the luminance on 8 bits */
	constexpr unsigned int kBinsPerBin = CAMSS_STATS_BHIST_BINS / SwIspStats::kYHistogramSize;
	stats.yHistogram.fill(0);
	for (unsigned int i = 0; i < CAMSS_STATS_BHIST_BINS; i++)
		stats.yHistogram[i / kBinsPerBin] += vfeStats_->bhist[i];

	/*
	 * The sharpness from the focus statistics of the VFE: the outputs of
	 * its horizontal and vertical band-pass filters over the centre half
	 * of the frame, relative to the luminance there. The algorithms divide
	 * the sharpness by the green sum, scale it to keep the ratio.
	 */
	/*
	 * The tintless grid, already through the lens shading gains of the
	 * tables (by the VFE camera). Regions with more than a few saturated
	 * pixels, which the VFE leaves out of the sums, have no mean.
	 */
	stats.tintlessValid = (vfeStats_->flags & CAMSS_STATS_FL_TL_BG) &&
			      !inputSize_.isNull() && vfeStats_->tl_region_width &&
			      vfeStats_->tl_region_height;
	if (stats.tintlessValid) {
		const unsigned int full = vfeStats_->tl_region_width *
					  vfeStats_->tl_region_height / 4;

		for (unsigned int i = 0; i < SwIspStats::kTintlessRegions; i++) {
			const camss_stats_bg_region &region = vfeStats_->tl_bg[i];
			RGB<float> &mean = stats.tintless[i];
			bool complete = true;

			for (unsigned int c = 0; c < 4; c++)
				complete &= region.count[c] && region.count[c] * 50 >= full * 49;
			if (!complete) {
				mean = RGB<float>({ 0.0f, 0.0f, 0.0f });
				continue;
			}

			mean = RGB<float>({
				static_cast<float>(region.sum[2]) / region.count[2] - black,
				(static_cast<float>(region.sum[0]) / region.count[0] +
				 static_cast<float>(region.sum[1]) / region.count[1]) / 2 - black,
				static_cast<float>(region.sum[3]) / region.count[3] - black,
			});
		}

		stats.tintlessStepX = static_cast<float>(vfeStats_->tl_region_width) / inputSize_.width;
		stats.tintlessStepY = static_cast<float>(vfeStats_->tl_region_height) / inputSize_.height;
		stats.tintlessX0 = static_cast<float>(vfeStats_->tl_x) / inputSize_.width +
				   stats.tintlessStepX / 2;
		stats.tintlessY0 = static_cast<float>(vfeStats_->tl_y) / inputSize_.height +
				   stats.tintlessStepY / 2;
	}

	if (vfeStats_->flags & CAMSS_STATS_FL_BAF) {
		uint64_t sharpness = 0, luma = 0;

		for (const camss_stats_baf_region &region : vfeStats_->baf) {
			luma += region.h[0] & CAMSS_STATS_BAF_SUM_MASK;
			sharpness += (region.h[1] & CAMSS_STATS_BAF_SHARP_MASK) +
				     (region.v[1] & CAMSS_STATS_BAF_SHARP_MASK);
		}

		if (luma)
			stats.sharpness_ = static_cast<uint64_t>(static_cast<double>(sharpness) /
								 luma * stats.sum_.g());
	}

	stats.pdafValid = !pdaf_.empty() && pdaf_.size() <= stats.pdaf.size();
	if (stats.pdafValid) {
		stats.pdafSequence = pdafSequence_;
		stats.pdafTileRows = pdafTileRows_;
		stats.pdafTileCols = pdafTileCols_;
		stats.pdafLength = pdafLength_;
		stats.pdafFrameWidth = pdafFrameSize_.width;
		stats.pdafFrameHeight = pdafFrameSize_.height;
		std::copy(pdaf_.begin(), pdaf_.end(), stats.pdaf.begin());
	}
}

void CamssIspOpe::processStats(const uint32_t frame, const uint32_t statsBufferId,
			       const ControlList &sensorControls)
{
	ipa_->processStats(frame, statsBufferId, sensorControls);
}

int CamssIspOpe::start()
{
	/* The statistics of the previous run are stale */
	vfeStatsValid_ = false;

	int ret = ipa_->start();
	if (ret)
		return ret;

	ret = input_->streamOn();
	if (ret < 0) {
		stop();
		return ret;
	}

	ret = output_->streamOn();
	if (ret < 0) {
		stop();
		return ret;
	}

	ret = params_->streamOn();
	if (ret < 0) {
		stop();
		return ret;
	}

	if (opeStats_) {
		ret = opeStats_->streamOn();
		if (ret < 0) {
			stop();
			return ret;
		}
	}

	return 0;
}

void CamssIspOpe::stop()
{
	if (opeStats_) {
		opeStats_->streamOff();
		/* Cancelled buffers come back through opeStatsBufferReady() */
	}
	params_->streamOff();
	output_->streamOff();
	input_->streamOff();
	ipa_->stop();
}

/**
 * \brief Match media devices and create OPE instance if found
 * \param[in] pipe The pipeline handler in use
 * \param[in] sensor Pointer to the CameraSensor instance owned by the pipeline
 * \param[in] frameInfos Pointer to CamssFrames instance owned by the pipeline
 * \param[out] ControlInfoMap to which to add ISP provided controls
 */
std::unique_ptr<CamssIspOpe> CamssIspOpe::match(PipelineHandler *pipe,
						DeviceEnumerator *enumerator,
						const CameraSensor *sensor,
						CamssFrames *frameInfos,
						ControlInfoMap *ispControls)
{
	std::shared_ptr<MediaDevice> opeMediaDev;
	DeviceMatch opeDm("qcom-camss-ope");

	opeDm.add("ope_params");
	opeDm.add("ope_input");
	opeDm.add("ope_proc");
	opeDm.add("ope_disp");
	opeDm.add("ope_disp_output");

	/* The first camera acquires the OPE, the others share it */
	opeMediaDev = sharedMediaDev_.lock();
	if (!opeMediaDev) {
		opeMediaDev = pipe->acquireMediaDevice(enumerator, opeDm);
		sharedMediaDev_ = opeMediaDev;
	}
	if (!opeMediaDev) {
		LOG(Camss, Info) << "No OPE match for " << sensor->entity()->name();
		return nullptr;
	}

	std::unique_ptr<CamssIspOpe> ope =
		std::make_unique<CamssIspOpe>(pipe, std::move(opeMediaDev), sensor,
					      frameInfos, ispControls);

	if (ope->init() != 0)
		return nullptr;

	LOG(Camss, Info) << "Using OPE for " << sensor->entity()->name();

	return ope;
}

} /* namespace libcamera */
