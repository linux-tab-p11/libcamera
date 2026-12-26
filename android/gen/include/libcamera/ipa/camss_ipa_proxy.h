/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Image Processing Algorithm proxy for camss
 *
 * This file is auto-generated. Do not edit.
 */

#pragma once

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/camss_ipa_interface.h>

#include <libcamera/base/object.h>
#include <libcamera/base/thread.h>

#include "libcamera/internal/control_serializer.h"
#include "libcamera/internal/ipa_proxy.h"
#include "libcamera/internal/ipc_pipe.h"
#include "libcamera/internal/ipc_pipe_unixsocket.h"
#include "libcamera/internal/ipc_unixsocket.h"

namespace libcamera {

namespace ipa {

namespace camss {


class IPAProxyCamssThreaded;
class IPAProxyCamssIsolated;

class IPAProxyCamss : public IPAProxy, public IPACamssInterface, public Object
{
public:
	static constexpr const char *name() { return "camss"; }

	using Threaded = IPAProxyCamssThreaded;
	using Isolated = IPAProxyCamssIsolated;

protected:
	using IPAProxy::IPAProxy;
};

class IPAProxyCamssThreaded : public IPAProxyCamss
{
public:
	IPAProxyCamssThreaded(IPAModule *ipam, const CameraManager &cm);
	~IPAProxyCamssThreaded();


        int32_t init(
        	const IPASettings &settings,
        	const SharedFD &fdStats,
        	const IPACameraSensorInfo &sensorInfo,
        	const ControlInfoMap &sensorControls,
        	ControlInfoMap *ipaControls) override;

        int32_t start() override;

        void stop() override;

        int32_t configure(
        	const IPAConfigInfo &configInfo,
        	ControlInfoMap *ipaControls) override;

        void mapBuffers(
        	const std::vector<libcamera::IPABuffer> &buffers) override;

        void unmapBuffers(
        	const std::vector<uint32_t> &ids) override;

        void queueRequest(
        	const uint32_t frame,
        	const ControlList &sensorControls) override;

        void computeParams(
        	const uint32_t frame,
        	const uint32_t bufferId,
        	const uint32_t vfeBufferId) override;

        void processStats(
        	const uint32_t frame,
        	const uint32_t bufferId,
        	const ControlList &sensorControls) override;


private:

        void metadataReadyHandler(
        	const uint32_t frame,
        	const ControlList &metadata);

        void paramsComputedHandler(
        	const uint32_t frame,
        	const uint32_t bytesused,
        	const uint32_t vfeBytesused);

        void setSensorControlsHandler(
        	const ControlList &sensorControls);

        void setLensControlsHandler(
        	const ControlList &lensControls);


	/* Helper class to invoke async functions in another thread. */
	class ThreadProxy : public Object
	{
	public:
		ThreadProxy()
			: ipa_(nullptr)
		{
		}

		void setIPA(IPACamssInterface *ipa)
		{
			ipa_ = ipa;
		}

		void stop()
		{
			ipa_->stop();
		}

		int32_t start()
		{
			return ipa_->start();
		}
		void queueRequest(
                	const uint32_t frame,
                	const ControlList &sensorControls)
		{
			ipa_->queueRequest(frame, sensorControls);
		}
		void computeParams(
                	const uint32_t frame,
                	const uint32_t bufferId,
                	const uint32_t vfeBufferId)
		{
			ipa_->computeParams(frame, bufferId, vfeBufferId);
		}
		void processStats(
                	const uint32_t frame,
                	const uint32_t bufferId,
                	const ControlList &sensorControls)
		{
			ipa_->processStats(frame, bufferId, sensorControls);
		}

	private:
		IPACamssInterface *ipa_;
	};

	Thread thread_;
	ThreadProxy proxy_;
	std::unique_ptr<IPACamssInterface> ipa_;
};

class IPAProxyCamssIsolated : public IPAProxyCamss
{
public:
	IPAProxyCamssIsolated(IPAModule *ipam, const CameraManager &cm);
	~IPAProxyCamssIsolated();


        int32_t init(
        	const IPASettings &settings,
        	const SharedFD &fdStats,
        	const IPACameraSensorInfo &sensorInfo,
        	const ControlInfoMap &sensorControls,
        	ControlInfoMap *ipaControls) override;

        int32_t start() override;

        void stop() override;

        int32_t configure(
        	const IPAConfigInfo &configInfo,
        	ControlInfoMap *ipaControls) override;

        void mapBuffers(
        	const std::vector<libcamera::IPABuffer> &buffers) override;

        void unmapBuffers(
        	const std::vector<uint32_t> &ids) override;

        void queueRequest(
        	const uint32_t frame,
        	const ControlList &sensorControls) override;

        void computeParams(
        	const uint32_t frame,
        	const uint32_t bufferId,
        	const uint32_t vfeBufferId) override;

        void processStats(
        	const uint32_t frame,
        	const uint32_t bufferId,
        	const ControlList &sensorControls) override;


private:
	void recvMessage(const IPCMessage &data);


	void metadataReadyHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);

	void paramsComputedHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);

	void setSensorControlsHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);

	void setLensControlsHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);


	std::unique_ptr<IPCPipeUnixSocket> ipc_;

	ControlSerializer controlSerializer_;


	uint32_t seq_;
};

} /* namespace camss */

} /* namespace ipa */

} /* namespace libcamera */