/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Google Inc.
 *
 * Image Processing Algorithm proxy for softisp
 *
 * This file is auto-generated. Do not edit.
 */

#pragma once

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/softisp_ipa_interface.h>

#include <libcamera/base/object.h>
#include <libcamera/base/thread.h>

#include "libcamera/internal/control_serializer.h"
#include "libcamera/internal/ipa_proxy.h"
#include "libcamera/internal/ipc_pipe.h"
#include "libcamera/internal/ipc_pipe_unixsocket.h"
#include "libcamera/internal/ipc_unixsocket.h"

namespace libcamera {

namespace ipa {

namespace softisp {


class IPAProxySoftIspThreaded;
class IPAProxySoftIspIsolated;

class IPAProxySoftIsp : public IPAProxy, public IPASoftIspInterface, public Object
{
public:
	static constexpr const char *name() { return "softisp"; }

	using Threaded = IPAProxySoftIspThreaded;
	using Isolated = IPAProxySoftIspIsolated;

protected:
	using IPAProxy::IPAProxy;
};

class IPAProxySoftIspThreaded : public IPAProxySoftIsp
{
public:
	IPAProxySoftIspThreaded(IPAModule *ipam, const CameraManager &cm);
	~IPAProxySoftIspThreaded();


        int32_t init(
        	const IPASettings &settings,
        	const SharedFD &fdStats,
        	const SharedFD &fdParams,
        	const IPACameraSensorInfo &sensorInfo,
        	const ControlInfoMap &sensorControls,
        	ControlInfoMap *ipaControls,
        	bool *ccmEnabled,
        	bool *lscEnabled) override;

        int32_t start() override;

        void stop() override;

        int32_t configure(
        	const IPAConfigInfo &configInfo,
        	ControlInfoMap *ipaControls) override;

        void queueRequest(
        	const uint32_t frame,
        	const ControlList &sensorControls) override;

        void computeParams(
        	const uint32_t frame) override;

        void processStats(
        	const uint32_t frame,
        	const uint32_t bufferId,
        	const ControlList &sensorControls) override;


private:

        void setSensorControlsHandler(
        	const ControlList &sensorControls);

        void paramsComputedHandler(
        	const uint32_t frame);

        void setLensControlsHandler(
        	const ControlList &lensControls);

        void metadataReadyHandler(
        	const uint32_t frame,
        	const ControlList &metadata);


	/* Helper class to invoke async functions in another thread. */
	class ThreadProxy : public Object
	{
	public:
		ThreadProxy()
			: ipa_(nullptr)
		{
		}

		void setIPA(IPASoftIspInterface *ipa)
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
                	const uint32_t frame)
		{
			ipa_->computeParams(frame);
		}
		void processStats(
                	const uint32_t frame,
                	const uint32_t bufferId,
                	const ControlList &sensorControls)
		{
			ipa_->processStats(frame, bufferId, sensorControls);
		}

	private:
		IPASoftIspInterface *ipa_;
	};

	Thread thread_;
	ThreadProxy proxy_;
	std::unique_ptr<IPASoftIspInterface> ipa_;
};

class IPAProxySoftIspIsolated : public IPAProxySoftIsp
{
public:
	IPAProxySoftIspIsolated(IPAModule *ipam, const CameraManager &cm);
	~IPAProxySoftIspIsolated();


        int32_t init(
        	const IPASettings &settings,
        	const SharedFD &fdStats,
        	const SharedFD &fdParams,
        	const IPACameraSensorInfo &sensorInfo,
        	const ControlInfoMap &sensorControls,
        	ControlInfoMap *ipaControls,
        	bool *ccmEnabled,
        	bool *lscEnabled) override;

        int32_t start() override;

        void stop() override;

        int32_t configure(
        	const IPAConfigInfo &configInfo,
        	ControlInfoMap *ipaControls) override;

        void queueRequest(
        	const uint32_t frame,
        	const ControlList &sensorControls) override;

        void computeParams(
        	const uint32_t frame) override;

        void processStats(
        	const uint32_t frame,
        	const uint32_t bufferId,
        	const ControlList &sensorControls) override;


private:
	void recvMessage(const IPCMessage &data);


	void setSensorControlsHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);

	void paramsComputedHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);

	void setLensControlsHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);

	void metadataReadyHandler(
		std::vector<uint8_t>::const_iterator data,
		size_t dataSize,
		const std::vector<SharedFD> &fds);


	std::unique_ptr<IPCPipeUnixSocket> ipc_;

	ControlSerializer controlSerializer_;


	uint32_t seq_;
};

} /* namespace softisp */

} /* namespace ipa */

} /* namespace libcamera */