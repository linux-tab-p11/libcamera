/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Flash LED of a camera, through the LED class of the kernel
 */

#pragma once

#include <memory>
#include <string>

#include <libcamera/base/mutex.h>

class CameraFlash
{
public:
	static std::unique_ptr<CameraFlash> create(const std::string &led);

	bool on() const;
	int set(bool on);

private:
	CameraFlash(const std::string &path, unsigned int brightness);

	std::string path_;
	unsigned int brightness_;

	mutable libcamera::Mutex mutex_;
	bool on_ LIBCAMERA_TSA_GUARDED_BY(mutex_);
};
