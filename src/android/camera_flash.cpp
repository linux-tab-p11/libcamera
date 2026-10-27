/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Flash LED of a camera, through the LED class of the kernel
 */

#include "camera_flash.h"

#include <fstream>
#include <memory>

#include <libcamera/base/log.h>

using namespace libcamera;

LOG_DECLARE_CATEGORY(HAL)

/**
 * \class CameraFlash
 * \brief The flash LED of a camera, used as a torch
 *
 * The LED is a device of the kernel LED class, named in the HAL configuration
 * file (for instance "white:flash"). The HAL drives it at its maximum torch
 * brightness: for the torch, and around still captures (the AE settles with
 * the LED on during the precapture sequence, and the capture keeps it on), so
 * the exposure doesn't depend on the timing of a strobe.
 */

std::unique_ptr<CameraFlash> CameraFlash::create(const std::string &led)
{
	std::string path = "/sys/class/leds/" + led;
	std::ifstream max(path + "/max_brightness");
	unsigned int brightness = 0;

	if (!(max >> brightness) || !brightness) {
		LOG(HAL, Error) << "Flash LED '" << led << "' not usable";
		return nullptr;
	}

	std::unique_ptr<CameraFlash> flash(new CameraFlash(path, brightness));
	flash->set(false);

	return flash;
}

CameraFlash::CameraFlash(const std::string &path, unsigned int brightness)
	: path_(path), brightness_(brightness), on_(false)
{
}

bool CameraFlash::on() const
{
	MutexLocker locker(mutex_);
	return on_;
}

int CameraFlash::set(bool on)
{
	MutexLocker locker(mutex_);

	std::ofstream file(path_ + "/brightness");
	file << (on ? brightness_ : 0) << std::endl;
	if (!file) {
		LOG(HAL, Error) << "Failed to switch the flash LED " << (on ? "on" : "off");
		return -EIO;
	}

	on_ = on;
	return 0;
}
