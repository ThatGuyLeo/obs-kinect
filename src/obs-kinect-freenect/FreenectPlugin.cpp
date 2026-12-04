/******************************************************************************
	Copyright (C) 2021 by Jérôme Leclercq <lynix680@gmail.com>

	This program is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 2 of the License, or
	(at your option) any later version.

	This program is distributed in the hope that it will be useful,
	but WITHOUT ANY WARRANTY; without even the implied warranty of
	MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
	GNU General Public License for more details.

	You should have received a copy of the GNU General Public License
	along with this program.  If not, see <http://www.gnu.org/licenses/>.
******************************************************************************/

#include "FreenectPlugin.hpp"
#include "FreenectDevice.hpp"
#include <obs-kinect-core/ThreadName.hpp>
#include <libusb.h>
#include <stdexcept>

void ErrorCallback(freenect_context* /*device*/, freenect_loglevel level, const char* message)
{
	switch (level)
	{
		case FREENECT_LOG_FATAL:   errorlog("freenect fatal error: %s", message); break;
		case FREENECT_LOG_ERROR:   errorlog("freenect error: %s", message); break;
		case FREENECT_LOG_WARNING: warnlog("freenect warning: %s", message); break;
		case FREENECT_LOG_NOTICE:  infolog("freenect notice: %s", message); break;
		case FREENECT_LOG_INFO:    infolog("freenect info: %s", message); break;
		case FREENECT_LOG_DEBUG:   debuglog("freenect debug log: %s", message); break;
		case FREENECT_LOG_SPEW:    debuglog("freenect spew log: %s", message); break;
		case FREENECT_LOG_FLOOD:   debuglog("freenect flood log: %s", message); break;
	}
}

KinectFreenectPlugin::KinectFreenectPlugin() :
m_context(nullptr),
m_contextThreadRunning(true)
{
	if (freenect_init(&m_context, nullptr) != 0)
		throw std::runtime_error("failed to initialize freenect context");

#ifdef DEBUG
	freenect_loglevel logLevel = FREENECT_LOG_DEBUG;
#else
	freenect_loglevel logLevel = FREENECT_LOG_INFO;
#endif

	freenect_set_log_level(m_context, logLevel);
	freenect_set_log_callback(m_context, &ErrorCallback);

	// subdevices are selected for each device opening (see Refresh)
	freenect_select_subdevices(m_context, static_cast<freenect_device_flags>(FREENECT_DEVICE_MOTOR | FREENECT_DEVICE_CAMERA));

	m_contextThread = std::thread([this]()
	{
		os_set_thread_name("KinectPluginFreenectEvents");

		while (m_contextThreadRunning)
		{
			timeval timeout = { 0, 100 * 1000 };
			int res = freenect_process_events_timeout(m_context, &timeout);
			if (res < 0)
			{
				if (res == LIBUSB_ERROR_INTERRUPTED)
					continue; //< Ignore interruption signals

				errorlog("freenect event processing errored (libusb error code: %d)", res);
			}
		}
	});
}

KinectFreenectPlugin::~KinectFreenectPlugin()
{
	m_contextThreadRunning = false;
	m_contextThread.join();

	if (freenect_shutdown(m_context) < 0)
		warnlog("freenect shutdown failed");
}

std::string KinectFreenectPlugin::GetUniqueName() const
{
	return "KinectV1-Freenect";
}

std::vector<std::unique_ptr<KinectDevice>> KinectFreenectPlugin::Refresh() const
{
	std::vector<std::unique_ptr<KinectDevice>> devices;

	freenect_device_attributes* attributes;
	int deviceCount = freenect_list_device_attributes(m_context, &attributes);
	for (int i = 0; i < deviceCount; ++i)
	{
		try
		{
			// Kinect 1414 tilts through its motor subdevice, while Kinect 1473 and Kinect for Windows tilt through their audio subdevice.
			// The audio (and motor) subdevices may not be usable (no libusbK/WinUSB driver, or audio firmware not loaded),
			// so try with them first and fallback to camera only, to keep video working in every case.
			constexpr freenect_device_flags attempts[] = {
				static_cast<freenect_device_flags>(FREENECT_DEVICE_CAMERA | FREENECT_DEVICE_MOTOR | FREENECT_DEVICE_AUDIO),
				static_cast<freenect_device_flags>(FREENECT_DEVICE_CAMERA | FREENECT_DEVICE_MOTOR),
				FREENECT_DEVICE_CAMERA
			};

			freenect_device* device = nullptr;
			freenect_device_flags openedFlags = FREENECT_DEVICE_CAMERA;
			for (freenect_device_flags flags : attempts)
			{
				freenect_select_subdevices(m_context, flags);
				if (freenect_open_device_by_camera_serial(m_context, &device, attributes->camera_serial) == 0)
				{
					openedFlags = flags;
					break;
				}

				device = nullptr;
				infolog("could not open Kinect #%d with subdevices %d, retrying with fewer subdevices", i, int(flags));
			}

			if (device)
			{
				// freenect_update_tilt_state returns 0 when no tilt control is available (e.g. motor subdevice was dropped for non-1414 Kinects)
				bool hasTilt = (openedFlags & FREENECT_DEVICE_AUDIO) || freenect_update_tilt_state(device) > 0;

				devices.emplace_back(std::make_unique<KinectFreenectDevice>(device, attributes->camera_serial, hasTilt));
			}
			else
				warnlog("failed to open Kinect #%d", i);
		}
		catch (const std::exception& e)
		{
			warnlog("failed to open Kinect #%d: %s", i, e.what());
		}

		attributes = attributes->next;
	}

	return devices;
}
