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

#include "FreenectDevice.hpp"
#include <obs-kinect-core/ThreadName.hpp>
#include <libfreenect/libfreenect_registration.h>
#include <algorithm>
#include <cstring>
#include <mutex>
#include <sstream>

KinectFreenectDevice::KinectFreenectDevice(freenect_device* device, const char* serial, bool hasTilt) :
m_device(device),
m_tiltAngle(0),
m_tiltUpdated(false),
m_hasTilt(hasTilt)
{
	SetSupportedSources(Source_Color | Source_Depth | Source_ColorMappedDepth | Source_Infrared);
	SetUniqueName("Kinect " + std::string(serial));

	if (m_hasTilt)
	{
		// Same combinator as the Kinect SDK 1.x backend: the last non-zero value wins
		RegisterIntParameter("freenect_camera_elevation", 0, [](long long a, long long b)
		{
			if (b == 0)
				return a;

			return b;
		});
	}

	infolog("Kinect %s opened (tilt motor control %s)", serial, (m_hasTilt) ? "available" : "unavailable");
}

KinectFreenectDevice::~KinectFreenectDevice()
{
	StopCapture(); //< Ensure thread has joined before closing the device

	freenect_close_device(m_device);
}

obs_properties_t* KinectFreenectDevice::CreateProperties() const
{
	if (!m_hasTilt)
		return nullptr;

	obs_properties_t* props = obs_properties_create();

	// Kinect SDK 1.x limits (NUI_CAMERA_ELEVATION_MINIMUM/MAXIMUM), libfreenect accepts up to 31 but the motor doesn't physically go that far
	obs_property_t* p = obs_properties_add_int_slider(props, "freenect_camera_elevation", Translate("ObsKinectV1.CameraElevation"), -27, 27, 1);
	obs_property_int_set_suffix(p, "\xC2\xB0");

	return props;
}

void KinectFreenectDevice::HandleIntParameterUpdate(const std::string& parameterName, long long value)
{
	if (parameterName == "freenect_camera_elevation")
	{
		m_tiltAngle.store(value, std::memory_order_relaxed);
		m_tiltUpdated.store(true, std::memory_order_release);
	}
	else
		errorlog("unhandled parameter %s", parameterName.c_str());
}

void KinectFreenectDevice::ThreadFunc(std::condition_variable& cv, std::mutex& m, std::exception_ptr& error)
{
	os_set_thread_name("KinectDeviceFreenect");

	struct FreenectUserdata
	{
		std::mutex depthMutex;
		std::mutex videoMutex;
		std::uint32_t depthTimestamp = 0;
		std::uint32_t videoTimestamp = 0;
		std::vector<std::uint16_t> depthBackBuffer;
		std::vector<std::uint16_t> depthFrontBuffer;
		std::vector<std::uint8_t> videoBackBuffer;
		std::vector<std::uint8_t> videoFrontBuffer;
	};

	FreenectUserdata ud;

	freenect_frame_mode colorMode;
	freenect_frame_mode irMode;
	freenect_frame_mode currentVideoMode;
	freenect_frame_mode currentDepthMode;

	try
	{
		colorMode = freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_VIDEO_RGB);
		if (!colorMode.is_valid)
			throw std::runtime_error("failed to find a valid color mode");

		irMode = freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_VIDEO_IR_10BIT);
		if (!irMode.is_valid)
			throw std::runtime_error("failed to find a valid infrared mode");

		if (freenect_set_video_mode(m_device, colorMode) < 0)
			throw std::runtime_error("failed to set video mode");

		currentVideoMode = colorMode;

		currentDepthMode = freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_DEPTH_11BIT_PACKED);
		if (!currentDepthMode.is_valid)
			throw std::runtime_error("failed to find a valid depth mode");

		if (freenect_set_depth_mode(m_device, currentDepthMode) < 0)
			throw std::runtime_error("failed to set depth mode");
	}
	catch (const std::exception&)
	{
		error = std::current_exception();
	}

	{
		std::unique_lock<std::mutex> lk(m);
		cv.notify_all();
	} // m & cv no longer exists from here

	if (error)
		return;

	// Buffers, userdata and callbacks must all be in place *before* streams are started,
	// otherwise the first callbacks can run with a stale userdata pointer (left over from a previous capture) and crash
	ud.depthBackBuffer.resize(currentDepthMode.bytes);
	ud.depthFrontBuffer.resize(currentDepthMode.bytes);
	ud.videoBackBuffer.resize(currentVideoMode.bytes);
	ud.videoFrontBuffer.resize(currentVideoMode.bytes);

	freenect_set_user(m_device, &ud);

	freenect_set_depth_buffer(m_device, ud.depthBackBuffer.data());
	freenect_set_depth_callback(m_device, [](freenect_device* device, void* /*depth*/, uint32_t timestamp)
	{
		FreenectUserdata* userdata = static_cast<FreenectUserdata*>(freenect_get_user(device));
		if (!userdata)
			return;

		std::scoped_lock lock(userdata->depthMutex);
		userdata->depthTimestamp = timestamp;

		std::swap(userdata->depthBackBuffer, userdata->depthFrontBuffer);
		freenect_set_depth_buffer(device, userdata->depthBackBuffer.data());
	});

	freenect_set_video_buffer(m_device, ud.videoBackBuffer.data());
	freenect_set_video_callback(m_device, [](freenect_device* device, void* /*video*/, uint32_t timestamp)
	{
		FreenectUserdata* userdata = static_cast<FreenectUserdata*>(freenect_get_user(device));
		if (!userdata)
			return;

		std::scoped_lock lock(userdata->videoMutex);
		userdata->videoTimestamp = timestamp;

		std::swap(userdata->videoBackBuffer, userdata->videoFrontBuffer);
		freenect_set_video_buffer(device, userdata->videoBackBuffer.data());
	});

	if (freenect_start_video(m_device) != 0)
		errorlog("failed to start video");

	if (freenect_start_depth(m_device) != 0)
		errorlog("failed to start depth");

	// Kinect v1 cannot output color and infrared at the same time, switch the video stream when needed
	auto SwitchVideoMode = [&](const freenect_frame_mode& newMode)
	{
		if (freenect_stop_video(m_device) != 0)
			errorlog("failed to stop video");

		{
			std::scoped_lock lock(ud.videoMutex);

			if (freenect_set_video_mode(m_device, newMode) < 0)
				errorlog("failed to set video mode");
			else
				currentVideoMode = newMode;

			ud.videoBackBuffer.assign(currentVideoMode.bytes, 0);
			ud.videoFrontBuffer.assign(currentVideoMode.bytes, 0);
			freenect_set_video_buffer(m_device, ud.videoBackBuffer.data());
		}

		if (freenect_start_video(m_device) != 0)
			errorlog("failed to start video");
	};

	bool infraredMode = false;

	while (IsRunning())
	{
		if (m_hasTilt && m_tiltUpdated.exchange(false, std::memory_order_acquire))
		{
			long long angle = m_tiltAngle.load(std::memory_order_relaxed);
			infolog("setting elevation angle to %d", int(angle));
			if (freenect_set_tilt_degs(m_device, double(angle)) < 0)
				warnlog("failed to change Kinect elevation");
		}

		if (auto sourceFlagUpdate = GetSourceFlagsUpdate())
		{
			SourceFlags enabledSources = sourceFlagUpdate.value();

			// Infrared is only used when color isn't needed (color takes priority, as the hardware can't do both)
			bool wantInfrared = (enabledSources & Source_Infrared) && !(enabledSources & Source_Color);
			if (wantInfrared != infraredMode)
			{
				infolog("switching video stream to %s", (wantInfrared) ? "infrared" : "color");
				SwitchVideoMode((wantInfrared) ? irMode : colorMode);
				infraredMode = wantInfrared;
			}
		}

		KinectFramePtr framePtr = std::make_shared<KinectFrame>();

		// Video (color or infrared)
		{
			std::scoped_lock lock(ud.videoMutex);

			const std::uint8_t* frameMem = ud.videoFrontBuffer.data();
			if (frameMem && ud.videoFrontBuffer.size() >= static_cast<std::size_t>(currentVideoMode.bytes))
			{
				if (infraredMode)
				{
					InfraredFrameData& frameData = framePtr->infraredFrame.emplace();
					frameData.width = currentVideoMode.width;
					frameData.height = currentVideoMode.height;

					// 10 bits infrared to R16 (same scale as Kinect SDK 1.x, where data is in the 10 most significant bits)
					std::size_t pixelCount = std::size_t(frameData.width) * frameData.height;
					frameData.memory.resize(pixelCount * 2);

					const std::uint16_t* irPtr = reinterpret_cast<const std::uint16_t*>(frameMem);
					std::uint16_t* outPtr = reinterpret_cast<std::uint16_t*>(frameData.memory.data());
					for (std::size_t i = 0; i < pixelCount; ++i)
						outPtr[i] = static_cast<std::uint16_t>(std::min<std::uint16_t>(irPtr[i], 1023) << 6);

					frameData.ptr.reset(outPtr);
					frameData.pitch = static_cast<std::uint32_t>(frameData.width * 2);
				}
				else
				{
					ColorFrameData& frameData = framePtr->colorFrame.emplace();
					frameData.width = currentVideoMode.width;
					frameData.height = currentVideoMode.height;

					// Convert to RGBA
					std::size_t memSize = std::size_t(frameData.width) * frameData.height * 4;
					frameData.memory.resize(memSize);
					std::uint8_t* memPtr = frameData.memory.data();

					for (std::size_t y = 0; y < frameData.height; ++y)
					{
						for (std::size_t x = 0; x < frameData.width; ++x)
						{
							*memPtr++ = frameMem[0];
							*memPtr++ = frameMem[1];
							*memPtr++ = frameMem[2];
							*memPtr++ = 0xFF;

							frameMem += 3;
						}
					}

					frameData.ptr.reset(frameData.memory.data());
					frameData.pitch = static_cast<std::uint32_t>(frameData.width * 4);
					frameData.format = GS_RGBA;
				}
			}
		}

		// Depth (and color mapped depth)
		{
			std::scoped_lock lock(ud.depthMutex);

			std::uint16_t* frameMem = ud.depthFrontBuffer.data();
			if (frameMem)
			{
				// Depth
				{
					DepthFrameData& frameData = framePtr->depthFrame.emplace();
					frameData.width = currentDepthMode.width;
					frameData.height = currentDepthMode.height;

					// Copy it to buffer memory
					std::size_t memSize = std::size_t(frameData.width) * frameData.height * 2;
					frameData.memory.resize(memSize);
					freenect_convert_packed_to_16bit(reinterpret_cast<std::uint8_t*>(frameMem), reinterpret_cast<std::uint16_t*>(frameData.memory.data()), 11, frameData.width*frameData.height);

					frameData.ptr.reset(reinterpret_cast<std::uint16_t*>(frameData.memory.data()));
					frameData.pitch = static_cast<std::uint32_t>(frameData.width * 2);
				}

				// Color-mapped depth
				{
					DepthFrameData& frameData = framePtr->colorMappedDepthFrame.emplace();
					frameData.width = currentDepthMode.width;
					frameData.height = currentDepthMode.height;

					// Convert to R16
					std::size_t memSize = std::size_t(frameData.width) * frameData.height * 2;
					frameData.memory.resize(memSize);
					freenect_map_depth_to_rgb(m_device, reinterpret_cast<std::uint8_t*>(frameMem), reinterpret_cast<std::uint16_t*>(frameData.memory.data()));

					frameData.ptr.reset(reinterpret_cast<std::uint16_t*>(frameData.memory.data()));
					frameData.pitch = static_cast<std::uint32_t>(frameData.width * 2);
				}
			}
		}

		UpdateFrame(std::move(framePtr));
		os_sleep_ms(1000 / 30);
	}

	if (freenect_stop_depth(m_device) != 0)
		errorlog("failed to stop depth");

	if (freenect_stop_video(m_device) != 0)
		errorlog("failed to stop video");

	// Make sure no late callback can reach our (about to be destroyed) userdata
	freenect_set_depth_callback(m_device, nullptr);
	freenect_set_video_callback(m_device, nullptr);
	freenect_set_user(m_device, nullptr);

	infolog("exiting thread");
}
