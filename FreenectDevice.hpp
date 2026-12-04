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


#pragma once

#ifndef OBS_KINECT_PLUGIN_KINECTFREENECTDEVICE
#define OBS_KINECT_PLUGIN_KINECTFREENECTDEVICE

#include "FreenectHelper.hpp"
#include <obs-kinect-core/KinectDevice.hpp>
#include <libfreenect/libfreenect.h>
#include <atomic>
#include <cstdint>
#include <vector>

class KinectFreenectDevice final : public KinectDevice
{
	public:
		KinectFreenectDevice(freenect_device* device, const char* serial, bool hasMotor);
		~KinectFreenectDevice();

		obs_properties_t* CreateProperties() const override;

	private:
		enum class AutoLevelMode
		{
			Disabled = 0,
			Enabled = 1,
			EnabledReversed = 2
		};

		enum class LedMode
		{
			Default = 0,
			Off,
			Green,
			Red,
			Yellow,
			BlinkGreen,
			BlinkRedYellow,
			OnAir //< red while streaming or recording, green otherwise
		};

		void HandleBoolParameterUpdate(const std::string& parameterName, bool value) override;
		void HandleIntParameterUpdate(const std::string& parameterName, long long value) override;
		void ThreadFunc(std::condition_variable& cv, std::mutex& m, std::exception_ptr& exceptionPtr) override;

		static bool IsStreamingOrRecording();
		static void SegmentBodies(const std::uint16_t* depthMM, std::uint32_t width, std::uint32_t height, std::uint16_t maxDistance, std::uint8_t* output, std::vector<std::uint16_t>& scratch, std::vector<std::int32_t>& labelScratch);

		freenect_context* m_context;
		freenect_device* m_device;
		bool m_hasMotor;

		// Parameters (written by OBS thread, read by capture thread)
		std::atomic<long long> m_tiltAngle;
		std::atomic<long long> m_exposureTime;
		std::atomic<long long> m_irBrightness;
		std::atomic<long long> m_ledMode;
		std::atomic<long long> m_autoLevelMode;
		std::atomic<long long> m_bodyMaxDistance;
		std::atomic_bool m_autoExposure;
		std::atomic_bool m_autoWhiteBalance;
		std::atomic_bool m_autoTilt;
		std::atomic_bool m_highRes;
		std::atomic_bool m_mirror;
		std::atomic_bool m_cameraSettingsUpdated;
		std::atomic_bool m_irBrightnessUpdated;
		std::atomic_bool m_ledUpdated;
		std::atomic_bool m_tiltUpdated;
};

#endif
