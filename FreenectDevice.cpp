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
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <sstream>

namespace
{
	constexpr long long ElevationMin = -27; //< Kinect SDK 1.x limits (libfreenect accepts up to 31 but the motor doesn't physically go that far)
	constexpr long long ElevationMax = 27;
	constexpr long long DefaultExposureTime = 33333; //< microseconds
	constexpr long long DefaultBodyMaxDistance = 3000; //< millimeters
	constexpr std::uint8_t NoBody = 255;
	constexpr double DepthVerticalFov = 43.0; //< degrees
	constexpr double Pi = 3.14159265358979323846;

	// "last non-default value wins", same idea as the Kinect SDK 1.x backend elevation parameter
	std::function<long long(long long, long long)> LastNonDefault(long long defaultValue)
	{
		return [defaultValue](long long a, long long b)
		{
			if (b == defaultValue)
				return a;

			return b;
		};
	}

	// Mirroring + rotation (cropped to fill the frame), applied identically on every frame type so they stay aligned
	struct ImageTransform
	{
		bool mirror = false;
		double angle = 0.0; //< radians

		bool IsIdentity() const
		{
			return !mirror && angle == 0.0;
		}
	};

	template<typename T>
	void ApplyTransform(FrameData& frame, const ImageTransform& transform, std::vector<std::uint8_t>& scratch)
	{
		if (transform.IsIdentity())
			return;

		const std::uint32_t width = frame.width;
		const std::uint32_t height = frame.height;
		const std::size_t pixelCount = std::size_t(width) * height;
		if (frame.memory.size() < pixelCount * sizeof(T))
			return;

		scratch.assign(frame.memory.begin(), frame.memory.begin() + pixelCount * sizeof(T));
		const T* src = reinterpret_cast<const T*>(scratch.data());
		T* dst = reinterpret_cast<T*>(frame.memory.data());

		if (transform.angle == 0.0)
		{
			// Mirror only
			for (std::uint32_t y = 0; y < height; ++y)
			{
				const T* srcRow = &src[std::size_t(y) * width];
				T* dstRow = &dst[std::size_t(y) * width];
				for (std::uint32_t x = 0; x < width; ++x)
					dstRow[x] = srcRow[width - 1 - x];
			}

			return;
		}

		const double c = std::cos(transform.angle);
		const double s = std::sin(transform.angle);
		const double aspect = double(std::max(width, height)) / double(std::min(width, height));
		const double zoom = std::abs(c) + aspect * std::abs(s); //< zoom in so no empty corners appear

		const double cx = (width - 1) * 0.5;
		const double cy = (height - 1) * 0.5;

		for (std::uint32_t y = 0; y < height; ++y)
		{
			double dy = (y - cy) / zoom;
			for (std::uint32_t x = 0; x < width; ++x)
			{
				double dx = (x - cx) / zoom;
				if (transform.mirror)
					dx = -dx;

				long sx = std::lround(dx * c + dy * s + cx);
				long sy = std::lround(-dx * s + dy * c + cy);

				T& out = dst[std::size_t(y) * width + x];
				if (sx < 0 || sy < 0 || sx >= long(width) || sy >= long(height))
					out = T{};
				else
					out = src[std::size_t(sy) * width + std::size_t(sx)];
			}
		}
	}

	freenect_led_options ToFreenectLed(long long mode, bool onAir)
	{
		switch (mode)
		{
			case 1: return LED_OFF;
			case 2: return LED_GREEN;
			case 3: return LED_RED;
			case 4: return LED_YELLOW;
			case 5: return LED_BLINK_GREEN;
			case 6: return LED_BLINK_RED_YELLOW;
			case 7: return (onAir) ? LED_RED : LED_GREEN;
			default: return LED_GREEN;
		}
	}

	// Returns the first row (from the top) containing body #0, or -1
	int FindBodyTopRow(const std::uint8_t* body, std::uint32_t width, std::uint32_t height)
	{
		constexpr std::uint32_t MinPixels = 8;
		for (std::uint32_t y = 0; y < height; ++y)
		{
			std::uint32_t count = 0;
			const std::uint8_t* row = &body[std::size_t(y) * width];
			for (std::uint32_t x = 0; x < width; ++x)
			{
				if (row[x] == 0 && ++count >= MinPixels)
					return int(y);
			}
		}

		return -1;
	}
}

KinectFreenectDevice::KinectFreenectDevice(freenect_device* device, const char* serial, bool hasMotor) :
m_device(device),
m_hasMotor(hasMotor),
m_tiltAngle(0),
m_exposureTime(DefaultExposureTime),
m_irBrightness(0),
m_ledMode(static_cast<long long>(LedMode::Default)),
m_autoLevelMode(static_cast<long long>(AutoLevelMode::Disabled)),
m_bodyMaxDistance(DefaultBodyMaxDistance),
m_autoExposure(true),
m_autoWhiteBalance(true),
m_autoTilt(false),
m_highRes(false),
m_mirror(false),
m_cameraSettingsUpdated(false),
m_irBrightnessUpdated(false),
m_ledUpdated(false),
m_tiltUpdated(false)
{
	SetSupportedSources(Source_Color | Source_Depth | Source_ColorMappedDepth | Source_Infrared | Source_Body | Source_ColorMappedBody);
	SetUniqueName("Kinect " + std::string(serial));

	RegisterBoolParameter("freenect_auto_exposure", true, [](bool a, bool b) { return a && b; });
	RegisterBoolParameter("freenect_auto_white_balance", true, [](bool a, bool b) { return a && b; });
	RegisterIntParameter("freenect_exposure_time", DefaultExposureTime, LastNonDefault(DefaultExposureTime));
	RegisterBoolParameter("freenect_high_res", false, [](bool a, bool b) { return a || b; });
	RegisterBoolParameter("freenect_mirror", false, [](bool a, bool b) { return a || b; });
	RegisterIntParameter("freenect_ir_brightness", 0, LastNonDefault(0));
	RegisterIntParameter("freenect_body_max_distance", DefaultBodyMaxDistance, LastNonDefault(DefaultBodyMaxDistance));

	if (m_hasMotor)
	{
		RegisterIntParameter("freenect_camera_elevation", 0, LastNonDefault(0));
		RegisterBoolParameter("freenect_auto_tilt", false, [](bool a, bool b) { return a || b; });
		RegisterIntParameter("freenect_auto_level", 0, LastNonDefault(0));
		RegisterIntParameter("freenect_led", 0, LastNonDefault(0));
	}

	infolog("Kinect %s opened (tilt motor, LED and accelerometer %s)", serial, (m_hasMotor) ? "available" : "unavailable");
}

KinectFreenectDevice::~KinectFreenectDevice()
{
	StopCapture(); //< Ensure thread has joined before closing the device

	freenect_close_device(m_device);
}

obs_properties_t* KinectFreenectDevice::CreateProperties() const
{
	obs_properties_t* props = obs_properties_create();
	obs_property_t* p;

	// Camera
	obs_properties_add_bool(props, "freenect_auto_exposure", Translate("ObsKinect.AutoExposure"));

	p = obs_properties_add_int_slider(props, "freenect_exposure_time", Translate("ObsKinect.ExposureTime"), 1000, 66000, 100);
	obs_property_int_set_suffix(p, " \xC2\xB5s");
	obs_property_set_long_description(p, Translate("ObsKinectFreenect.ExposureTimeDesc"));

	obs_properties_add_bool(props, "freenect_auto_white_balance", Translate("ObsKinect.AutoWhiteBalance"));

	p = obs_properties_add_bool(props, "freenect_high_res", Translate("ObsKinectFreenect.HighRes"));
	obs_property_set_long_description(p, Translate("ObsKinectFreenect.HighResDesc"));

	p = obs_properties_add_bool(props, "freenect_mirror", Translate("ObsKinectFreenect.Mirror"));
	obs_property_set_long_description(p, Translate("ObsKinectFreenect.MirrorDesc"));

	p = obs_properties_add_int_slider(props, "freenect_ir_brightness", Translate("ObsKinectFreenect.IRBrightness"), 0, 50, 1);
	obs_property_set_long_description(p, Translate("ObsKinectFreenect.IRBrightnessDesc"));

	p = obs_properties_add_int_slider(props, "freenect_body_max_distance", Translate("ObsKinectFreenect.BodyMaxDistance"), 1000, 4500, 100);
	obs_property_int_set_suffix(p, " mm");
	obs_property_set_long_description(p, Translate("ObsKinectFreenect.BodyMaxDistanceDesc"));

	// Motor/LED/accelerometer
	if (m_hasMotor)
	{
		p = obs_properties_add_int_slider(props, "freenect_camera_elevation", Translate("ObsKinectV1.CameraElevation"), ElevationMin, ElevationMax, 1);
		obs_property_int_set_suffix(p, "\xC2\xB0");

		p = obs_properties_add_bool(props, "freenect_auto_tilt", Translate("ObsKinectFreenect.AutoTilt"));
		obs_property_set_long_description(p, Translate("ObsKinectFreenect.AutoTiltDesc"));

		p = obs_properties_add_list(props, "freenect_auto_level", Translate("ObsKinectFreenect.AutoLevel"), OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT);
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.AutoLevel_Disabled"), static_cast<long long>(AutoLevelMode::Disabled));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.AutoLevel_Enabled"), static_cast<long long>(AutoLevelMode::Enabled));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.AutoLevel_EnabledReversed"), static_cast<long long>(AutoLevelMode::EnabledReversed));
		obs_property_set_long_description(p, Translate("ObsKinectFreenect.AutoLevelDesc"));

		p = obs_properties_add_list(props, "freenect_led", Translate("ObsKinectFreenect.Led"), OBS_COMBO_TYPE_LIST, OBS_COMBO_FORMAT_INT);
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.Led_Default"), static_cast<long long>(LedMode::Default));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.Led_Off"), static_cast<long long>(LedMode::Off));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.Led_Green"), static_cast<long long>(LedMode::Green));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.Led_Red"), static_cast<long long>(LedMode::Red));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.Led_Yellow"), static_cast<long long>(LedMode::Yellow));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.Led_BlinkGreen"), static_cast<long long>(LedMode::BlinkGreen));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.Led_BlinkRedYellow"), static_cast<long long>(LedMode::BlinkRedYellow));
		obs_property_list_add_int(p, Translate("ObsKinectFreenect.Led_OnAir"), static_cast<long long>(LedMode::OnAir));
	}

	return props;
}

void KinectFreenectDevice::HandleBoolParameterUpdate(const std::string& parameterName, bool value)
{
	if (parameterName == "freenect_auto_exposure")
	{
		m_autoExposure.store(value, std::memory_order_relaxed);
		m_cameraSettingsUpdated.store(true, std::memory_order_release);
	}
	else if (parameterName == "freenect_auto_white_balance")
	{
		m_autoWhiteBalance.store(value, std::memory_order_relaxed);
		m_cameraSettingsUpdated.store(true, std::memory_order_release);
	}
	else if (parameterName == "freenect_high_res")
		m_highRes.store(value, std::memory_order_release);
	else if (parameterName == "freenect_mirror")
		m_mirror.store(value, std::memory_order_release);
	else if (parameterName == "freenect_auto_tilt")
		m_autoTilt.store(value, std::memory_order_release);
	else
		errorlog("unhandled parameter %s", parameterName.c_str());
}

void KinectFreenectDevice::HandleIntParameterUpdate(const std::string& parameterName, long long value)
{
	if (parameterName == "freenect_camera_elevation")
	{
		m_tiltAngle.store(value, std::memory_order_relaxed);
		m_tiltUpdated.store(true, std::memory_order_release);
	}
	else if (parameterName == "freenect_exposure_time")
	{
		m_exposureTime.store(value, std::memory_order_relaxed);
		m_cameraSettingsUpdated.store(true, std::memory_order_release);
	}
	else if (parameterName == "freenect_ir_brightness")
	{
		m_irBrightness.store(value, std::memory_order_relaxed);
		m_irBrightnessUpdated.store(true, std::memory_order_release);
	}
	else if (parameterName == "freenect_led")
	{
		m_ledMode.store(value, std::memory_order_relaxed);
		m_ledUpdated.store(true, std::memory_order_release);
	}
	else if (parameterName == "freenect_auto_level")
		m_autoLevelMode.store(value, std::memory_order_release);
	else if (parameterName == "freenect_body_max_distance")
		m_bodyMaxDistance.store(value, std::memory_order_release);
	else
		errorlog("unhandled parameter %s", parameterName.c_str());
}

bool KinectFreenectDevice::IsStreamingOrRecording()
{
	bool active = false;
	obs_enum_outputs([](void* param, obs_output_t* output) -> bool
	{
		if (!obs_output_active(output))
			return true;

		const char* id = obs_output_get_id(output);
		if (id && (std::strcmp(id, "virtualcam_output") == 0 || std::strcmp(id, "replay_buffer") == 0))
			return true;

		*static_cast<bool*>(param) = true;
		return false;
	}, &active);

	return active;
}

// Experimental "body" detection for Kinect v1 without the Kinect SDK: finds the closest large connected objects in the depth map
// (which are most likely people) and labels them as bodies 0, 1, 2... (255 meaning no body), like a Kinect SDK body index frame
void KinectFreenectDevice::SegmentBodies(const std::uint16_t* depthMM, std::uint32_t width, std::uint32_t height, std::uint16_t maxDistance, std::uint8_t* output, std::vector<std::uint16_t>& scratch, std::vector<std::int32_t>& labelScratch)
{
	constexpr std::uint32_t Step = 4; //< work on a downscaled grid for speed
	constexpr std::size_t MaxBodies = 6;
	constexpr int BodyDepthBand = 600; //< pixels further than this from the body average depth are discarded (helps with floor/desk leaks)

	const std::uint32_t gridWidth = width / Step;
	const std::uint32_t gridHeight = height / Step;
	const std::size_t gridSize = std::size_t(gridWidth) * gridHeight;

	std::memset(output, NoBody, std::size_t(width) * height);
	if (gridSize == 0)
		return;

	// Downsample (average of valid depth values of each block, reduces noise)
	scratch.assign(gridSize, 0);
	for (std::uint32_t gy = 0; gy < gridHeight; ++gy)
	{
		for (std::uint32_t gx = 0; gx < gridWidth; ++gx)
		{
			std::uint32_t sum = 0;
			std::uint32_t count = 0;
			for (std::uint32_t y = gy * Step; y < (gy + 1) * Step; ++y)
			{
				for (std::uint32_t x = gx * Step; x < (gx + 1) * Step; ++x)
				{
					std::uint16_t d = depthMM[std::size_t(y) * width + x];
					if (d != 0)
					{
						sum += d;
						count++;
					}
				}
			}

			// Ignore mostly empty blocks (edges, shadows)
			std::uint16_t value = (count >= Step * Step / 2) ? std::uint16_t(sum / count) : 0;
			scratch[std::size_t(gy) * gridWidth + gx] = (value <= maxDistance) ? value : 0;
		}
	}

	// Remove horizontal surfaces (floor, desk, table): seen from the Kinect, they get steadily further away row after row,
	// whereas a person facing the camera stays at roughly the same depth (this also prevents bodies from "leaking" in the floor)
	{
		constexpr std::uint32_t Run = 3; //< number of consecutive rows (going up) that must recede
		auto Recedes = [&](std::uint32_t gx, std::uint32_t lowerRow) //< does the surface recede going from lowerRow to the row above?
		{
			int lower = scratch[std::size_t(lowerRow) * gridWidth + gx];
			int upper = scratch[std::size_t(lowerRow - 1) * gridWidth + gx];
			if (lower == 0 || upper == 0)
				return false;

			int minStep = 4 + lower / 200;
			int diff = upper - lower;
			return diff >= minStep && diff <= 400;
		};

		labelScratch.assign(gridSize, 0); //< used as a "horizontal surface" mask here
		for (std::uint32_t gx = 0; gx < gridWidth; ++gx)
		{
			for (std::uint32_t gy = Run; gy < gridHeight; ++gy)
			{
				bool horizontal = true;
				for (std::uint32_t i = 0; i < Run && horizontal; ++i)
					horizontal = Recedes(gx, gy - i);

				if (horizontal)
				{
					for (std::uint32_t i = 0; i <= Run; ++i)
						labelScratch[std::size_t(gy - i) * gridWidth + gx] = 1;
				}
			}
		}

		for (std::size_t i = 0; i < gridSize; ++i)
		{
			if (labelScratch[i])
				scratch[i] = 0;
		}
	}

	// Connected components (4-neighborhood, with a depth continuity threshold growing with distance)
	struct Component
	{
		std::size_t area = 0;
		std::uint64_t depthSum = 0;
		std::uint32_t topRow = std::numeric_limits<std::uint32_t>::max();
		int bodyIndex = NoBody;
	};

	std::vector<Component> components;
	labelScratch.assign(gridSize, -1);
	std::vector<std::uint32_t> stack;

	auto IsContinuous = [](int a, int b)
	{
		int threshold = 50 + std::max(a, b) / 25;
		return std::abs(a - b) <= threshold;
	};

	for (std::size_t i = 0; i < gridSize; ++i)
	{
		if (scratch[i] == 0 || labelScratch[i] >= 0)
			continue;

		std::int32_t label = std::int32_t(components.size());
		Component& component = components.emplace_back();

		labelScratch[i] = label;
		stack.clear();
		stack.push_back(std::uint32_t(i));

		while (!stack.empty())
		{
			std::uint32_t index = stack.back();
			stack.pop_back();

			int depth = scratch[index];
			component.area++;
			component.depthSum += depth;

			std::uint32_t x = index % gridWidth;
			std::uint32_t y = index / gridWidth;
			component.topRow = std::min(component.topRow, y);

			auto Visit = [&](std::uint32_t neighbor)
			{
				if (scratch[neighbor] != 0 && labelScratch[neighbor] < 0 && IsContinuous(depth, scratch[neighbor]))
				{
					labelScratch[neighbor] = label;
					stack.push_back(neighbor);
				}
			};

			if (x > 0) Visit(index - 1);
			if (x + 1 < gridWidth) Visit(index + 1);
			if (y > 0) Visit(index - gridWidth);
			if (y + 1 < gridHeight) Visit(index + gridWidth);
		}
	}

	// Keep big enough components reaching the upper half of the frame (where people's heads are, unlike desk fronts or chair backs), closest first
	const std::size_t minArea = std::max<std::size_t>(gridSize / 80, 16);

	std::vector<std::size_t> candidates;
	for (std::size_t i = 0; i < components.size(); ++i)
	{
		if (components[i].area >= minArea && components[i].topRow < gridHeight / 2)
			candidates.push_back(i);
	}

	std::sort(candidates.begin(), candidates.end(), [&](std::size_t a, std::size_t b)
	{
		return components[a].depthSum / components[a].area < components[b].depthSum / components[b].area;
	});

	if (candidates.size() > MaxBodies)
		candidates.resize(MaxBodies);

	if (candidates.empty())
		return;

	for (std::size_t i = 0; i < candidates.size(); ++i)
		components[candidates[i]].bodyIndex = int(i);

	// Upscale labels back to full resolution, keeping only pixels close to the body depth
	for (std::uint32_t y = 0; y < gridHeight * Step; ++y)
	{
		for (std::uint32_t x = 0; x < gridWidth * Step; ++x)
		{
			std::int32_t label = labelScratch[std::size_t(y / Step) * gridWidth + x / Step];
			if (label < 0)
				continue;

			const Component& component = components[label];
			if (component.bodyIndex == NoBody)
				continue;

			int depth = depthMM[std::size_t(y) * width + x];
			int average = int(component.depthSum / component.area);
			if (depth != 0 && std::abs(depth - average) <= BodyDepthBand)
				output[std::size_t(y) * width + x] = std::uint8_t(component.bodyIndex);
		}
	}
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
	freenect_frame_mode colorHighResMode;
	freenect_frame_mode irMode;
	freenect_frame_mode irHighResMode;
	freenect_frame_mode currentVideoMode;
	freenect_frame_mode currentDepthMode;
	freenect_registration registration = {};

	try
	{
		colorMode = freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_VIDEO_RGB);
		if (!colorMode.is_valid)
			throw std::runtime_error("failed to find a valid color mode");

		irMode = freenect_find_video_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_VIDEO_IR_10BIT);
		if (!irMode.is_valid)
			throw std::runtime_error("failed to find a valid infrared mode");

		colorHighResMode = freenect_find_video_mode(FREENECT_RESOLUTION_HIGH, FREENECT_VIDEO_RGB);
		irHighResMode = freenect_find_video_mode(FREENECT_RESOLUTION_HIGH, FREENECT_VIDEO_IR_10BIT);

		if (freenect_set_video_mode(m_device, colorMode) < 0)
			throw std::runtime_error("failed to set video mode");

		currentVideoMode = colorMode;

		currentDepthMode = freenect_find_depth_mode(FREENECT_RESOLUTION_MEDIUM, FREENECT_DEPTH_11BIT_PACKED);
		if (!currentDepthMode.is_valid)
			throw std::runtime_error("failed to find a valid depth mode");

		if (freenect_set_depth_mode(m_device, currentDepthMode) < 0)
			throw std::runtime_error("failed to set depth mode");

		// Used to convert raw depth values to millimeters
		registration = freenect_copy_registration(m_device);
		if (!registration.raw_to_mm_shift)
			throw std::runtime_error("failed to retrieve depth registration");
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
	{
		freenect_destroy_registration(&registration);
		return;
	}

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

	auto ApplyCameraSettings = [&]()
	{
		bool autoExposure = m_autoExposure.load(std::memory_order_relaxed);
		bool autoWhiteBalance = m_autoWhiteBalance.load(std::memory_order_relaxed);

		if (freenect_set_flag(m_device, FREENECT_AUTO_EXPOSURE, (autoExposure) ? FREENECT_ON : FREENECT_OFF) < 0)
			warnlog("failed to change auto exposure");

		if (freenect_set_flag(m_device, FREENECT_AUTO_WHITE_BALANCE, (autoWhiteBalance) ? FREENECT_ON : FREENECT_OFF) < 0)
			warnlog("failed to change auto white balance");

		if (!autoExposure)
		{
			freenect_set_flag(m_device, FREENECT_AUTO_FLICKER, FREENECT_OFF);
			if (freenect_set_exposure(m_device, int(m_exposureTime.load(std::memory_order_relaxed))) < 0)
				warnlog("failed to change exposure time");
		}
	};

	bool infraredMode = false;
	bool highResMode = false;
	bool cameraSettingsApplied = false; //< camera settings only need to be sent if they were changed at least once
	SourceFlags enabledSources = 0;

	// Motor state
	long long commandedTilt = 0;
	double filteredRoll = 0.0;
	bool hasRoll = false;
	bool motorMoving = false;
	bool lastOnAir = false;
	auto lastMotorPoll = std::chrono::steady_clock::now();
	auto lastAutoTiltMove = lastMotorPoll;
	auto lastOnAirPoll = lastMotorPoll;

	// Scratch buffers
	std::vector<std::uint16_t> unpackedDepth;
	std::vector<std::uint16_t> segmentationScratch;
	std::vector<std::int32_t> labelScratch;
	std::vector<std::uint8_t> transformScratch;

	while (IsRunning())
	{
		auto now = std::chrono::steady_clock::now();

		// Camera settings
		if (m_cameraSettingsUpdated.exchange(false, std::memory_order_acquire))
		{
			ApplyCameraSettings();
			cameraSettingsApplied = true;
		}

		if (m_irBrightnessUpdated.exchange(false, std::memory_order_acquire))
		{
			long long brightness = m_irBrightness.load(std::memory_order_relaxed);
			if (brightness > 0)
			{
				infolog("setting IR projector brightness to %d", int(brightness));
				if (freenect_set_ir_brightness(m_device, std::uint16_t(brightness)) < 0)
					warnlog("failed to change IR projector brightness");
			}
		}

		// Video mode (color/infrared, normal/high resolution)
		{
			bool wantHighRes = m_highRes.load(std::memory_order_acquire);
			if (auto sourceFlagUpdate = GetSourceFlagsUpdate())
				enabledSources = sourceFlagUpdate.value();

			// Infrared is only used when color isn't needed (color takes priority, as the hardware can't do both)
			bool wantInfrared = (enabledSources & Source_Infrared) && !(enabledSources & Source_Color);
			if (wantInfrared != infraredMode || wantHighRes != highResMode)
			{
				const freenect_frame_mode& highMode = (wantInfrared) ? irHighResMode : colorHighResMode;
				const freenect_frame_mode& normalMode = (wantInfrared) ? irMode : colorMode;
				bool useHighRes = wantHighRes && highMode.is_valid;

				infolog("switching video stream to %s (%s)", (wantInfrared) ? "infrared" : "color", (useHighRes) ? "high resolution" : "normal resolution");
				SwitchVideoMode((useHighRes) ? highMode : normalMode);
				infraredMode = wantInfrared;
				highResMode = wantHighRes;

				// Restarting the video stream may reset camera registers
				if (cameraSettingsApplied)
					ApplyCameraSettings();
			}
		}

		// Motor, LED and accelerometer
		ImageTransform transform;
		transform.mirror = m_mirror.load(std::memory_order_acquire);

		bool autoTilt = false;
		if (m_hasMotor)
		{
			if (m_tiltUpdated.exchange(false, std::memory_order_acquire))
			{
				commandedTilt = m_tiltAngle.load(std::memory_order_relaxed);
				infolog("setting elevation angle to %d", int(commandedTilt));
				if (freenect_set_tilt_degs(m_device, double(commandedTilt)) < 0)
					warnlog("failed to change Kinect elevation");
			}

			long long ledMode = m_ledMode.load(std::memory_order_relaxed);
			bool ledUpdated = m_ledUpdated.exchange(false, std::memory_order_acquire);
			if (ledMode == static_cast<long long>(LedMode::OnAir) && now - lastOnAirPoll >= std::chrono::seconds(1))
			{
				lastOnAirPoll = now;
				bool onAir = IsStreamingOrRecording();
				if (onAir != lastOnAir)
				{
					lastOnAir = onAir;
					ledUpdated = true;
				}
			}

			if (ledUpdated && ledMode != static_cast<long long>(LedMode::Default))
			{
				if (freenect_set_led(m_device, ToFreenectLed(ledMode, lastOnAir)) < 0)
					warnlog("failed to change LED");
			}

			autoTilt = m_autoTilt.load(std::memory_order_acquire);
			long long autoLevel = m_autoLevelMode.load(std::memory_order_acquire);

			if ((autoTilt || autoLevel != static_cast<long long>(AutoLevelMode::Disabled)) && now - lastMotorPoll >= std::chrono::milliseconds(200))
			{
				lastMotorPoll = now;
				if (freenect_update_tilt_state(m_device) >= 0)
				{
					freenect_raw_tilt_state* tiltState = freenect_get_tilt_state(m_device);
					motorMoving = (freenect_get_tilt_status(tiltState) == TILT_STATUS_MOVING);

					double ax, ay, az;
					freenect_get_mks_accel(tiltState, &ax, &ay, &az);

					// Roll (sideways tilt) of the Kinect, from gravity
					if (std::abs(ax) + std::abs(ay) > 1.0)
					{
						double roll = std::atan2(ax, ay);
						filteredRoll = (hasRoll) ? filteredRoll + (roll - filteredRoll) * 0.2 : roll;
						hasRoll = true;
					}
				}
			}

			if (autoLevel != static_cast<long long>(AutoLevelMode::Disabled) && hasRoll)
			{
				constexpr double MinCorrection = 0.5 * Pi / 180.0;
				constexpr double MaxCorrection = 30.0 * Pi / 180.0;

				double correction = (autoLevel == static_cast<long long>(AutoLevelMode::EnabledReversed)) ? filteredRoll : -filteredRoll;
				if (std::abs(correction) >= MinCorrection && std::abs(correction) <= MaxCorrection)
					transform.angle = correction;
			}
		}

		KinectFramePtr framePtr = std::make_shared<KinectFrame>();

		// Video (color or infrared)
		{
			std::scoped_lock lock(ud.videoMutex);

			const std::uint8_t* frameMem = ud.videoFrontBuffer.data();
			if (frameMem && ud.videoFrontBuffer.size() >= static_cast<std::size_t>(currentVideoMode.bytes))
			{
				// High resolution mode is 1280x1024, crop it to 1280x960 (4:3, like the Kinect SDK high-res mode) to match the depth aspect ratio
				std::uint32_t outputWidth = currentVideoMode.width;
				std::uint32_t outputHeight = (currentVideoMode.height == 1024) ? 960 : currentVideoMode.height;

				if (infraredMode)
				{
					InfraredFrameData& frameData = framePtr->infraredFrame.emplace();
					frameData.width = outputWidth;
					frameData.height = outputHeight;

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
					frameData.width = outputWidth;
					frameData.height = outputHeight;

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
				// Depth (in millimeters)
				{
					DepthFrameData& frameData = framePtr->depthFrame.emplace();
					frameData.width = currentDepthMode.width;
					frameData.height = currentDepthMode.height;

					std::size_t pixelCount = std::size_t(frameData.width) * frameData.height;
					frameData.memory.resize(pixelCount * 2);
					std::uint16_t* outPtr = reinterpret_cast<std::uint16_t*>(frameData.memory.data());

					unpackedDepth.resize(pixelCount);
					freenect_convert_packed_to_16bit(reinterpret_cast<std::uint8_t*>(frameMem), unpackedDepth.data(), 11, int(pixelCount));
					for (std::size_t i = 0; i < pixelCount; ++i)
					{
						std::uint16_t raw = unpackedDepth[i];
						outPtr[i] = (raw < FREENECT_DEPTH_RAW_NO_VALUE) ? registration.raw_to_mm_shift[raw] : 0;
					}

					frameData.ptr.reset(outPtr);
					frameData.pitch = static_cast<std::uint32_t>(frameData.width * 2);
				}

				// Color-mapped depth (in millimeters, aligned on the 640x480 color image)
				{
					DepthFrameData& frameData = framePtr->colorMappedDepthFrame.emplace();
					frameData.width = currentDepthMode.width;
					frameData.height = currentDepthMode.height;

					std::size_t memSize = std::size_t(frameData.width) * frameData.height * 2;
					frameData.memory.resize(memSize);
					freenect_map_depth_to_rgb(m_device, reinterpret_cast<std::uint8_t*>(frameMem), reinterpret_cast<std::uint16_t*>(frameData.memory.data()));

					frameData.ptr.reset(reinterpret_cast<std::uint16_t*>(frameData.memory.data()));
					frameData.pitch = static_cast<std::uint32_t>(frameData.width * 2);
				}
			}
		}

		// Bodies (experimental, from depth)
		std::uint16_t bodyMaxDistance = std::uint16_t(std::clamp<long long>(m_bodyMaxDistance.load(std::memory_order_acquire), 500, 8000));

		if (((enabledSources & Source_Body) || autoTilt) && framePtr->depthFrame)
		{
			const DepthFrameData& depthFrame = *framePtr->depthFrame;

			BodyIndexFrameData& frameData = framePtr->bodyIndexFrame.emplace();
			frameData.width = depthFrame.width;
			frameData.height = depthFrame.height;
			frameData.memory.resize(std::size_t(frameData.width) * frameData.height);
			SegmentBodies(depthFrame.ptr.get(), depthFrame.width, depthFrame.height, bodyMaxDistance, frameData.memory.data(), segmentationScratch, labelScratch);

			frameData.ptr.reset(frameData.memory.data());
			frameData.pitch = frameData.width;
		}

		if ((enabledSources & Source_ColorMappedBody) && framePtr->colorMappedDepthFrame)
		{
			const DepthFrameData& depthFrame = *framePtr->colorMappedDepthFrame;

			BodyIndexFrameData& frameData = framePtr->colorMappedBodyFrame.emplace();
			frameData.width = depthFrame.width;
			frameData.height = depthFrame.height;
			frameData.memory.resize(std::size_t(frameData.width) * frameData.height);
			SegmentBodies(depthFrame.ptr.get(), depthFrame.width, depthFrame.height, bodyMaxDistance, frameData.memory.data(), segmentationScratch, labelScratch);

			frameData.ptr.reset(frameData.memory.data());
			frameData.pitch = frameData.width;
		}

		// Auto-tilt: keep the closest person's head near the top of the frame
		if (autoTilt && framePtr->bodyIndexFrame && !motorMoving && now - lastAutoTiltMove >= std::chrono::milliseconds(1500))
		{
			const BodyIndexFrameData& bodyFrame = *framePtr->bodyIndexFrame;

			int topRow = FindBodyTopRow(bodyFrame.ptr.get(), bodyFrame.width, bodyFrame.height);
			if (topRow >= 0)
			{
				constexpr double DeadZone = 3.0; //< degrees
				constexpr double MaxStep = 6.0; //< degrees

				double targetRow = bodyFrame.height * 0.15;
				double error = (topRow - targetRow) * (DepthVerticalFov / bodyFrame.height); //< positive: head is too low in the frame

				// Head cut at the top: we can't know by how much, move up a bit
				if (topRow == 0)
					error = -MaxStep;

				if (std::abs(error) > DeadZone)
				{
					double step = std::clamp(error * 0.7, -MaxStep, MaxStep);
					long long newTilt = std::clamp<long long>(std::llround(commandedTilt - step), ElevationMin, ElevationMax);
					if (newTilt != commandedTilt)
					{
						commandedTilt = newTilt;
						infolog("auto-tilt: setting elevation angle to %d", int(commandedTilt));
						if (freenect_set_tilt_degs(m_device, double(commandedTilt)) < 0)
							warnlog("failed to change Kinect elevation");

						motorMoving = true;
						lastAutoTiltMove = now;
					}
				}
			}
		}

		// Mirror/auto-level (applied last, so every frame stays aligned)
		if (!transform.IsIdentity())
		{
			if (framePtr->colorFrame)
				ApplyTransform<std::uint32_t>(*framePtr->colorFrame, transform, transformScratch);

			if (framePtr->infraredFrame)
				ApplyTransform<std::uint16_t>(*framePtr->infraredFrame, transform, transformScratch);

			if (framePtr->depthFrame)
				ApplyTransform<std::uint16_t>(*framePtr->depthFrame, transform, transformScratch);

			if (framePtr->colorMappedDepthFrame)
				ApplyTransform<std::uint16_t>(*framePtr->colorMappedDepthFrame, transform, transformScratch);

			if (framePtr->bodyIndexFrame)
			{
				// Invalid body pixels must stay 255 after transformation (T{} would be body #0)
				for (std::uint8_t& v : framePtr->bodyIndexFrame->memory) v = std::uint8_t(v + 1);
				ApplyTransform<std::uint8_t>(*framePtr->bodyIndexFrame, transform, transformScratch);
				for (std::uint8_t& v : framePtr->bodyIndexFrame->memory) v = std::uint8_t(v - 1);
			}

			if (framePtr->colorMappedBodyFrame)
			{
				for (std::uint8_t& v : framePtr->colorMappedBodyFrame->memory) v = std::uint8_t(v + 1);
				ApplyTransform<std::uint8_t>(*framePtr->colorMappedBodyFrame, transform, transformScratch);
				for (std::uint8_t& v : framePtr->colorMappedBodyFrame->memory) v = std::uint8_t(v - 1);
			}
		}

		UpdateFrame(std::move(framePtr));
		os_sleep_ms((highResMode) ? 1000 / 10 : 1000 / 30);
	}

	if (freenect_stop_depth(m_device) != 0)
		errorlog("failed to stop depth");

	if (freenect_stop_video(m_device) != 0)
		errorlog("failed to stop video");

	// Make sure no late callback can reach our (about to be destroyed) userdata
	freenect_set_depth_callback(m_device, nullptr);
	freenect_set_video_callback(m_device, nullptr);
	freenect_set_user(m_device, nullptr);

	freenect_destroy_registration(&registration);

	infolog("exiting thread");
}
