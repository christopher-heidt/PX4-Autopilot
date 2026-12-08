/****************************************************************************
 *
 *   Copyright (c) 2026 FSR, TU Darmstadt. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file GpsFaultModel.hpp
 *
 * GPS stuck and spoofing faults, ported from the ADP Gazebo GPS fault plugin
 * (adp_anomaly_integration).
 *
 * Differences to the plugin: no exceptions. Invalid inputs make apply() return false
 * and leave the fault state unchanged; the caller then forwards the live sample.
 */

#pragma once

#include <stdint.h>
#include <px4_platform_common/px4_config.h>

namespace fault_injection
{
namespace gps
{

/** Subset of a GNSS sample that the faults act on (plugin gps_fault_model::GpsSample). */
struct GpsSample {
	double latitude_deg{0.0};
	double longitude_deg{0.0};
	double altitude_m{0.0};
	double velocity_n_m_s{0.0};
	double velocity_e_m_s{0.0};
	double velocity_d_m_s{0.0};
};

#if defined(CONFIG_FAULT_INJECTION_GPS_STUCK)
/** gps_fault_model::GpsStuckFault: freeze the last healthy sample. */
class GpsStuckFault
{
public:
	GpsSample apply(const GpsSample &input);

	void setActive(bool active) { _active = active; }
	bool isActive() const { return _active; }
	bool sampleLatched() const { return _sample_latched; }
	void reset();

private:
	bool _active{false};
	bool _sample_latched{false};
	GpsSample _latched_sample{};
};
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
/** gps_fault_model::GpsSpoofingFault: anchor + constant NED velocity on a local spherical model. */
class GpsSpoofingFault
{
public:
	static constexpr double EARTH_RADIUS_M = 6378137.0;
	static constexpr double MAX_RANGE_M = 10000.0;

	/** Returns false for non-finite values or when changing the velocity of an active fault. */
	bool setVelocity(double north, double east, double down);

	void setActive(bool active);
	bool isActive() const { return _active; }
	bool sampleLatched() const { return _sample_latched; }
	void reset();

	/**
	 * @param input live sample
	 * @param dt_s time since the previous call [s]
	 * @param output spoofed sample (= input if inactive or invalid)
	 * @return false if dt, anchor or the 10 km local-model range are invalid
	 */
	bool apply(const GpsSample &input, double dt_s, GpsSample &output);

private:
	bool _active{false};
	bool _sample_latched{false};
	GpsSample _anchor{};
	double _elapsed_s{0.0};
	double _north{0.0};
	double _east{0.0};
	double _down{0.0};
};
#endif

} // namespace gps
} // namespace fault_injection
