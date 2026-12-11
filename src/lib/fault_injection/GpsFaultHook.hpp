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
 * @file GpsFaultHook.hpp
 *
 * Glue between fault_injection_state and the GPS receiver selection
 * (sensors/vehicle_gps_position). Applies GPS stuck / spoofing per receiver instance
 * before blending, so that sensor_gps stays untouched (ground truth in the log) and only
 * vehicle_gps_position, which EKF2 uses, is faulted.
 *
 * Field mapping plugin GpsSample <-> sensor_gps:
 *   latitude_deg, longitude_deg      <-> latitude_deg, longitude_deg
 *   altitude_m                       <-> altitude_msl_m (altitude_ellipsoid_m keeps the live offset)
 *   velocity_n/e/d_m_s               <-> vel_n/e/d_m_s (vel_m_s and cog_rad recomputed)
 * Timestamps, fix type, satellites and accuracies (eph, epv, s_variance) stay live, as in the
 * plugin where GZBridge re-stamps the frozen NavSat frame.
 */

#pragma once

#include "GpsFaultModel.hpp"

#include <uORB/Subscription.hpp>
#include <uORB/topics/fault_injection_state.h>
#include <uORB/topics/sensor_gps.h>

#if defined(CONFIG_FAULT_INJECTION_GPS)

namespace fault_injection
{

class GpsFaultHook
{
public:
	static constexpr int MAX_INSTANCES = 2;

	/**
	 * Apply the active GPS fault to one receiver sample in place.
	 * @param gps sensor_gps sample of receiver `instance`
	 * @param instance sensor_gps uORB instance
	 * @return true if the sample was modified
	 */
	bool apply(sensor_gps_s &gps, int instance);

	static gps::GpsSample toSample(const sensor_gps_s &gps);
	static void fromSample(const gps::GpsSample &sample, sensor_gps_s &gps);

private:
	uORB::Subscription _state_sub{ORB_ID(fault_injection_state)};
	fault_injection_state_s _state{};
	bool _have_state{false};

#if defined(CONFIG_FAULT_INJECTION_GPS_STUCK)
	gps::GpsStuckFault _stuck[MAX_INSTANCES] {};
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
	gps::GpsSpoofingFault _spoof[MAX_INSTANCES] {};
	hrt_abstime _last_sample[MAX_INSTANCES] {};
	bool _spoof_failed[MAX_INSTANCES] {};
#endif
};

} // namespace fault_injection

#endif
