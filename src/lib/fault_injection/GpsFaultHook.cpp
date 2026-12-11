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

#include "GpsFaultHook.hpp"

#include <math.h>

#include <px4_platform_common/log.h>

#if defined(CONFIG_FAULT_INJECTION_GPS) && !defined(CONFIG_FAULT_INJECTION_GPS_STUCK) && !defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
#error "CONFIG_FAULT_INJECTION_GPS needs at least one of CONFIG_FAULT_INJECTION_GPS_STUCK / _SPOOFING"
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS)

namespace fault_injection
{

gps::GpsSample GpsFaultHook::toSample(const sensor_gps_s &gps)
{
	gps::GpsSample s;
	s.latitude_deg = gps.latitude_deg;
	s.longitude_deg = gps.longitude_deg;
	s.altitude_m = gps.altitude_msl_m;
	s.velocity_n_m_s = gps.vel_n_m_s;
	s.velocity_e_m_s = gps.vel_e_m_s;
	s.velocity_d_m_s = gps.vel_d_m_s;
	return s;
}

void GpsFaultHook::fromSample(const gps::GpsSample &sample, sensor_gps_s &gps)
{
	const double ellipsoid_offset = gps.altitude_ellipsoid_m - gps.altitude_msl_m;

	gps.latitude_deg = sample.latitude_deg;
	gps.longitude_deg = sample.longitude_deg;
	gps.altitude_msl_m = sample.altitude_m;
	gps.altitude_ellipsoid_m = sample.altitude_m + ellipsoid_offset;
	gps.vel_n_m_s = static_cast<float>(sample.velocity_n_m_s);
	gps.vel_e_m_s = static_cast<float>(sample.velocity_e_m_s);
	gps.vel_d_m_s = static_cast<float>(sample.velocity_d_m_s);
	gps.vel_m_s = sqrtf(gps.vel_n_m_s * gps.vel_n_m_s + gps.vel_e_m_s * gps.vel_e_m_s);
	gps.cog_rad = atan2f(gps.vel_e_m_s, gps.vel_n_m_s);
}

bool GpsFaultHook::apply(sensor_gps_s &gps, int instance)
{
	if (_state_sub.update(&_state)) {
		_have_state = true;
	}

	if (instance < 0 || instance >= MAX_INSTANCES) {
		return false;
	}

	const bool selected = _have_state && _state.enabled
			      && (_state.gps_instance == 255 || _state.gps_instance == instance);
	const uint8_t mode = selected ? _state.gps_mode : static_cast<uint8_t>(fault_injection_state_s::GPS_MODE_OFF);

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
	const hrt_abstime t = (gps.timestamp_sample != 0) ? gps.timestamp_sample : gps.timestamp;
	const double dt_s = (_last_sample[instance] != 0 && t > _last_sample[instance])
			    ? static_cast<double>(t - _last_sample[instance]) * 1e-6 : 0.0;
	_last_sample[instance] = t;
#endif

	const gps::GpsSample input = toSample(gps);

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
	// spoofing ended (cleared or replaced by stuck): next activation uses a new anchor
	if (mode != fault_injection_state_s::GPS_MODE_SPOOFING && _spoof[instance].isActive()) {
		_spoof[instance].reset();
	}
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS_STUCK)
	// stuck: always fed so that the latest healthy sample is latched (GpsStuckFault::Apply)
	_stuck[instance].setActive(mode == fault_injection_state_s::GPS_MODE_STUCK);
	const gps::GpsSample stuck_output = _stuck[instance].apply(input);

	if (mode == fault_injection_state_s::GPS_MODE_STUCK) {
		fromSample(stuck_output, gps);
		return true;
	}
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
	// spoofing: anchor at activation, then constant NED velocity
	gps::GpsSpoofingFault &spoof = _spoof[instance];

	if (mode == fault_injection_state_s::GPS_MODE_SPOOFING) {
		if (!spoof.isActive()) {
			spoof.reset();
			spoof.setVelocity(_state.gps_spoof_velocity_ned[0], _state.gps_spoof_velocity_ned[1],
					  _state.gps_spoof_velocity_ned[2]);
			spoof.setActive(true);
			_spoof_failed[instance] = false;
		}

		gps::GpsSample spoof_output;

		if (spoof.apply(input, dt_s, spoof_output)) {
			fromSample(spoof_output, gps);
			return true;
		}

		if (!_spoof_failed[instance]) {
			// invalid anchor or 10 km local-model range exceeded: forward the live sample
			PX4_WARN("GPS %d spoofing outside model validity, live data forwarded", instance);
			_spoof_failed[instance] = true;
		}

		return false;
	}
#endif

	return false;
}

} // namespace fault_injection

#endif
