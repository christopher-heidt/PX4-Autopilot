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

#include "GpsFaultModel.hpp"

#include <math.h>

namespace fault_injection
{
namespace gps
{

#if defined(CONFIG_FAULT_INJECTION_GPS_STUCK)
GpsSample GpsStuckFault::apply(const GpsSample &input)
{
	if (!_active) {
		// keep the latest healthy sample available for latching
		_latched_sample = input;
		_sample_latched = true;
		return input;
	}

	if (_sample_latched) {
		return _latched_sample;
	}

	// enabled before the first sample: latch that first sample
	_latched_sample = input;
	_sample_latched = true;
	return _latched_sample;
}

void GpsStuckFault::reset()
{
	_active = false;
	_sample_latched = false;
	_latched_sample = GpsSample{};
}
#endif

#if defined(CONFIG_FAULT_INJECTION_GPS_SPOOFING)
bool GpsSpoofingFault::setVelocity(double north, double east, double down)
{
	if (!isfinite(north) || !isfinite(east) || !isfinite(down)) {
		return false;
	}

	const bool changed = fabs(north - _north) > 0.0 || fabs(east - _east) > 0.0 || fabs(down - _down) > 0.0;

	if (_active && changed) {
		// clear spoofing before changing velocity
		return false;
	}

	_north = north;
	_east = east;
	_down = down;
	return true;
}

void GpsSpoofingFault::setActive(bool active)
{
	if (active != _active) {
		_sample_latched = false;
		_elapsed_s = 0.0;
	}

	_active = active;
}

void GpsSpoofingFault::reset()
{
	*this = GpsSpoofingFault{};
}

bool GpsSpoofingFault::apply(const GpsSample &input, double dt_s, GpsSample &output)
{
	output = input;

	if (!_active) {
		return true;
	}

	if (!isfinite(dt_s) || dt_s < 0.0) {
		return false;
	}

	double elapsed_s = _elapsed_s;

	if (!_sample_latched) {
		if (!isfinite(input.latitude_deg) || fabs(input.latitude_deg) >= 85.0
		    || !isfinite(input.longitude_deg) || fabs(input.longitude_deg) > 180.0
		    || !isfinite(input.altitude_m)) {
			// requires a valid non-polar anchor
			return false;
		}

		_anchor = input;
		_sample_latched = true;
		elapsed_s = 0.0;

	} else {
		elapsed_s += dt_s;
	}

	static constexpr double RAD_PER_DEG = 0.017453292519943295;
	const double n = _north * elapsed_s;
	const double e = _east * elapsed_s;
	const double d = _down * elapsed_s;

	// keep the local model within its documented domain
	if (!isfinite(elapsed_s) || hypot(n, e) > MAX_RANGE_M || fabs(d) > MAX_RANGE_M) {
		return false;
	}

	_elapsed_s = elapsed_s;

	output = _anchor;
	output.latitude_deg += n / EARTH_RADIUS_M / RAD_PER_DEG;
	output.longitude_deg += e / (EARTH_RADIUS_M * cos(_anchor.latitude_deg * RAD_PER_DEG)) / RAD_PER_DEG;
	output.longitude_deg = remainder(output.longitude_deg, 360.0);
	output.altitude_m -= d;
	output.velocity_n_m_s = _north;
	output.velocity_e_m_s = _east;
	output.velocity_d_m_s = _down;
	return true;
}
#endif

} // namespace gps
} // namespace fault_injection
