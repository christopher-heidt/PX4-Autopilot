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

#include "BatteryLeakHook.hpp"

#include <math.h>

#include <px4_platform_common/defines.h>

namespace fault_injection
{

bool BatteryLeakHook::apply(int battery_index, float &voltage_v, float &current_a, float pack_internal_resistance_ohm)
{
	if (_state_sub.update(&_state)) {
		_have_state = true;
	}

	if (!_have_state || !_state.enabled || !(_state.battery_leak_resistance_ohm > 0.f)) {
		return false;
	}

	if (_state.battery_index != 255 && _state.battery_index != battery_index) {
		return false;
	}

	const bool current_available = PX4_ISFINITE(current_a) && current_a >= 0.f;

	_last = battery::applyLeak(voltage_v, current_available ? current_a : 0.f,
				   pack_internal_resistance_ohm, _state.battery_leak_resistance_ohm);

	if (!_last.valid) {
		return false;
	}

	voltage_v = _last.voltage_v;

	if (current_available) {
		current_a = _last.current_a;
	}

	return true;
}

} // namespace fault_injection
