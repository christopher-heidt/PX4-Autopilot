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

#include "BatteryLeakModel.hpp"

#include <math.h>

#include <px4_platform_common/defines.h>

namespace fault_injection
{
namespace battery
{

bool isValidLeakResistance(float resistance_ohm)
{
	return PX4_ISFINITE(resistance_ohm) && resistance_ohm > 0.f;
}

LeakResult applyLeak(float voltage_v, float current_a, float internal_resistance_ohm, float leak_resistance_ohm)
{
	LeakResult result{};
	result.voltage_v = voltage_v;
	result.current_a = current_a;
	result.motor_current_a = current_a;

	if (!PX4_ISFINITE(voltage_v) || !PX4_ISFINITE(current_a) || voltage_v <= 0.f
	    || !PX4_ISFINITE(internal_resistance_ohm) || internal_resistance_ohm < 0.f
	    || !isValidLeakResistance(leak_resistance_ohm)) {
		return result;
	}

	static constexpr float MINIMUM_VOLTAGE = 1e-6f;

	const float r = internal_resistance_ohm;

	// reconstruct the leak-free operating point from the measurement
	const float ocv_v = voltage_v + r * current_a;
	const float motor_power_w = fmaxf(voltage_v * current_a, 0.f);   // no regeneration in the plugin model

	float terminal_voltage_v = ocv_v;
	float delivered_motor_power_w = motor_power_w;

	if (r > 0.f) {
		const float load_factor = 1.f + r / leak_resistance_ohm;

		// mathematical cap that keeps the equivalent-circuit solve real (as in the plugin)
		const float maximum_motor_power_w = ocv_v * ocv_v / (4.f * r * load_factor);

		if (motor_power_w > maximum_motor_power_w) {
			delivered_motor_power_w = maximum_motor_power_w;
			result.power_limited = true;
		}

		const float discriminant = fmaxf(0.f, ocv_v * ocv_v - 4.f * r * load_factor * delivered_motor_power_w);
		terminal_voltage_v = (ocv_v + sqrtf(discriminant)) / (2.f * load_factor);
	}

	const float safe_terminal_voltage_v = fmaxf(terminal_voltage_v, MINIMUM_VOLTAGE);

	result.ocv_v = ocv_v;
	result.voltage_v = terminal_voltage_v;
	result.motor_current_a = delivered_motor_power_w / safe_terminal_voltage_v;
	result.leak_current_a = terminal_voltage_v / leak_resistance_ohm;
	result.current_a = result.motor_current_a + result.leak_current_a;
	result.valid = true;
	return result;
}

} // namespace battery
} // namespace fault_injection
