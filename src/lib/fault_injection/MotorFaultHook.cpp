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

#include "MotorFaultHook.hpp"

#include <math.h>

#include <px4_platform_common/defines.h>

namespace fault_injection
{

MotorFaultHook::MotorFaultHook()
{
	_param_tau_nom = param_find("FI_MOT_TAU_NOM");
	updateParams();
}

void MotorFaultHook::updateParams()
{
	float tau = _tau_nominal_s;

	if (_param_tau_nom != PARAM_INVALID && param_get(_param_tau_nom, &tau) == PX4_OK && PX4_ISFINITE(tau)) {
		_tau_nominal_s = fmaxf(tau, 0.f);
	}
}

void MotorFaultHook::apply(float control[], int num_controls, hrt_abstime now)
{
	if (_parameter_update_sub.updated()) {
		parameter_update_s update;
		_parameter_update_sub.copy(&update);
		updateParams();
	}

	if (_state_sub.update(&_state)) {
		_have_state = true;
	}

	// fault_injection not running: nothing to do, commands untouched
	if (!_have_state) {
		return;
	}

	// Always run the chain (it passes inactive motors through bit-exactly) so that its
	// dynamic states stay synchronized and activating a lag/dead time causes no jump.
#if FI_MOTOR_DEBUG
	_debug.timestamp_sample = now;
	_chain.apply(control, num_controls, _state, _tau_nominal_s, now, &_debug);
	_debug_pending = true;
#else
	_chain.apply(control, num_controls, _state, _tau_nominal_s, now);
#endif
}

void MotorFaultHook::publishDebug(const float output[], int num_outputs)
{
#if FI_MOTOR_DEBUG

	if (!_debug_pending) {
		return;
	}

	_debug_pending = false;

	for (int i = 0; i < fault_injection_motor_debug_s::NUM_MOTORS; i++) {
		_debug.output[i] = (i < num_outputs) ? output[i] : NAN;
	}

	updateMeasuredRotorSpeed();

	_debug.timestamp = hrt_absolute_time();
	_debug_pub.publish(_debug);
#else
	(void)output;
	(void)num_outputs;
#endif
}

#if FI_MOTOR_DEBUG
void MotorFaultHook::updateMeasuredRotorSpeed()
{
	esc_status_s esc_status;

	if (!_esc_status_sub.update(&esc_status)) {
		if (_debug.esc_timestamp == 0) {
			for (int i = 0; i < fault_injection_motor_debug_s::NUM_MOTORS; i++) {
				_debug.rotor_speed_measured[i] = NAN;
			}
		}

		return; // keep the last measurement
	}

	for (int i = 0; i < fault_injection_motor_debug_s::NUM_MOTORS; i++) {
		_debug.rotor_speed_measured[i] = NAN;
	}

	const int count = math::min((int)esc_status.esc_count, (int)esc_status_s::CONNECTED_ESC_MAX);

	for (int j = 0; j < count; j++) {
		if ((esc_status.esc_online_flags & (1u << j)) == 0) {
			continue;
		}

		// actuator_function (Motor1 = 101 ...) if the ESC driver sets it, else ESC index = motor index (SITL gz)
		const uint8_t function = esc_status.esc[j].actuator_function;
		const int motor = (function >= actuator_motors_s::ACTUATOR_FUNCTION_MOTOR1
				   && function < actuator_motors_s::ACTUATOR_FUNCTION_MOTOR1 + fault_injection_motor_debug_s::NUM_MOTORS)
				  ? function - actuator_motors_s::ACTUATOR_FUNCTION_MOTOR1 : j;

		if (motor < fault_injection_motor_debug_s::NUM_MOTORS) {
			_debug.rotor_speed_measured[motor] = static_cast<float>(esc_status.esc[j].esc_rpm);
		}
	}

	_debug.esc_timestamp = esc_status.timestamp;
}
#endif

} // namespace fault_injection
