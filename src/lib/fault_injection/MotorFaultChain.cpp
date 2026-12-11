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

#include "MotorFaultChain.hpp"

namespace fault_injection
{

void MotorFaultChain::apply(float control[], int num_controls, const fault_injection_state_s &state,
			    float tau_nominal_s, hrt_abstime now, fault_injection_motor_debug_s *debug)
{
	float dt_s = 0.f;

	if (_last_time != 0 && now > _last_time) {
		dt_s = static_cast<float>(now - _last_time) * 1e-6f;
	}

	_last_time = now;

	const bool dt_valid = (dt_s > 0.f) && (dt_s <= MAX_DT_S);
	const int n = math::min(num_controls, NUM_MOTORS);

	// unused in some configurations (stages compiled out)
	(void)dt_valid;
	(void)tau_nominal_s;

	if (debug != nullptr) {
		debug->compiled_faults = compiledFaults();
		debug->active_mask = 0;

		for (int i = 0; i < NUM_MOTORS; i++) {
			debug->thrust_cmd[i] = (i < n) ? control[i] : NAN;
			debug->rotor_speed_cmd[i] = NAN;
			debug->rotor_speed_loss[i] = NAN;
			debug->rotor_speed_limit[i] = NAN;
			debug->rotor_speed_dead_time[i] = NAN;
			debug->rotor_speed_lag[i] = NAN;
			debug->thrust_faulted[i] = (i < n) ? control[i] : NAN;
		}
	}

	for (int i = 0; i < n; i++) {
		const float thrust_raw = control[i];

		if (!PX4_ISFINITE(thrust_raw)) {
			// stopped or unused motor: restart the dynamic states
#if FI_MOTOR_RESPONSE_LAG
			_lag[i].reset();
#endif
#if FI_MOTOR_DEAD_TIME
			_delay[i].apply(0.f, now, 0.f);
#endif
			_applied_rotor_speed[i] = NAN;
			continue;
		}

		const float rotor_speed_raw = motor::rotorSpeedFromThrust(thrust_raw);
		const bool active = state.enabled && (state.motor_active_mask & (1u << i));

		if (!active) {
			// keep states synchronized, leave the command untouched (bit-exact)
#if FI_MOTOR_DEAD_TIME
			_delay[i].apply(rotor_speed_raw, now, 0.f);
#endif
#if FI_MOTOR_RESPONSE_LAG
			_lag[i].synchronize(rotor_speed_raw);
#endif
			_applied_rotor_speed[i] = rotor_speed_raw;

			if (debug != nullptr) {
				debug->rotor_speed_cmd[i] = rotor_speed_raw;
				debug->rotor_speed_loss[i] = rotor_speed_raw;
				debug->rotor_speed_limit[i] = rotor_speed_raw;
				debug->rotor_speed_dead_time[i] = rotor_speed_raw;
				debug->rotor_speed_lag[i] = rotor_speed_raw;
			}

			continue;
		}

		float w = rotor_speed_raw;

		if (debug != nullptr) {
			debug->active_mask |= (1u << i);
			debug->rotor_speed_cmd[i] = w;
		}

		// 1. rotor-speed loss
#if FI_MOTOR_ROTOR_SPEED_LOSS

		if (motor::isFaultActive(state.motor_speed_loss[i])) {
			w = motor::applyRotorSpeedLoss(w, state.motor_speed_loss[i]);
		}

#endif

		if (debug != nullptr) { debug->rotor_speed_loss[i] = w; }

		// 2. rotor-speed limit (relative to w_max = 1)
#if FI_MOTOR_ROTOR_SPEED_LIMIT

		if (motor::isFaultActive(state.motor_speed_limit[i])) {
			w = motor::applyRotorSpeedLimit(w, 1.f, state.motor_speed_limit[i]);
		}

#endif

		if (debug != nullptr) { debug->rotor_speed_limit[i] = w; }

		// 3. pure dead time (0 = pass-through)
#if FI_MOTOR_DEAD_TIME
		w = _delay[i].apply(w, now, state.motor_dead_time_s[i]);
#endif

		if (debug != nullptr) { debug->rotor_speed_dead_time[i] = w; }

		// 4. response lag, in series to the real motor dynamics
#if FI_MOTOR_RESPONSE_LAG
		const float tau_up = motor::seriesTimeConstant(state.motor_lag_tau_up_s[i], tau_nominal_s);
		const float tau_down = motor::seriesTimeConstant(state.motor_lag_tau_down_s[i], tau_nominal_s);

		if (dt_valid) {
			w = _lag[i].apply(w, dt_s, tau_up, tau_down);

		} else {
			_lag[i].synchronize(w);
		}

#endif

		if (debug != nullptr) { debug->rotor_speed_lag[i] = w; }

		_applied_rotor_speed[i] = w;

		// back to thrust, then 5. loss of effectiveness on thrust level
		float thrust = motor::thrustFromRotorSpeed(w);

#if FI_MOTOR_LOE

		if (motor::isFaultActive(state.motor_loe[i])) {
			thrust = motor::applyLossOfEffectiveness(thrust, state.motor_loe[i]);
		}

#endif

		if (debug != nullptr) { debug->thrust_faulted[i] = thrust; }

		control[i] = thrust;
	}
}

void MotorFaultChain::reset()
{
	for (int i = 0; i < NUM_MOTORS; i++) {
#if FI_MOTOR_RESPONSE_LAG
		_lag[i].reset();
#endif
#if FI_MOTOR_DEAD_TIME
		_delay[i].apply(0.f, 0, 0.f);
#endif
		_applied_rotor_speed[i] = 0.f;
	}

	_last_time = 0;
}

} // namespace fault_injection
