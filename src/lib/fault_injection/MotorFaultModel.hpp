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
 * @file MotorFaultModel.hpp
 *
 * Motor fault models, ported 1:1 from the ADP Gazebo motor fault plugin
 * (adp_anomaly_integration):
 *   loss of effectiveness, rotor-speed loss, rotor-speed limit, response delay
 *
 * Differences to the plugin:
 * - float instead of double (single-precision FPU on the flight controller)
 * - no exceptions; invalid inputs keep the last safe output as in the plugin
 * - PureTimeDelay uses a fixed-size ring buffer instead of std::deque
 * - time in microseconds (hrt_abstime) instead of simulation seconds
 */

#pragma once

#include <math.h>
#include <stdint.h>

#include <drivers/drv_hrt.h>
#include <mathlib/math/Functions.hpp>

namespace fault_injection
{
namespace motor
{

// Same activity threshold as motor_fault_model::IsFaultActive().
static constexpr float EFFECTIVENESS_EPS = 1e-6f;

// motor_fault_model::IsValidEffectiveness()
inline bool isValidEffectiveness(float effectiveness)
{
	return PX4_ISFINITE(effectiveness) && effectiveness >= 0.f && effectiveness <= 1.f;
}

// motor_fault_model::IsFaultActive()
inline bool isFaultActive(float effectiveness)
{
	return effectiveness < 1.f - EFFECTIVENESS_EPS;
}

// motor_loe::NetThrust(): T_net = e * T
inline float applyLossOfEffectiveness(float thrust, float effectiveness)
{
	return effectiveness * thrust;
}

// motor_loe::CounterThrust(): -(1 - e) * T (only used for logging/plots)
inline float counterThrust(float thrust, float effectiveness)
{
	return -(1.f - effectiveness) * thrust;
}

// motor_rotor_speed_loss::Apply(): w = s * w_raw
inline float applyRotorSpeedLoss(float rotor_speed, float effectiveness)
{
	return rotor_speed * effectiveness;
}

// motor_rotor_speed_loss::ThrustEffectiveness(): T ~ w^2 => s^2
inline float rotorSpeedLossThrustEffectiveness(float effectiveness)
{
	return effectiveness * effectiveness;
}

// motor_rotor_speed_limit::ActiveLimit(): |w_max| * c
inline float activeRotorSpeedLimit(float nominal_max_rotor_speed, float capability)
{
	return fabsf(nominal_max_rotor_speed) * capability;
}

// motor_rotor_speed_limit::Apply(): clamp(w_raw, -limit, limit)
inline float applyRotorSpeedLimit(float rotor_speed, float nominal_max_rotor_speed, float capability)
{
	const float limit = activeRotorSpeedLimit(nominal_max_rotor_speed, capability);
	return math::constrain(rotor_speed, -limit, limit);
}

// motor_rotor_speed_limit::InstantaneousEffectiveness()
inline float rotorSpeedLimitInstantaneousEffectiveness(float raw_rotor_speed, float applied_rotor_speed)
{
	if (!PX4_ISFINITE(raw_rotor_speed) || !PX4_ISFINITE(applied_rotor_speed)) {
		return 1.f;
	}

	if (fabsf(raw_rotor_speed) <= 1e-9f) {
		return 1.f;
	}

	return math::constrain(fabsf(applied_rotor_speed / raw_rotor_speed), 0.f, 1.f);
}

/**
 * Conversion between normalized thrust and normalized rotor speed.
 * The Gazebo MulticopterMotorModel uses T = k * w^2, hence w_rel = sqrt(T_rel).
 * Sign-preserving for reversible motors.
 */
inline float rotorSpeedFromThrust(float thrust)
{
	return (thrust >= 0.f) ? sqrtf(thrust) : -sqrtf(-thrust);
}

inline float thrustFromRotorSpeed(float rotor_speed)
{
	return rotor_speed * fabsf(rotor_speed);
}

// motor_delay::IsValidTimeConstant()
inline bool isValidTimeConstant(float time_constant_s)
{
	return PX4_ISFINITE(time_constant_s) && time_constant_s >= 0.f;
}

// motor_delay::IsValidFaultTimeConstant(): 0 (off) or >= nominal motor time constant
inline bool isValidFaultTimeConstant(float time_constant_s, float minimum_time_constant_s)
{
	return isValidTimeConstant(time_constant_s) && isValidTimeConstant(minimum_time_constant_s)
	       && (time_constant_s <= 0.f || time_constant_s >= minimum_time_constant_s);
}

// motor_delay::IsValidDeadTime()
inline bool isValidDeadTime(float dead_time_s)
{
	return PX4_ISFINITE(dead_time_s) && dead_time_s >= 0.f;
}

/**
 * Additional first-order lag that is put in series with the real motor so that the
 * sum of time constants equals the requested fault time constant:
 *   tau_add = tau_fault - tau_nominal   (0 if the fault is off)
 * In the Gazebo plugin the fault PT1 replaces the nominal motor PT1; on the real
 * vehicle the motor dynamics cannot be removed.
 */
inline float seriesTimeConstant(float tau_fault_s, float tau_nominal_s)
{
	if (!(tau_fault_s > 0.f) || !PX4_ISFINITE(tau_fault_s)) {
		return 0.f;
	}

	const float tau_nom = PX4_ISFINITE(tau_nominal_s) ? fmaxf(tau_nominal_s, 0.f) : 0.f;
	return fmaxf(tau_fault_s - tau_nom, 0.f);
}

/**
 * First-order response lag, motor_delay::ResponseLag.
 *   alpha = 1 - exp(-dt / tau),  y += alpha * (u - y)
 * with separate time constants for rising and falling inputs.
 */
class ResponseLag
{
public:
	void reset(float output = 0.f)
	{
		_initialized = false;
		_output = output;
	}

	void synchronize(float output)
	{
		_output = PX4_ISFINITE(output) ? output : 0.f;
		_initialized = true;
	}

	float apply(float input, float dt_s, float time_constant_s)
	{
		return apply(input, dt_s, time_constant_s, time_constant_s);
	}

	float apply(float input, float dt_s, float time_constant_up_s, float time_constant_down_s)
	{
		if (!PX4_ISFINITE(input) || !PX4_ISFINITE(time_constant_up_s) || !PX4_ISFINITE(time_constant_down_s)
		    || !PX4_ISFINITE(dt_s) || dt_s <= 0.f) {
			return _output;
		}

		if (!_initialized) {
			_output = input;
			_initialized = true;
			return _output;
		}

		const float time_constant_s = (input > _output) ? time_constant_up_s : time_constant_down_s;

		if (time_constant_s <= 0.f) {
			_output = input;
			return _output;
		}

		const float alpha = 1.f - expf(-dt_s / time_constant_s);
		_output += alpha * (input - _output);
		return _output;
	}

	float output() const { return _output; }
	bool initialized() const { return _initialized; }

private:
	bool _initialized{false};
	float _output{0.f};
};

/**
 * Pure dead time, motor_delay::PureTimeDelay.
 *
 * Outputs the newest stored sample that is at least dead_time old. Until such a
 * sample exists, the previous output is held. The plugin stores every sample in a
 * std::deque; here a ring buffer of N samples is used (timestamps relative to an
 * epoch in 32 bit to keep the RAM footprint small). Samples closer together
 * than dead_time / (N - 2) overwrite the newest entry (as the plugin does for
 * identical timestamps), which bounds the timing error to that spacing.
 */
template<int N>
class PureTimeDelay
{
	static_assert(N >= 4, "buffer too small");

public:
	void reset(float output)
	{
		_initialized = true;
		_output = output;
		_last_time = 0;
		_epoch = 0;
		_count = 0;
		_head = 0;
	}

	float apply(float input, hrt_abstime time_us, float dead_time_s)
	{
		if (!isValidDeadTime(dead_time_s)) {
			return _initialized ? _output : input;
		}

		if (dead_time_s <= 0.f) {
			_initialized = true;
			_output = input;
			_last_time = time_us;
			_count = 0;
			_head = 0;
			return _output;
		}

		const int64_t dead_time_us = static_cast<int64_t>(dead_time_s * 1e6f);

		if (!_initialized) {
			_initialized = true;
			_output = input;
			_last_time = time_us;
			_count = 0;
			_head = 0;
			push(time_us, input);
			return _output;
		}

		// time regression: drop history (plugin: simulation time reset)
		if (_count > 0 && time_us < _last_time) {
			_output = input;
			_count = 0;
			_head = 0;
		}

		const int64_t min_spacing_us = dead_time_us / (N - 2);

		if (_count > 0 && static_cast<int64_t>(time_us) - sampleTime(_count - 1) <= min_spacing_us) {
			at(_count - 1).value = input;

		} else {
			push(time_us, input);
		}

		_last_time = time_us;

		const int64_t delayed_time = static_cast<int64_t>(time_us) - dead_time_us;

		while (_count >= 2 && sampleTime(1) <= delayed_time) {
			pop();
		}

		if (_count > 0 && sampleTime(0) <= delayed_time) {
			_output = at(0).value;
		}

		return _output;
	}

	float output() const { return _output; }

	static constexpr int capacity() { return N; }

private:
	// Times are stored relative to _epoch in 32 bit to keep the buffer small (8 bytes per sample).
	struct Sample {
		uint32_t time_offset;
		float value;
	};

	static constexpr uint64_t REBASE_THRESHOLD_US = 1000000000ULL; // ~16 min, well below 2^32 us

	Sample &at(int i) { return _buf[(_head + i) % N]; }
	int64_t sampleTime(int i) { return static_cast<int64_t>(_epoch) + at(i).time_offset; }

	void push(hrt_abstime time, float value)
	{
		if (_count == 0) {
			_epoch = time;

		} else if (time - _epoch > REBASE_THRESHOLD_US) {
			// move the epoch to the oldest sample to avoid 32 bit overflow
			const uint32_t shift = at(0).time_offset;

			for (int i = 0; i < _count; i++) {
				at(i).time_offset -= shift;
			}

			_epoch += shift;
		}

		if (_count == N) {
			// buffer full: the oldest sample is due first, emit it and drop it
			_output = at(0).value;
			pop();
		}

		_buf[(_head + _count) % N] = Sample{static_cast<uint32_t>(time - _epoch), value};
		_count++;
	}

	void pop()
	{
		_head = (_head + 1) % N;
		_count--;
	}

	Sample _buf[N] {};
	int _head{0};
	int _count{0};
	bool _initialized{false};
	float _output{0.f};
	hrt_abstime _last_time{0};
	hrt_abstime _epoch{0};
};

} // namespace motor
} // namespace fault_injection
