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
 * @file MotorFaultChain.hpp
 *
 * Complete per-motor fault chain as applied by the ADP Gazebo motor fault plugin
 * (motor_fault_plugin.cpp, "speed loss -> speed limit -> pure dead-time -> one target PT1"),
 * followed by the loss of effectiveness on thrust level:
 *
 *   T_rel (actuator_motors) -> w_rel = sqrt(T_rel)
 *     -> rotor-speed loss -> rotor-speed limit -> dead time -> response lag
 *     -> T_rel = w_rel^2 -> LoE (T * e) -> PX4 thrust curve (THR_MDL_FAC) -> ESC
 *
 * Motors without an active fault are passed through bit-exactly; their dynamic
 * states are kept synchronized so that activating a fault does not cause a jump.
 *
 * Every stage is compiled in or out on its own (#if FI_MOTOR_*, see
 * MotorFaultConfig.hpp). A compiled-out stage passes its input through, so a
 * single fault can be tested or excluded while debugging. Optionally every
 * intermediate value is written into a fault_injection_motor_debug sample.
 */

#pragma once

#include "MotorFaultConfig.hpp"
#include "MotorFaultModel.hpp"

#include <uORB/topics/fault_injection_motor_debug.h>
#include <uORB/topics/fault_injection_state.h>

namespace fault_injection
{

class MotorFaultChain
{
public:
	static constexpr int NUM_MOTORS = fault_injection_state_s::NUM_MOTORS;

	/**
	 * Ring buffer length for the dead time (8 bytes per sample, 4 kB for 8 motors).
	 * Timing resolution: dead_time / 62, e.g. 0.8 ms at 50 ms and 4 ms at 250 ms.
	 */
	static constexpr int DELAY_BUFFER_LENGTH = 64;

	/** Time steps above this are treated as a restart of the output (filters re-synchronized). */
	static constexpr float MAX_DT_S = 0.1f;

	/**
	 * Apply the active faults in place.
	 * @param control normalized thrust per motor (actuator_motors.control), NaN = motor stopped/unused
	 * @param num_controls number of entries in control
	 * @param state active fault set (fault_injection_state)
	 * @param tau_nominal_s identified nominal motor time constant (FI_MOT_TAU_NOM)
	 * @param now timestamp of this sample
	 * @param debug optional: receives the intermediate values of every stage (thrust_cmd ...
	 *              thrust_faulted, active_mask, compiled_faults); other fields are left untouched
	 */
	void apply(float control[], int num_controls, const fault_injection_state_s &state, float tau_nominal_s,
		   hrt_abstime now, fault_injection_motor_debug_s *debug = nullptr);

	/** Bitmask of the stages compiled into this firmware (fault_injection_motor_debug_s::FAULT_*). */
	static constexpr uint8_t compiledFaults()
	{
		return static_cast<uint8_t>(
			       (FI_MOTOR_ROTOR_SPEED_LOSS ? fault_injection_motor_debug_s::FAULT_ROTOR_SPEED_LOSS : 0)
			       | (FI_MOTOR_ROTOR_SPEED_LIMIT ? fault_injection_motor_debug_s::FAULT_ROTOR_SPEED_LIMIT : 0)
			       | (FI_MOTOR_DEAD_TIME ? fault_injection_motor_debug_s::FAULT_DEAD_TIME : 0)
			       | (FI_MOTOR_RESPONSE_LAG ? fault_injection_motor_debug_s::FAULT_RESPONSE_LAG : 0)
			       | (FI_MOTOR_LOE ? fault_injection_motor_debug_s::FAULT_LOE : 0));
	}

	/** Reset all dynamic states (e.g. on disarm). */
	void reset();

	/** Rotor speed (normalized) applied to motor i in the last call, for logging and tests. */
	float appliedRotorSpeed(int i) const { return (i >= 0 && i < NUM_MOTORS) ? _applied_rotor_speed[i] : NAN; }

private:
#if FI_MOTOR_RESPONSE_LAG
	motor::ResponseLag _lag[NUM_MOTORS] {};
#endif
#if FI_MOTOR_DEAD_TIME
	motor::PureTimeDelay<DELAY_BUFFER_LENGTH> _delay[NUM_MOTORS] {};
#endif
	float _applied_rotor_speed[NUM_MOTORS] {};
	hrt_abstime _last_time{0};
};

} // namespace fault_injection
