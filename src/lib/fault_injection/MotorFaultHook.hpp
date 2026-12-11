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
 * @file MotorFaultHook.hpp
 *
 * Glue between fault_injection_state and the mixer (FunctionMotors): subscribes to the
 * active fault set, reads FI_MOT_TAU_NOM and applies the MotorFaultChain to
 * actuator_motors before the PX4 thrust curve. Used by every output driver
 * (pwm_out, dshot, uavcan, SITL) through lib/mixer_module.
 *
 * With FI_MOTOR_DEBUG, every sample is also published as fault_injection_motor_debug:
 * apply() records the chain stages, publishDebug() adds the motor output after the
 * thrust curve and the measured rotor speed (esc_status) and publishes.
 */

#pragma once

#include "MotorFaultChain.hpp"

#include <parameters/param.h>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/fault_injection_state.h>
#include <uORB/topics/parameter_update.h>

#if FI_MOTOR_DEBUG
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/fault_injection_motor_debug.h>
#endif

namespace fault_injection
{

class MotorFaultHook
{
public:
	MotorFaultHook();

	/**
	 * Apply active motor faults in place.
	 * @param control normalized thrust per motor (actuator_motors.control)
	 * @param num_controls number of entries
	 * @param now timestamp of the actuator_motors sample
	 */
	void apply(float control[], int num_controls, hrt_abstime now);

	/**
	 * Publish the debug sample of the last apply() call (no-op without FI_MOTOR_DEBUG
	 * or while the fault_injection module is not running).
	 * @param output motor output after the thrust curve, [-1, 1] (FunctionMotors::updateValues)
	 * @param num_outputs number of entries
	 */
	void publishDebug(const float output[], int num_outputs);

private:
	void updateParams();

	uORB::Subscription _state_sub{ORB_ID(fault_injection_state)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1000000};

	fault_injection_state_s _state{};
	bool _have_state{false};

	param_t _param_tau_nom{PARAM_INVALID};
	float _tau_nominal_s{0.025f};

	MotorFaultChain _chain;

#if FI_MOTOR_DEBUG
	void updateMeasuredRotorSpeed();

	uORB::PublicationMulti<fault_injection_motor_debug_s> _debug_pub{ORB_ID(fault_injection_motor_debug)};
	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
	fault_injection_motor_debug_s _debug{};
	bool _debug_pending{false};
#endif
};

} // namespace fault_injection
