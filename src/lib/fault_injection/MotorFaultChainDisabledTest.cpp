/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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
 * Motor fault chain with every fault compiled out (FI_MOTOR_* = 0): every stage
 * must pass its input through, even if the state requests a fault.
 * The chain source is compiled into this test with the switches set here.
 */

#define FI_MOTOR_ROTOR_SPEED_LOSS 0
#define FI_MOTOR_ROTOR_SPEED_LIMIT 0
#define FI_MOTOR_DEAD_TIME 0
#define FI_MOTOR_RESPONSE_LAG 0
#define FI_MOTOR_LOE 0

#include <gtest/gtest.h>

#include "MotorFaultChain.cpp"

using fault_injection::MotorFaultChain;

TEST(MotorFaultChainDisabled, NoStageCompiledIn)
{
	EXPECT_EQ(MotorFaultChain::compiledFaults(), 0);
}

TEST(MotorFaultChainDisabled, AllFaultsPassThrough)
{
	MotorFaultChain chain;
	fault_injection_state_s state{};
	state.enabled = true;
	state.motor_active_mask = 1;
	state.motor_loe[0] = 0.5f;
	state.motor_speed_loss[0] = 0.5f;
	state.motor_speed_limit[0] = 0.5f;
	state.motor_dead_time_s[0] = 0.1f;
	state.motor_lag_tau_up_s[0] = 0.3f;
	state.motor_lag_tau_down_s[0] = 0.3f;

	fault_injection_motor_debug_s debug{};

	for (int k = 1; k <= 50; k++) {
		float c[8] {0.64f, 0.3f, 0.3f, 0.3f, NAN, NAN, NAN, NAN};
		chain.apply(c, 8, state, 0.025f, k * 1000, &debug);
		// sqrt / square round trip of an active motor: equal within float precision
		ASSERT_NEAR(c[0], 0.64f, 1e-6f) << k;
	}

	EXPECT_EQ(debug.active_mask, 1);
	EXPECT_NEAR(debug.rotor_speed_cmd[0], 0.8f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_loss[0], 0.8f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_limit[0], 0.8f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_dead_time[0], 0.8f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_lag[0], 0.8f, 1e-6f);
	EXPECT_NEAR(debug.thrust_faulted[0], 0.64f, 1e-6f);
}
