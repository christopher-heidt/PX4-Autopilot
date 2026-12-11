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
 * Tests of the complete motor fault chain (order and thrust/rotor-speed conversion).
 * Expected values follow the Gazebo plugin chain
 * "speed loss -> speed limit -> dead time -> PT1", LoE on thrust level.
 */

#include <gtest/gtest.h>

#include "MotorFaultChain.hpp"

using fault_injection::MotorFaultChain;

namespace
{
constexpr float kTauNominal = 0.025f;

fault_injection_state_s neutralState()
{
	fault_injection_state_s s{};
	s.enabled = true;

	for (int i = 0; i < fault_injection_state_s::NUM_MOTORS; i++) {
		s.motor_loe[i] = 1.f;
		s.motor_speed_loss[i] = 1.f;
		s.motor_speed_limit[i] = 1.f;
	}

	s.imu_instance = 255;
	s.gps_instance = 255;
	s.battery_index = 255;
	return s;
}

template<int N>
void fill(float (&c)[N], float value)
{
	for (int i = 0; i < N; i++) { c[i] = value; }
}
} // namespace

TEST(MotorFaultChain, NoFaultIsBitExact)
{
	MotorFaultChain chain;
	auto state = neutralState();
	float c[12] {0.1234567f, 0.5f, 0.999f, 0.f, NAN, 0.3f, 0.7f, 0.01f, 0.2f, 0.2f, 0.2f, 0.2f};
	float expected[12];
	memcpy(expected, c, sizeof(c));

	chain.apply(c, 12, state, kTauNominal, 1000);

	for (int i = 0; i < 12; i++) {
		if (PX4_ISFINITE(expected[i])) {
			EXPECT_EQ(c[i], expected[i]) << i;

		} else {
			EXPECT_TRUE(!PX4_ISFINITE(c[i]));
		}
	}
}

TEST(MotorFaultChain, DisabledStateIsIgnored)
{
	MotorFaultChain chain;
	auto state = neutralState();
	state.motor_loe[0] = 0.5f;
	state.motor_active_mask = 1;
	state.enabled = false;
	float c[8];
	fill(c, 0.6f);
	chain.apply(c, 8, state, kTauNominal, 1000);
	EXPECT_EQ(c[0], 0.6f);
}

#if FI_MOTOR_LOE
TEST(MotorFaultChain, LossOfEffectivenessScalesThrustOfSelectedMotorOnly)
{
	MotorFaultChain chain;
	auto state = neutralState();
	state.motor_loe[0] = 0.64f;
	state.motor_active_mask = 1;
	float c[8];
	fill(c, 0.5f);
	chain.apply(c, 8, state, kTauNominal, 1000);

	EXPECT_NEAR(c[0], 0.32f, 1e-6f);

	for (int i = 1; i < 8; i++) { EXPECT_EQ(c[i], 0.5f); }
}
#endif

#if FI_MOTOR_ROTOR_SPEED_LOSS
TEST(MotorFaultChain, RotorSpeedLossActsOnRotorSpeed)
{
	// s = 0.8 on rotor speed -> thrust effectiveness s^2 = 0.64 (rotorSpeedLossThrustEffectiveness)
	MotorFaultChain chain;
	auto state = neutralState();
	state.motor_speed_loss[1] = 0.8f;
	state.motor_active_mask = 1 << 1;
	float c[8];
	fill(c, 0.5f);
	chain.apply(c, 8, state, kTauNominal, 1000);

	EXPECT_NEAR(c[1], 0.5f * 0.64f, 1e-6f);
	EXPECT_NEAR(chain.appliedRotorSpeed(1), 0.8f * sqrtf(0.5f), 1e-6f);
}
#endif

#if FI_MOTOR_ROTOR_SPEED_LIMIT
TEST(MotorFaultChain, RotorSpeedLimitClipsOnlyAboveCapability)
{
	MotorFaultChain chain;
	auto state = neutralState();
	state.motor_speed_limit[0] = 0.7f;
	state.motor_speed_limit[1] = 0.7f;
	state.motor_active_mask = 0b11;
	float c[8];
	fill(c, 0.f);
	c[0] = 0.81f;   // w = 0.9 > 0.7 -> clipped to T = 0.49
	c[1] = 0.25f;   // w = 0.5 < 0.7 -> unchanged
	chain.apply(c, 8, state, kTauNominal, 1000);

	EXPECT_NEAR(c[0], 0.49f, 1e-6f);
	EXPECT_NEAR(c[1], 0.25f, 1e-6f);
}
#endif

#if FI_MOTOR_ROTOR_SPEED_LOSS && FI_MOTOR_ROTOR_SPEED_LIMIT && FI_MOTOR_LOE
TEST(MotorFaultChain, SpeedLossBeforeSpeedLimitAndLoeOnThrust)
{
	// plugin test MotorCombinedFaults: w = 1 -> 0.8 -> limit 0.7; then LoE 0.64 on thrust
	MotorFaultChain chain;
	auto state = neutralState();
	state.motor_speed_loss[0] = 0.8f;
	state.motor_speed_limit[0] = 0.7f;
	state.motor_loe[0] = 0.64f;
	state.motor_active_mask = 1;
	float c[8];
	fill(c, 1.f);
	chain.apply(c, 8, state, kTauNominal, 1000);

	EXPECT_NEAR(chain.appliedRotorSpeed(0), 0.7f, 1e-6f);
	EXPECT_NEAR(c[0], 0.64f * 0.49f, 1e-6f);
}
#endif

#if FI_MOTOR_RESPONSE_LAG
TEST(MotorFaultChain, ResponseLagUsesSeriesTimeConstant)
{
	// fault tau 0.2 s, nominal 0.025 s -> additional PT1 0.175 s on rotor speed
	MotorFaultChain chain;
	auto state = neutralState();
	float c[8];

	fill(c, 0.f);
	chain.apply(c, 8, state, kTauNominal, 1000); // initial, no fault

	state.motor_lag_tau_up_s[0] = 0.2f;
	state.motor_lag_tau_down_s[0] = 0.2f;
	state.motor_active_mask = 1;

	hrt_abstime t = 1000;

	for (int k = 0; k < 175; k++) { // 0.175 s at 1 kHz
		t += 1000;
		fill(c, 1.f);
		chain.apply(c, 8, state, kTauNominal, t);
	}

	const float w_expected = 1.f - expf(-1.f);
	EXPECT_NEAR(chain.appliedRotorSpeed(0), w_expected, 1e-3f);
	EXPECT_NEAR(c[0], w_expected * w_expected, 2e-3f);
	EXPECT_EQ(c[1], 1.f);
}
#endif

#if FI_MOTOR_DEAD_TIME
TEST(MotorFaultChain, DeadTimeHoldsPreviousCommand)
{
	MotorFaultChain chain;
	auto state = neutralState();
	float c[8];
	hrt_abstime t = 1000;

	fill(c, 0.25f);
	chain.apply(c, 8, state, kTauNominal, t);

	state.motor_dead_time_s[0] = 0.1f;
	state.motor_active_mask = 1;

	// step to 1.0 at t = 0, still 0.25 before 0.1 s have passed
	for (int k = 1; k <= 99; k++) {
		fill(c, 1.f);
		chain.apply(c, 8, state, kTauNominal, t + k * 1000);
		ASSERT_NEAR(c[0], 0.25f, 1e-6f) << k;
	}

	for (int k = 100; k <= 110; k++) {
		fill(c, 1.f);
		chain.apply(c, 8, state, kTauNominal, t + k * 1000);
	}

	EXPECT_NEAR(c[0], 1.f, 1e-6f);
}
#endif

TEST(MotorFaultChain, StoppedMotorStaysStopped)
{
	MotorFaultChain chain;
	auto state = neutralState();
	state.motor_loe[0] = 0.5f;
	state.motor_lag_tau_up_s[0] = 0.2f;
	state.motor_lag_tau_down_s[0] = 0.2f;
	state.motor_active_mask = 1;
	float c[8];
	fill(c, 0.5f);
	c[0] = NAN;
	chain.apply(c, 8, state, kTauNominal, 1000);
	EXPECT_FALSE(PX4_ISFINITE(c[0]));
}

#if FI_MOTOR_LOE
TEST(MotorFaultChain, ClearingFaultRestoresCommandImmediately)
{
	MotorFaultChain chain;
	auto state = neutralState();
	state.motor_loe[0] = 0.5f;
	state.motor_active_mask = 1;
	float c[8];
	fill(c, 0.6f);
	chain.apply(c, 8, state, kTauNominal, 1000);
	EXPECT_NEAR(c[0], 0.3f, 1e-6f);

	state = neutralState();
	fill(c, 0.6f);
	chain.apply(c, 8, state, kTauNominal, 2000);
	EXPECT_EQ(c[0], 0.6f);
}
#endif

#if FI_MOTOR_ROTOR_SPEED_LOSS && FI_MOTOR_ROTOR_SPEED_LIMIT && FI_MOTOR_LOE
TEST(MotorFaultChain, DebugRecordsEveryStage)
{
	// w = 1 -> loss 0.8 -> limit 0.7 -> (no dead time, no lag) -> T = 0.49 -> LoE 0.64
	MotorFaultChain chain;
	auto state = neutralState();
	state.motor_speed_loss[0] = 0.8f;
	state.motor_speed_limit[0] = 0.7f;
	state.motor_loe[0] = 0.64f;
	state.motor_active_mask = 1;
	float c[8];
	fill(c, 1.f);
	c[1] = 0.25f;
	c[2] = NAN;
	fault_injection_motor_debug_s debug{};
	chain.apply(c, 8, state, kTauNominal, 1000, &debug);

	EXPECT_EQ(debug.active_mask, 1);
	EXPECT_EQ(debug.compiled_faults, MotorFaultChain::compiledFaults());
	EXPECT_EQ(debug.thrust_cmd[0], 1.f);
	EXPECT_NEAR(debug.rotor_speed_cmd[0], 1.f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_loss[0], 0.8f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_limit[0], 0.7f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_dead_time[0], 0.7f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_lag[0], 0.7f, 1e-6f);
	EXPECT_NEAR(debug.thrust_faulted[0], 0.64f * 0.49f, 1e-6f);
	EXPECT_EQ(debug.thrust_faulted[0], c[0]);

	// inactive motor: every stage equals the command
	EXPECT_EQ(debug.thrust_cmd[1], 0.25f);
	EXPECT_NEAR(debug.rotor_speed_lag[1], 0.5f, 1e-6f);
	EXPECT_EQ(debug.thrust_faulted[1], 0.25f);

	// stopped motor
	EXPECT_FALSE(PX4_ISFINITE(debug.rotor_speed_cmd[2]));
	EXPECT_FALSE(PX4_ISFINITE(debug.thrust_faulted[2]));
}
#endif

#if FI_MOTOR_DEAD_TIME
TEST(MotorFaultChain, DebugShowsDeadTimeStage)
{
	MotorFaultChain chain;
	auto state = neutralState();
	float c[8];
	fill(c, 0.25f);
	chain.apply(c, 8, state, kTauNominal, 1000);

	state.motor_dead_time_s[0] = 0.05f;
	state.motor_active_mask = 1;
	fault_injection_motor_debug_s debug{};
	fill(c, 1.f);
	chain.apply(c, 8, state, kTauNominal, 2000, &debug);

	// command already 1, the dead-time stage still outputs the old rotor speed 0.5
	EXPECT_NEAR(debug.rotor_speed_limit[0], 1.f, 1e-6f);
	EXPECT_NEAR(debug.rotor_speed_dead_time[0], 0.5f, 1e-6f);
	EXPECT_NEAR(debug.thrust_faulted[0], 0.25f, 1e-6f);
}
#endif
