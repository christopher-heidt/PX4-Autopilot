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
 * Ported from the motor fault model tests in adp_anomaly_integration.
 * Same inputs and expected values as the Gazebo plugin tests (float tolerances).
 */

#include <gtest/gtest.h>

#include "MotorFaultModel.hpp"

using namespace fault_injection::motor;

namespace
{
constexpr float kTestNominalTimeConstantUpS = 0.0125f;
constexpr float kTestNominalTimeConstantDownS = 0.025f;
constexpr float kTol = 1e-5f;

hrt_abstime us(double seconds) { return static_cast<hrt_abstime>(seconds * 1e6 + 0.5); }
} // namespace

TEST(MotorFaultModel, ValidatesEffectivenessRange)
{
	EXPECT_TRUE(isValidEffectiveness(0.f));
	EXPECT_TRUE(isValidEffectiveness(0.64f));
	EXPECT_TRUE(isValidEffectiveness(1.f));
	EXPECT_FALSE(isValidEffectiveness(-0.01f));
	EXPECT_FALSE(isValidEffectiveness(1.01f));
	EXPECT_FALSE(isValidEffectiveness(NAN));
	EXPECT_FALSE(isValidEffectiveness(INFINITY));
}

TEST(MotorFaultModel, DetectsActiveFault)
{
	EXPECT_FALSE(isFaultActive(1.f));
	EXPECT_FALSE(isFaultActive(1.f - 0.5e-6f));
	EXPECT_TRUE(isFaultActive(0.99f));
	EXPECT_TRUE(isFaultActive(0.f));
}

TEST(MotorLossOfEffectiveness, ComputesCounterThrust)
{
	EXPECT_FLOAT_EQ(counterThrust(10.f, 1.f), 0.f);
	EXPECT_NEAR(counterThrust(10.f, 0.64f), -3.6f, kTol);
	EXPECT_FLOAT_EQ(counterThrust(10.f, 0.f), -10.f);
}

TEST(MotorLossOfEffectiveness, ComputesNetThrust)
{
	EXPECT_FLOAT_EQ(applyLossOfEffectiveness(10.f, 1.f), 10.f);
	EXPECT_NEAR(applyLossOfEffectiveness(10.f, 0.64f), 6.4f, kTol);
	EXPECT_FLOAT_EQ(applyLossOfEffectiveness(10.f, 0.f), 0.f);
}

TEST(MotorRotorSpeedLoss, ScalesRotorSpeedDirectly)
{
	EXPECT_FLOAT_EQ(applyRotorSpeedLoss(1000.f, 1.f), 1000.f);
	EXPECT_FLOAT_EQ(applyRotorSpeedLoss(1000.f, 0.8f), 800.f);
	EXPECT_FLOAT_EQ(applyRotorSpeedLoss(1000.f, 0.f), 0.f);
	EXPECT_FLOAT_EQ(applyRotorSpeedLoss(-500.f, 0.5f), -250.f);
}

TEST(MotorRotorSpeedLoss, ComputesImpliedThrustEffectiveness)
{
	EXPECT_FLOAT_EQ(rotorSpeedLossThrustEffectiveness(1.f), 1.f);
	EXPECT_NEAR(rotorSpeedLossThrustEffectiveness(0.8f), 0.64f, kTol);
	EXPECT_FLOAT_EQ(rotorSpeedLossThrustEffectiveness(0.f), 0.f);
}

TEST(MotorRotorSpeedLimit, ComputesActiveLimit)
{
	EXPECT_FLOAT_EQ(activeRotorSpeedLimit(85.54f, 1.f), 85.54f);
	EXPECT_NEAR(activeRotorSpeedLimit(85.54f, 0.7f), 59.878f, 1e-4f);
	EXPECT_FLOAT_EQ(activeRotorSpeedLimit(85.54f, 0.f), 0.f);
}

TEST(MotorRotorSpeedLimit, LeavesCommandsBelowLimitUnchanged)
{
	EXPECT_FLOAT_EQ(applyRotorSpeedLimit(40.f, 85.54f, 0.7f), 40.f);
	EXPECT_FLOAT_EQ(applyRotorSpeedLimit(-40.f, 85.54f, 0.7f), -40.f);
}

TEST(MotorRotorSpeedLimit, ClipsCommandsAboveLimit)
{
	EXPECT_NEAR(applyRotorSpeedLimit(70.f, 85.54f, 0.7f), 59.878f, 1e-4f);
	EXPECT_NEAR(applyRotorSpeedLimit(-70.f, 85.54f, 0.7f), -59.878f, 1e-4f);
}

TEST(MotorRotorSpeedLimit, ComputesInstantaneousEffectiveness)
{
	EXPECT_FLOAT_EQ(rotorSpeedLimitInstantaneousEffectiveness(40.f, 40.f), 1.f);
	EXPECT_NEAR(rotorSpeedLimitInstantaneousEffectiveness(70.f, 59.878f), 59.878f / 70.f, kTol);
	EXPECT_FLOAT_EQ(rotorSpeedLimitInstantaneousEffectiveness(0.f, 0.f), 1.f);
}

TEST(MotorDelayModel, ValidatesTimeConstant)
{
	EXPECT_TRUE(isValidTimeConstant(0.f));
	EXPECT_TRUE(isValidTimeConstant(0.2f));
	EXPECT_FALSE(isValidTimeConstant(-0.01f));
	EXPECT_FALSE(isValidTimeConstant(INFINITY));
	EXPECT_FALSE(isValidTimeConstant(NAN));
}

TEST(MotorDelayModel, ValidatesFaultTimeConstantMinimum)
{
	EXPECT_TRUE(isValidFaultTimeConstant(0.f, kTestNominalTimeConstantDownS));
	EXPECT_TRUE(isValidFaultTimeConstant(0.025f, kTestNominalTimeConstantDownS));
	EXPECT_TRUE(isValidFaultTimeConstant(0.2f, kTestNominalTimeConstantDownS));
	EXPECT_FALSE(isValidFaultTimeConstant(0.024999f, kTestNominalTimeConstantDownS));
	EXPECT_FALSE(isValidFaultTimeConstant(-0.01f, kTestNominalTimeConstantDownS));
	EXPECT_FALSE(isValidFaultTimeConstant(0.2f, NAN));
}

TEST(MotorDelayModel, ValidatesDeadTime)
{
	EXPECT_TRUE(isValidDeadTime(0.f));
	EXPECT_TRUE(isValidDeadTime(0.2f));
	EXPECT_FALSE(isValidDeadTime(-0.01f));
	EXPECT_FALSE(isValidDeadTime(INFINITY));
	EXPECT_FALSE(isValidDeadTime(NAN));
}

TEST(MotorDelayModel, PureTimeDelayHoldsAndReplaysCommands)
{
	PureTimeDelay<64> delay;
	delay.reset(10.f);

	EXPECT_FLOAT_EQ(delay.apply(20.f, us(0.0), 0.2f), 10.f);
	EXPECT_FLOAT_EQ(delay.apply(30.f, us(0.1), 0.2f), 10.f);
	EXPECT_FLOAT_EQ(delay.apply(40.f, us(0.21), 0.2f), 20.f);
	EXPECT_FLOAT_EQ(delay.apply(50.f, us(0.31), 0.2f), 30.f);
}

TEST(MotorDelayModel, ZeroDeadTimePassesThroughAndClearsHistory)
{
	PureTimeDelay<64> delay;
	delay.reset(10.f);
	delay.apply(20.f, us(0.0), 0.2f);

	EXPECT_FLOAT_EQ(delay.apply(42.f, us(0.1), 0.f), 42.f);
	EXPECT_FLOAT_EQ(delay.apply(50.f, us(0.2), 0.2f), 42.f);
}

TEST(MotorDelayModel, PureTimeDelayResetDiscardsOldSamples)
{
	PureTimeDelay<64> delay;
	delay.reset(10.f);
	delay.apply(20.f, us(0.0), 0.2f);
	delay.apply(30.f, us(0.1), 0.2f);
	delay.reset(7.f);

	EXPECT_FLOAT_EQ(delay.apply(40.f, us(1.0), 0.2f), 7.f);
	EXPECT_FLOAT_EQ(delay.apply(50.f, us(1.21), 0.2f), 40.f);
}

TEST(MotorDelayModel, TimeRegressionResetsDelayHistory)
{
	PureTimeDelay<64> delay;
	delay.reset(10.f);
	delay.apply(20.f, us(1.0), 0.2f);
	delay.apply(30.f, us(1.1), 0.2f);

	EXPECT_FLOAT_EQ(delay.apply(40.f, us(0.5), 0.2f), 40.f);
	EXPECT_FLOAT_EQ(delay.apply(50.f, us(0.6), 0.2f), 40.f);
}

TEST(MotorDelayModel, DelaysContinuousSignalByDeadTime)
{
	// firmware specific: 400 Hz ramp, 0.1 s dead time; output equals the input 0.1 s earlier
	PureTimeDelay<64> delay;
	delay.reset(0.f);
	const float dead_time_s = 0.1f;
	const float resolution_s = dead_time_s / (64 - 2) + 0.0025f; // decimation + sample period

	for (int k = 0; k <= 400; k++) {
		const float t = k * 0.0025f;
		const float out = delay.apply(t, us(t), dead_time_s);

		if (t > 0.2f) {
			const float delayed_t = out; // input is the ramp t itself
			EXPECT_LE(delayed_t, t - dead_time_s + 1e-5f);
			EXPECT_GE(delayed_t, t - dead_time_s - resolution_s);
		}
	}
}

TEST(MotorDelayModel, LongDeadTimeAtHighRateFitsBuffer)
{
	// 0.25 s at 1 kHz = 250 samples, more than the 64 entry buffer: decimation must keep the delay
	PureTimeDelay<64> delay;
	delay.reset(0.f);
	float out = 0.f;
	const float t_end = 1.f;

	for (int k = 0; k <= 1000; k++) {
		const float t = k * 0.001f;
		out = delay.apply(t, us(t), 0.25f);
	}

	EXPECT_NEAR(out, t_end - 0.25f, 0.25f / 62.f + 0.001f);
}

TEST(MotorDelayModel, PureDelayFeedsResponseLagInThatOrder)
{
	PureTimeDelay<64> delay;
	ResponseLag lag;
	delay.reset(0.f);

	float delayed = delay.apply(100.f, us(0.0), 0.2f);
	EXPECT_FLOAT_EQ(lag.apply(delayed, 0.01f, 0.1f), 0.f);

	delayed = delay.apply(100.f, us(0.1), 0.2f);
	EXPECT_FLOAT_EQ(lag.apply(delayed, 0.1f, 0.1f), 0.f);

	delayed = delay.apply(100.f, us(0.21), 0.2f);
	const float applied = lag.apply(delayed, 0.11f, 0.1f);
	EXPECT_GT(applied, 0.f);
	EXPECT_LT(applied, 100.f);
}

TEST(MotorDelayModel, ResponseLagConvergesTowardCommand)
{
	ResponseLag lag;

	EXPECT_FLOAT_EQ(lag.apply(0.f, 0.01f, 0.2f), 0.f);
	const float first = lag.apply(100.f, 0.01f, 0.2f);
	const float second = lag.apply(100.f, 0.01f, 0.2f);

	EXPECT_GT(first, 0.f);
	EXPECT_LT(first, 100.f);
	EXPECT_GT(second, first);
	EXPECT_LT(second, 100.f);
}

TEST(MotorDelayModel, ZeroTimeConstantPassesThrough)
{
	ResponseLag lag;
	lag.apply(10.f, 0.01f, 0.2f);
	EXPECT_FLOAT_EQ(lag.apply(42.f, 0.01f, 0.f), 42.f);
}

TEST(MotorDelayModel, ResponseLagEventuallyConverges)
{
	ResponseLag lag;
	lag.apply(0.f, 0.01f, 0.2f);
	float output = 0.f;

	for (int i = 0; i < 400; ++i) {
		output = lag.apply(100.f, 0.01f, 0.2f);
	}

	EXPECT_NEAR(output, 100.f, 1e-3f);
}

TEST(MotorDelayModel, StepResponseReaches63PercentAfterTau)
{
	// firmware specific check of the PT1 definition used for the README step test
	ResponseLag lag;
	lag.synchronize(0.f);
	float output = 0.f;

	for (int i = 0; i < 200; i++) { // 0.2 s at 1 kHz
		output = lag.apply(1.f, 0.001f, 0.2f);
	}

	EXPECT_NEAR(output, 1.f - expf(-1.f), 1e-4f);
}

TEST(MotorDelayModel, InvalidDtPreservesOutput)
{
	ResponseLag lag;
	lag.apply(0.f, 0.01f, 0.2f);
	const float output = lag.apply(100.f, 0.01f, 0.2f);

	EXPECT_FLOAT_EQ(lag.apply(100.f, 0.f, 0.2f), output);
	EXPECT_FLOAT_EQ(lag.apply(100.f, -0.01f, 0.2f), output);
	EXPECT_FLOAT_EQ(lag.apply(100.f, NAN, 0.2f), output);
}

TEST(MotorDelayModel, AsymmetricResponseLagUsesUpAndDownConstants)
{
	ResponseLag lag;
	lag.synchronize(0.f);

	const float rising = lag.apply(100.f, 0.01f, 0.0125f, 0.025f);
	EXPECT_NEAR(rising, 100.f * (1.f - expf(-0.01f / 0.0125f)), 1e-4f);

	lag.synchronize(100.f);
	const float falling = lag.apply(0.f, 0.01f, 0.0125f, 0.025f);
	EXPECT_NEAR(falling, 100.f * expf(-0.01f / 0.025f), 1e-4f);
}

TEST(MotorDelayModel, ChangingFaultTimeConstantPreservesFilterState)
{
	ResponseLag lag;
	lag.synchronize(0.f);

	const float fault_output = lag.apply(100.f, 0.01f, 0.2f, 0.2f);
	const float expected_after_clear = fault_output + (1.f - expf(-0.01f / kTestNominalTimeConstantUpS))
					   * (100.f - fault_output);

	const float after_clear = lag.apply(100.f, 0.01f, kTestNominalTimeConstantUpS, kTestNominalTimeConstantDownS);
	EXPECT_NEAR(after_clear, expected_after_clear, 1e-4f);
	EXPECT_GT(after_clear, fault_output);
}

TEST(MotorDelayModel, NonFiniteInputPreservesLastSafeOutput)
{
	ResponseLag lag;
	lag.synchronize(12.f);

	EXPECT_FLOAT_EQ(lag.apply(NAN, 0.01f, 0.2f), 12.f);
	EXPECT_FLOAT_EQ(lag.output(), 12.f);
}

TEST(MotorDelayModel, ResetClearsInternalLagState)
{
	ResponseLag lag;
	lag.apply(0.f, 0.01f, 0.2f);
	lag.apply(100.f, 0.01f, 0.2f);
	lag.reset();

	EXPECT_FLOAT_EQ(lag.apply(25.f, 0.01f, 0.2f), 25.f);
}

TEST(MotorDelayModel, SeriesTimeConstant)
{
	// firmware specific: additional PT1 in series to the real motor
	EXPECT_FLOAT_EQ(seriesTimeConstant(0.f, 0.025f), 0.f);
	EXPECT_FLOAT_EQ(seriesTimeConstant(0.025f, 0.025f), 0.f);
	EXPECT_NEAR(seriesTimeConstant(0.2f, 0.025f), 0.175f, 1e-6f);
	EXPECT_FLOAT_EQ(seriesTimeConstant(NAN, 0.025f), 0.f);
	EXPECT_NEAR(seriesTimeConstant(0.2f, NAN), 0.2f, 1e-6f);
}

TEST(MotorCombinedFaults, AppliesSpeedLossThenSpeedLimit)
{
	const float raw_velocity = 100.f;
	const float after_speed_loss = applyRotorSpeedLoss(raw_velocity, 0.8f);
	const float applied_velocity = applyRotorSpeedLimit(after_speed_loss, 85.54f, 0.7f);

	EXPECT_FLOAT_EQ(after_speed_loss, 80.f);
	EXPECT_NEAR(applied_velocity, 59.878f, 1e-4f);
}

TEST(MotorCombinedFaults, CombinesSpeedAndThrustEffectiveness)
{
	const float raw_velocity = 100.f;
	const float applied_velocity = applyRotorSpeedLimit(applyRotorSpeedLoss(raw_velocity, 0.8f), 85.54f, 0.7f);
	const float speed_effectiveness = rotorSpeedLimitInstantaneousEffectiveness(raw_velocity, applied_velocity);

	EXPECT_NEAR(speed_effectiveness, 0.59878f, 1e-5f);
	EXPECT_NEAR(0.64f * speed_effectiveness * speed_effectiveness, 0.64f * 0.59878f * 0.59878f, 1e-5f);
}

TEST(MotorThrustConversion, RoundTripAndSign)
{
	// firmware specific: T ~ w^2 conversion of actuator_motors
	EXPECT_FLOAT_EQ(rotorSpeedFromThrust(0.64f), 0.8f);
	EXPECT_FLOAT_EQ(thrustFromRotorSpeed(0.8f), 0.64f);
	EXPECT_FLOAT_EQ(rotorSpeedFromThrust(-0.25f), -0.5f);
	EXPECT_FLOAT_EQ(thrustFromRotorSpeed(-0.5f), -0.25f);

	for (float t = -1.f; t <= 1.f; t += 0.01f) {
		EXPECT_NEAR(thrustFromRotorSpeed(rotorSpeedFromThrust(t)), t, 1e-6f);
	}
}
